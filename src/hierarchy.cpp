#include "pathlab/pathlab.hpp"
#include "hierarchy_path.hpp"

#include <algorithm>
#include <cstdlib>
#include <map>
#include <numeric>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace pathlab {
namespace {

using NodeId = std::int32_t;
constexpr NodeId no_node = -1;
constexpr std::uint16_t no_label = UINT16_MAX;

template<class T> using IndexBuffer = detail::Buffer<T, MemoryKind::hierarchy>;
template<class T> using WorkBuffer = detail::Buffer<T, MemoryKind::workspace>;

struct Arc {
    NodeId to;
    Cost weight;
};

struct Crossing {
    Cell exit, entry;
};

struct Connection {
    NodeId a, b;
    Cost weight;
    Cell exit = no_cell, entry = no_cell;
};

struct Sector {
    int x, y, width, height;
    bool clear = true;
    IndexBuffer<NodeId> nodes;
    IndexBuffer<std::uint16_t> labels;
    IndexBuffer<Cell> anchors;
    IndexBuffer<NodeId> region_components;

    int local(Point p) const { return p.x - x + (p.y - y) * width; }
    Point point(int local) const { return {x + local % width, y + local / width}; }
    bool contains(Point p) const {
        return p.x >= x && p.x < x + width && p.y >= y && p.y < y + height;
    }
    int size() const { return width * height; }
};

struct LocalTree {
    WorkBuffer<Cost> distances;
    WorkBuffer<int> parents;
};

LocalTree local_tree(const Grid& grid, const Sector& sector, Cell origin, Cell goal = no_cell,
                     const Graph* movement = nullptr) {
    const int start = sector.local(grid.point(origin));
    LocalTree tree{WorkBuffer<Cost>(sector.size(), infinite_cost), WorkBuffer<int>(sector.size(), -1)};
    using Entry = std::tuple<Cost, Cost, int>;
    std::priority_queue<Entry, WorkBuffer<Entry>, std::greater<Entry>> queue;
    const auto h = [&](Cell cell) { return goal == no_cell ? 0 : grid.estimate(cell, goal); };
    tree.distances[start] = 0;
    queue.emplace(h(origin), h(origin), start);
    while (!queue.empty()) {
        const auto [f, heuristic, at] = queue.top();
        queue.pop();
        const auto cost = f - heuristic;
        if (tree.distances[at] != cost) continue;
        const auto cell = grid.id(sector.point(at));
        if (cell == goal) break;
        for (const auto neighbor : movement ? movement->neighbors(cell) : grid.neighbors(cell)) {
            const auto next = grid.point(neighbor.cell);
            if (!sector.contains(next)) continue;
            const auto index = sector.local(next);
            const auto total = cost + neighbor.cost;
            if (total >= tree.distances[index]) continue;
            tree.distances[index] = total;
            tree.parents[index] = at;
            const auto estimate = h(neighbor.cell);
            queue.emplace(total + estimate, estimate, index);
        }
    }
    return tree;
}

bool append_local(const Grid& grid, const Sector& sector, Cell from, Cell to, SearchResult& result,
                  const Graph* movement = nullptr) {
    if (from == to) return true;
    const auto can_step = [&](Point a, Point b) {
        return sector.clear || detail::grid_step(grid, movement, a, b);
    };
    std::vector<Point> local;
    if (detail::straight_grid_path(grid.point(from), grid.point(to), can_step, local)) {
        result.cost += grid.estimate(from, to);
        result.path.insert(result.path.end(), local.begin() + 1, local.end());
        return true;
    }
    const auto tree = local_tree(grid, sector, from, to, movement);
    int at = sector.local(grid.point(to));
    if (tree.distances[at] == infinite_cost) return false;
    local.clear();
    for (; tree.parents[at] >= 0; at = tree.parents[at]) local.push_back(sector.point(at));
    local.push_back(grid.point(from));
    std::reverse(local.begin(), local.end());
    detail::smooth_grid_path(local, can_step);
    result.cost += detail::grid_path_cost(grid, local);
    result.path.insert(result.path.end(), local.begin() + 1, local.end());
    return true;
}

} // namespace

struct Hierarchy::Implementation {
    Grid grid;
    std::shared_ptr<const Graph> movement;
    Abstraction method;
    HierarchyOptions options;
    int span, columns;
    IndexBuffer<Sector> sectors;
    IndexBuffer<Cell> nodes;
    IndexBuffer<std::size_t> arc_offsets;
    IndexBuffer<Arc> arcs;
    IndexBuffer<Crossing> mma_crossings;
    IndexBuffer<NodeId> components;
    IndexBuffer<IndexBuffer<Cell>> component_anchors;
    std::array<IndexBuffer<Cost>, 4> landmark_costs;

    Implementation(const Grid& source, Abstraction abstraction, const HierarchyOptions& settings,
                   std::shared_ptr<const Graph> terrain)
        : grid(source), movement(std::move(terrain)), method(abstraction), options(settings), span(options.sector_size),
          columns((grid.width() + span - 1) / span) {
        sectors.reserve(columns * ((grid.height() + span - 1) / span));
        for (int y = 0; y < grid.height(); y += span) {
            for (int x = 0; x < grid.width(); x += span) {
                Sector sector{x, y, std::min(span, grid.width() - x), std::min(span, grid.height() - y)};
                for (int i = 0; i < sector.size() && sector.clear; ++i) sector.clear = grid.open(grid.id(sector.point(i)));
                for (int i = 0; movement && i < sector.size() && sector.clear; ++i) {
                    const auto p = sector.point(i);
                    for (const auto q : {Point{p.x + 1, p.y}, Point{p.x, p.y + 1}}) {
                        if (sector.contains(q) && !can_cross(grid.id(p), grid.id(q))) sector.clear = false;
                    }
                }
                sectors.push_back(std::move(sector));
                label(sectors.back());
            }
        }
        {
            IndexBuffer<Connection> connections;
            for (auto& sector : sectors) {
                if (sector.x + sector.width < grid.width()) boundary(sector, true, connections);
                if (sector.y + sector.height < grid.height()) boundary(sector, false, connections);
            }
            if (method == Abstraction::hpa) {
                for (const auto& sector : sectors) connect_portals(sector, connections);
            }
            pack_connections(connections);
        }
        label_components();
    }

    void pack_connections(const IndexBuffer<Connection>& connections) {
        arc_offsets.resize(nodes.size() + 1);
        for (const auto& edge : connections) {
            ++arc_offsets[edge.a + 1];
            ++arc_offsets[edge.b + 1];
        }
        std::partial_sum(arc_offsets.begin(), arc_offsets.end(), arc_offsets.begin());
        arcs.resize(arc_offsets.back());
        WorkBuffer<std::size_t> cursor(arc_offsets.begin(), arc_offsets.end() - 1);
        if (method == Abstraction::mma) mma_crossings.resize(arcs.size());
        // Keep the construction order of each node's neighbors for deterministic ties.
        for (const auto& edge : connections) {
            const auto forward = cursor[edge.a]++;
            const auto reverse = cursor[edge.b]++;
            arcs[forward] = {edge.b, edge.weight};
            arcs[reverse] = {edge.a, edge.weight};
            if (method == Abstraction::mma) {
                mma_crossings[forward] = {edge.exit, edge.entry};
                mma_crossings[reverse] = {edge.entry, edge.exit};
            }
        }
    }

    bool can_cross(Cell from, Cell to) const {
        if (!grid.open(from) || !grid.open(to)) return false;
        if (!movement) return true;
        const auto edges = movement->neighbors(from);
        return std::any_of(edges.begin(), edges.end(), [to](Edge edge) { return edge.cell == to; });
    }

    void label_components() {
        components.assign(nodes.size(), no_node);
        WorkBuffer<NodeId> queue;
        for (NodeId node = 0; node < static_cast<NodeId>(nodes.size()); ++node) {
            if (components[node] != no_node) continue;
            const auto component = static_cast<NodeId>(component_anchors.size());
            component_anchors.emplace_back();
            queue.assign(1, node);
            components[node] = component;
            for (std::size_t i = 0; i < queue.size(); ++i) {
                const auto at = queue[i];
                for (auto i = arc_offsets[at]; i < arc_offsets[at + 1]; ++i) {
                    const auto& arc = arcs[i];
                    if (components[arc.to] != no_node) continue;
                    components[arc.to] = component;
                    queue.push_back(arc.to);
                }
            }
        }
        for (auto& sector : sectors) {
            sector.region_components.assign(sector.anchors.size(), no_node);
            for (const auto node : sector.nodes) {
                sector.region_components[region_index(sector, nodes[node])] = components[node];
            }
            for (std::size_t local = 0; local < sector.anchors.size(); ++local) {
                auto& component = sector.region_components[local];
                if (component == no_node) {
                    component = static_cast<NodeId>(component_anchors.size());
                    component_anchors.emplace_back();
                }
                component_anchors[component].push_back(sector.anchors[local]);
            }
        }
    }

    NodeId component_at(Cell cell) const {
        if (!grid.open(cell)) return no_node;
        const auto& sector = sectors[sector_index(cell)];
        return sector.region_components[region_index(sector, cell)];
    }

    void prepare_landmarks() {
        // One landmark near each corner of every connected component. Graph
        // distances supply a lower bound even when a terrain wall hides a detour.
        std::vector<std::array<NodeId, 4>> corners(component_anchors.size(), {no_node, no_node, no_node, no_node});
        for (NodeId id = 0; id < static_cast<NodeId>(nodes.size()); ++id) {
            const auto score = [&](NodeId node, int corner) {
                const auto p = grid.point(nodes[node]);
                return (corner & 1 ? -p.x : p.x) + (corner & 2 ? -p.y : p.y);
            };
            auto& local = corners[components[id]];
            for (int i = 0; i < 4; ++i) {
                if (local[i] == no_node || score(id, i) < score(local[i], i)) local[i] = id;
            }
        }
        using Entry = std::pair<Cost, NodeId>;
        for (int i = 0; i < 4; ++i) {
            auto& costs = landmark_costs[i];
            costs.assign(nodes.size(), infinite_cost);
            std::priority_queue<Entry, WorkBuffer<Entry>, std::greater<Entry>> queue;
            for (const auto& corner : corners) {
                if (corner[i] == no_node) continue;
                costs[corner[i]] = 0;
                queue.emplace(0, corner[i]);
            }
            while (!queue.empty()) {
                const auto [cost, at] = queue.top();
                queue.pop();
                if (cost != costs[at]) continue;
                for (auto j = arc_offsets[at]; j < arc_offsets[at + 1]; ++j) {
                    const auto& arc = arcs[j];
                    if (arc.weight >= costs[arc.to] || cost >= costs[arc.to] - arc.weight) continue;
                    costs[arc.to] = cost + arc.weight;
                    queue.emplace(costs[arc.to], arc.to);
                }
            }
        }
    }

    std::optional<Point> project(Cell start, Point target) const {
        const auto component = component_at(start);
        if (component == no_node) return {};
        const auto target_id = grid.id(target);
        if (component_at(target_id) == component) return target;
        // One representative per reachable region, ranked by distance to the click.
        auto best = std::make_pair(infinite_cost, no_cell);
        for (const auto anchor : component_anchors[component]) {
            best = std::min(best, std::make_pair(grid.estimate(target_id, anchor), anchor));
        }
        const auto anchor = grid.point(best.second);
        // Trace back from the click to the anchor. The first reachable center is
        // the nearest along this line, even if a wall separates both ends.
        const int dx = std::abs(anchor.x - target.x), dy = -std::abs(anchor.y - target.y);
        const int sx = target.x < anchor.x ? 1 : -1, sy = target.y < anchor.y ? 1 : -1;
        int error = dx + dy;
        while (component_at(grid.id(target)) != component) {
            const int twice = 2 * error;
            if (twice >= dy) { error += dy; target.x += sx; }
            if (twice <= dx) { error += dx; target.y += sy; }
        }
        return target;
    }

    int sector_index(Cell cell) const {
        const auto p = grid.point(cell);
        return p.x / span + (p.y / span) * columns;
    }

    NodeId add_node(Sector& sector, Cell cell) {
        const auto id = static_cast<NodeId>(nodes.size());
        nodes.push_back(cell);
        sector.nodes.push_back(id);
        return id;
    }

    NodeId portal(Sector& sector, Cell cell) {
        for (const auto id : sector.nodes) if (nodes[id] == cell) return id;
        return add_node(sector, cell);
    }

    void label(Sector& sector) {
        const auto center = sector.point((sector.height / 2) * sector.width + sector.width / 2);
        const auto add_region = [&](Cell cell) {
            sector.anchors.push_back(cell);
            if (method == Abstraction::mma) add_node(sector, cell);
        };
        if (sector.clear) {
            const auto representative = options.mma_representative == MmaRepresentative::centroid ?
                Point{sector.x + (sector.width - 1) / 2, sector.y + (sector.height - 1) / 2} : center;
            add_region(grid.id(representative));
            return;
        }
        sector.labels.assign(sector.size(), no_label);
        WorkBuffer<int> queue;
        for (int i = 0; i < sector.size(); ++i) {
            if (sector.labels[i] != no_label || !grid.open(grid.id(sector.point(i)))) continue;
            const auto label = static_cast<std::uint16_t>(sector.anchors.size());
            auto best = std::make_pair(infinite_cost, no_cell);
            std::int64_t sum_x = 0, sum_y = 0;
            queue.clear();
            queue.push_back(i);
            sector.labels[i] = label;
            for (std::size_t next = 0; next < queue.size(); ++next) {
                const auto at = sector.point(queue[next]);
                const auto cell = grid.id(at);
                best = std::min(best, std::make_pair(grid.estimate(grid.id(center), cell), cell));
                if (options.mma_representative == MmaRepresentative::centroid) {
                    sum_x += at.x - sector.x;
                    sum_y += at.y - sector.y;
                }
                for (const auto d : {Point{-1, 0}, Point{1, 0}, Point{0, -1}, Point{0, 1}}) {
                    const Point p{at.x + d.x, at.y + d.y};
                    if (!sector.contains(p)) continue;
                    const int local = sector.local(p);
                    if (sector.labels[local] != no_label || !can_cross(cell, grid.id(p))) continue;
                    sector.labels[local] = label;
                    queue.push_back(local);
                }
            }
            if (options.mma_representative == MmaRepresentative::centroid) {
                // Compare squared distances to the unrounded centroid in integer arithmetic.
                const auto count = static_cast<std::int64_t>(queue.size());
                std::pair<std::int64_t, Cell> closest{INT64_MAX, no_cell};
                for (const int cell : queue) {
                    const auto p = sector.point(cell);
                    const auto dx = count * (p.x - sector.x) - sum_x;
                    const auto dy = count * (p.y - sector.y) - sum_y;
                    closest = std::min(closest, std::make_pair(dx * dx + dy * dy, grid.id(p)));
                }
                best.second = closest.second;
            }
            add_region(best.second);
        }
        if (sector.anchors.size() <= 1) IndexBuffer<std::uint16_t>().swap(sector.labels);
    }

    std::size_t region_index(const Sector& sector, Cell cell) const {
        return sector.labels.empty() ? 0 : sector.labels[sector.local(grid.point(cell))];
    }

    NodeId region(const Sector& sector, Cell cell) const {
        return sector.nodes[region_index(sector, cell)];
    }

    void boundary(Sector& sector, bool east, IndexBuffer<Connection>& connections) {
        const auto index = &sector - sectors.data();
        auto& other = sectors[index + (east ? 1 : columns)];
        const auto count = east ? sector.height : sector.width;
        auto crossing = [&](int offset) {
            Point p{sector.x + (east ? sector.width - 1 : offset), sector.y + (east ? offset : sector.height - 1)};
            return std::make_pair(grid.id(p), grid.id({p.x + east, p.y + !east}));
        };
        if (method == Abstraction::hpa) {
            int first = -1;
            for (int i = 0; i <= count; ++i) {
                const auto [from, to] = i < count ? crossing(i) : std::make_pair(no_cell, no_cell);
                if (can_cross(from, to)) {
                    if (first < 0) first = i;
                } else if (first >= 0) {
                    auto add = [&](int offset) {
                        const auto [a, b] = crossing(offset);
                        const auto left = portal(sector, a);
                        const auto right = portal(other, b);
                        connections.push_back({left, right, 10});
                    };
                    if (options.hpa_portals == HpaPortals::interval) {
                        for (int at = first; at < i - 1; at += options.hpa_portal_stride) add(at);
                        add(i - 1);
                    } else if (options.hpa_portals == HpaPortals::midpoint || i - first < options.hpa_wide_entrance) {
                        add((first + i - 1) / 2);
                    } else {
                        add(first);
                        add(i - 1);
                    }
                    first = -1;
                }
            }
            return;
        }
        if (!movement && sector.clear && other.clear) {
            const auto a = sector.nodes.front(), b = other.nodes.front();
            const auto p = grid.point(nodes[a]);
            const auto offset = options.mma_crossing == MmaCrossing::median ? (count - 1) / 2 :
                east ? p.y - sector.y : p.x - sector.x;
            const auto [from, to] = crossing(offset);
            connections.push_back({a, b, grid.estimate(nodes[a], nodes[b]), from, to});
            return;
        }
        if (options.mma_crossing == MmaCrossing::median) {
            std::map<std::pair<NodeId, NodeId>, std::vector<std::pair<Cell, Cell>>> candidates;
            for (int i = 0; i < count; ++i) {
                const auto [from, to] = crossing(i);
                if (can_cross(from, to)) {
                    candidates[{region(sector, from), region(other, to)}].emplace_back(from, to);
                }
            }
            for (const auto& [nodes_in_pair, crossings] : candidates) {
                const auto [a, b] = nodes_in_pair;
                const auto [from, to] = crossings[(crossings.size() - 1) / 2];
                connections.push_back({a, b, grid.estimate(nodes[a], nodes[b]), from, to});
            }
            return;
        }
        std::map<std::pair<NodeId, NodeId>, std::tuple<Cost, Cell, Cell>> best;
        for (int i = 0; i < count; ++i) {
            const auto [from, to] = crossing(i);
            if (!can_cross(from, to)) continue;
            const auto a = region(sector, from), b = region(other, to);
            const auto score = grid.estimate(nodes[a], from) + grid.estimate(nodes[b], to);
            const auto [it, inserted] = best.try_emplace({a, b}, score, from, to);
            if (!inserted) it->second = std::min(it->second, std::make_tuple(score, from, to));
        }
        for (const auto& [pair, candidate] : best) {
            const auto [score, from, to] = candidate;
            connections.push_back({pair.first, pair.second, grid.estimate(nodes[pair.first], nodes[pair.second]), from, to});
        }
    }

    void connect_portals(const Sector& sector, IndexBuffer<Connection>& connections) {
        for (std::size_t i = 0; i + 1 < sector.nodes.size(); ++i) {
            const auto a = sector.nodes[i];
            const auto from = nodes[a];
            LocalTree tree;
            if (!sector.clear) tree = local_tree(grid, sector, from, no_cell, movement.get());
            for (std::size_t j = i + 1; j < sector.nodes.size(); ++j) {
                const auto b = sector.nodes[j];
                const auto to = nodes[b];
                const auto cost = sector.clear ? grid.estimate(from, to) : tree.distances[sector.local(grid.point(to))];
                if (cost != infinite_cost) connections.push_back({a, b, cost});
            }
        }
    }

    SearchResult find(Cell start, Cell goal, std::uint64_t budget,
                      const std::function<void(const Event&)>& report, std::vector<Point>* waypoints = nullptr,
                      const std::function<bool(Point, Point)>& crossing_allowed = {}) const {
        SearchResult result;
        if (!grid.open(start) || !grid.open(goal)) return result;
        const auto& first = sectors[sector_index(start)];
        const auto& last = sectors[sector_index(goal)];
        const auto size = static_cast<NodeId>(nodes.size());
        const bool hpa = method == Abstraction::hpa;
        const auto origin = hpa ? size : region(first, start);
        const auto end = hpa ? size + 1 : region(last, goal);
        if (!budget && !report && component_at(start) != component_at(goal)) return result;
        std::vector<Arc> start_portals, goal_portals;
        if (hpa) {
            auto links = [&](const Sector& sector, Cell from, std::vector<Arc>& out) {
                LocalTree tree;
                if (!sector.clear) tree = local_tree(grid, sector, from, no_cell, movement.get());
                for (const auto portal : sector.nodes) {
                    const auto to = nodes[portal];
                    const auto cost = sector.clear ? grid.estimate(from, to) : tree.distances[sector.local(grid.point(to))];
                    if (cost != infinite_cost) out.push_back({portal, cost});
                }
                if (&first == &last && from == start) {
                    const auto cost = sector.clear ? grid.estimate(from, goal) : tree.distances[sector.local(grid.point(goal))];
                    if (cost != infinite_cost) out.push_back({end, cost});
                }
            };
            links(first, start, start_portals);
            links(last, goal, goal_portals);
        }
        const auto cell = [&](NodeId id) { return id == size ? start : id == size + 1 ? goal : nodes[id]; };
        const auto estimate = [&](NodeId id) {
            auto bound = grid.estimate(cell(id), cell(end));
            if (!hpa) for (const auto& costs : landmark_costs) {
                if (costs.empty() || costs[id] == infinite_cost || costs[end] == infinite_cost) continue;
                bound = std::max(bound, std::max(costs[id], costs[end]) - std::min(costs[id], costs[end]));
            }
            return bound;
        };
        WorkBuffer<Cost> best(size + (hpa ? 2 : 0), infinite_cost);
        struct Parent { NodeId id = no_node; Cell exit = no_cell, entry = no_cell; };
        WorkBuffer<Parent> parents(best.size());
        using Entry = std::tuple<std::uint64_t, Cost, NodeId>;
        std::priority_queue<Entry, WorkBuffer<Entry>, std::greater<Entry>> queue;
        best[origin] = 0;
        queue.emplace(estimate(origin), estimate(origin), origin);
        if (report) report({EventType::abstract_discover, cell(origin), no_cell, 0});
        while (!queue.empty()) {
            const auto [f, h, at] = queue.top();
            queue.pop();
            const auto g = best[at];
            if (f != std::uint64_t(g) + h) continue;
            if (budget && result.stats.abstract_expanded >= budget) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            ++result.stats.abstract_expanded;
            if (report) report({EventType::abstract_expand, cell(at), no_cell, g});
            if (at == end) break;
            auto visit = [&](Arc edge, const Crossing* crossing = nullptr) {
                if (crossing_allowed && at < size && edge.to < size) {
                    const auto from = crossing ? crossing->exit : cell(at);
                    const auto to = crossing ? crossing->entry : cell(edge.to);
                    if (sector_index(from) != sector_index(to) && !crossing_allowed(grid.point(from), grid.point(to))) return;
                }
                if (edge.weight >= infinite_cost - g) return;
                const auto cost = g + edge.weight;
                if (cost >= best[edge.to]) return;
                best[edge.to] = cost;
                parents[edge.to] = {at, crossing ? crossing->exit : no_cell, crossing ? crossing->entry : no_cell};
                const auto heuristic = estimate(edge.to);
                queue.emplace(std::uint64_t(cost) + heuristic, heuristic, edge.to);
                if (report) report({EventType::abstract_discover, cell(edge.to), cell(at), cost});
            };
            if (at == size) {
                for (const auto arc : start_portals) visit(arc);
            } else {
                if (hpa) {
                    for (auto i = arc_offsets[at]; i < arc_offsets[at + 1]; ++i) visit(arcs[i]);
                    const auto edge = std::find_if(goal_portals.begin(), goal_portals.end(), [&](Arc arc) { return arc.to == at; });
                    if (edge != goal_portals.end()) visit({end, edge->weight});
                } else {
                    for (auto i = arc_offsets[at]; i < arc_offsets[at + 1]; ++i) visit(arcs[i], &mma_crossings[i]);
                }
            }
        }
        if (best[end] == infinite_cost) return result;
        WorkBuffer<NodeId> route;
        for (NodeId id = end; id != origin; id = parents[id].id) route.push_back(id);
        std::reverse(route.begin(), route.end());
        std::vector<Point> stages;
        auto& points = waypoints ? *waypoints : stages;
        Cell previous = start;
        auto append = [&](Cell next) {
            if (next != previous) points.push_back(grid.point(next));
            previous = next;
        };
        for (const auto node : route) {
            if (hpa) append(cell(node));
            else { append(parents[node].exit); append(parents[node].entry); }
        }
        append(goal);
        if (waypoints) {
            result.status = SearchStatus::found;
            return result;
        }
        result.cost = 0;
        result.path.push_back(grid.point(start));
        auto current = start;
        auto refine = [&](Cell next) {
            const auto block = sector_index(current);
            if (block == sector_index(next)) {
                if (!append_local(grid, sectors[block], current, next, result, movement.get())) {
                    throw std::logic_error("Invalid hierarchical edge");
                }
            } else {
                result.cost += 10;
                result.path.push_back(grid.point(next));
            }
            current = next;
        };
        for (std::size_t stage = 0; stage < stages.size();) {
            if (stage + 1 < stages.size()) {
                const auto from = grid.point(current);
                const detail::SectorWindow window(grid, movement ? *movement : static_cast<const Graph&>(grid), from, span);
                if (detail::append_portal_shortcut(window, stages, stage, budget, result,
                    [&](Point a, Point b) { return detail::grid_step(grid, movement.get(), a, b); })) {
                    current = grid.id(result.path.back());
                    continue;
                }
            }
            refine(grid.id(stages[stage++]));
        }
        result.status = SearchStatus::found;
        result.stats.refined = result.path.size();
        if (report) for (const auto p : result.path) report({EventType::refine, grid.id(p)});
        return result;
    }
};

Hierarchy::Hierarchy(const Grid& grid, Abstraction method, int sector_size)
    : Hierarchy(grid, method, HierarchyOptions{sector_size}) {}

Hierarchy::Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options)
    : Hierarchy(grid, method, options, {}) {}

Hierarchy::Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options,
                     std::shared_ptr<const Graph> movement) {
    if (grid.depth() != 1 || options.sector_size < 4 || options.sector_size > 64 || options.sector_size % 2 ||
        (method != Abstraction::hpa && method != Abstraction::mma) ||
        options.hpa_portals < HpaPortals::adaptive || options.hpa_portals > HpaPortals::interval ||
        options.hpa_wide_entrance < 2 || options.hpa_wide_entrance > 64 ||
        options.hpa_portal_stride < 2 || options.hpa_portal_stride > 64 ||
        options.mma_representative < MmaRepresentative::sector_center || options.mma_representative > MmaRepresentative::centroid ||
        options.mma_crossing < MmaCrossing::nearest || options.mma_crossing > MmaCrossing::median) {
        throw std::invalid_argument("Invalid hierarchy configuration");
    }
    impl_ = std::make_unique<Implementation>(grid, method, options, std::move(movement));
}
Hierarchy::~Hierarchy() = default;
Hierarchy::Hierarchy(Hierarchy&&) noexcept = default;
Hierarchy& Hierarchy::operator=(Hierarchy&&) noexcept = default;
std::size_t Hierarchy::node_count() const noexcept { return impl_->nodes.size(); }

Squad::NavigationMarkers Squad::navigation_markers(Layer layer, int side) const {
    NavigationMarkers markers;
    const auto index = indexes_.find({layer, side});
    if (index == indexes_.end()) return markers;
    // HAA merges the per-size HPA portal graphs. This index contains exactly
    // the portals for this size, including the terrain-aware fallback.
    const auto& graph = *index->second->impl_;
    markers.nodes.assign(graph.nodes.begin(), graph.nodes.end());
    std::sort(markers.nodes.begin(), markers.nodes.end());
    for (const auto& crossing : graph.mma_crossings) markers.crossings.push_back(crossing.exit);
    std::sort(markers.crossings.begin(), markers.crossings.end());
    markers.crossings.erase(std::unique(markers.crossings.begin(), markers.crossings.end()), markers.crossings.end());
    return markers;
}
std::size_t Hierarchy::edge_count() const noexcept { return impl_->arcs.size(); }
SearchResult Hierarchy::find(Point start, Point goal, std::uint64_t budget,
                             const std::function<void(const Event&)>& on_event) const {
    return impl_->find(impl_->grid.id(start), impl_->grid.id(goal), budget, on_event);
}
HierarchyPlan Hierarchy::plan(Point start, Point goal, std::uint64_t budget,
                              const std::function<void(const Event&)>& on_event) const {
    HierarchyPlan result;
    const auto search = impl_->find(impl_->grid.id(start), impl_->grid.id(goal), budget, on_event, &result.waypoints);
    result.status = search.status;
    result.stats = search.stats;
    return result;
}

HierarchyPlan Hierarchy::plan_avoiding(Point start, Point goal, std::uint64_t budget,
                                      const std::function<bool(Point, Point)>& crossing_allowed) const {
    HierarchyPlan result;
    const auto search = impl_->find(impl_->grid.id(start), impl_->grid.id(goal), budget, {}, &result.waypoints, crossing_allowed);
    result.status = search.status;
    result.stats = search.stats;
    return result;
}

bool Hierarchy::connected(Point from, Point to) const {
    const auto first = impl_->component_at(impl_->grid.id(from));
    return first != no_node && first == impl_->component_at(impl_->grid.id(to));
}

void Hierarchy::prepare_mma_landmarks() { impl_->prepare_landmarks(); }

std::optional<Point> Hierarchy::project_reachable(Point from, Point target) const {
    return impl_->project(impl_->grid.id(from), target);
}

SearchResult Hierarchy::refine(Point from, Point to) const {
    SearchResult result;
    const auto& grid = impl_->grid;
    const auto a = grid.id(from), b = grid.id(to);
    if (!grid.open(a) || !grid.open(b)) return result;
    result.cost = 0;
    result.path.push_back(from);
    const auto block = impl_->sector_index(a);
    if (impl_->sector_index(b) == block) {
        if (!append_local(grid, impl_->sectors[block], a, b, result, impl_->movement.get())) return {};
    } else {
        if (std::abs(from.x - to.x) + std::abs(from.y - to.y) != 1 || !impl_->can_cross(a, b)) return {};
        result.path.push_back(to);
        result.cost = 10;
    }
    result.status = SearchStatus::found;
    return result;
}

struct AnnotatedHierarchy::Implementation {
    struct Link {
        NodeId to;
        std::array<Cost, 7> cost;
    };
    int span, columns;
    std::array<std::optional<Grid>, 7> profiles;
    std::vector<Sector> sectors;
    IndexBuffer<Cell> cells;
    IndexBuffer<std::size_t> offsets;
    IndexBuffer<Link> edges;

    Implementation(const Grid& source, const std::vector<int>& footprints, const HierarchyOptions& options)
        : span(options.sector_size), columns(span > 0 ? (source.width() - 1) / span + 1 : 0) {
        if (source.depth() != 1 || footprints.empty() || span < 4 || span > 64 || span % 2)
            throw std::invalid_argument("Invalid annotated hierarchy configuration");
        for (int y = 0; y < source.height(); y += span) for (int x = 0; x < source.width(); x += span) {
            sectors.push_back({x, y, std::min(span, source.width() - x), std::min(span, source.height() - y), false});
        }
        std::map<Cell, NodeId> ids;
        std::vector<std::map<NodeId, std::array<Cost, 7>>> connections;
        const auto node = [&](Cell cell) {
            const auto [it, added] = ids.try_emplace(cell, static_cast<NodeId>(cells.size()));
            if (added) {
                cells.push_back(cell);
                connections.emplace_back();
                sectors[sector(source.point(cell))].nodes.push_back(it->second);
            }
            return it->second;
        };
        for (const auto side : footprints) {
            if (side < 1 || side > 7) throw std::invalid_argument("Invalid annotated footprint");
            auto& profile = profiles[side - 1];
            if (profile) continue;
            profile.emplace(source.with_footprint(side));
            const Hierarchy temporary(*profile, Abstraction::hpa, options);
            const auto& graph = *temporary.impl_;
            std::vector<NodeId> remap;
            remap.reserve(graph.nodes.size());
            for (const auto cell : graph.nodes) remap.push_back(node(cell));
            for (NodeId from = 0; from < static_cast<NodeId>(remap.size()); ++from) {
                for (auto i = graph.arc_offsets[from]; i < graph.arc_offsets[from + 1]; ++i) {
                    const auto& arc = graph.arcs[i];
                    auto& links = connections[remap[from]];
                    const auto [it, inserted] = links.try_emplace(remap[arc.to]);
                    if (inserted) it->second.fill(infinite_cost);
                    it->second[side - 1] = std::min(it->second[side - 1], arc.weight);
                }
            }
        }
        for (const auto& row : connections) {
            offsets.push_back(edges.size());
            for (const auto& [to, weights] : row) edges.push_back({to, weights});
        }
        offsets.push_back(edges.size());
    }

    int sector(Point p) const { return p.x / span + p.y / span * columns; }

    SearchResult find(Point start, Point goal, int footprint, const SearchOptions& options,
                      std::vector<Point>* waypoints = nullptr) const {
        if (footprint < 1 || footprint > 7 || !profiles[footprint - 1])
            throw std::invalid_argument("Footprint was not registered in this annotated hierarchy");
        const auto& grid = *profiles[footprint - 1];
        const auto from = grid.id(start), to = grid.id(goal);
        SearchResult result;
        if (!grid.open(from) || !grid.open(to)) return result;
        const auto root = static_cast<NodeId>(cells.size()), end = root + 1;
        const auto cell = [&](NodeId at) { return at == root ? from : at == end ? to : cells[at]; };
        const auto a = sector(start), b = sector(goal);
        const auto initial = local_tree(grid, sectors[a], from);
        const auto final = local_tree(grid, sectors[b], to);
        WorkBuffer<Cost> cost(cells.size() + 2, infinite_cost);
        WorkBuffer<NodeId> parent(cost.size(), no_node);
        using Entry = std::tuple<std::uint64_t, Cost, NodeId>;
        std::priority_queue<Entry, WorkBuffer<Entry>, std::greater<Entry>> queue;
        cost[root] = 0;
        queue.emplace(grid.estimate(from, to), 0, root);
        if (options.on_event) options.on_event({EventType::abstract_discover, from, no_cell, 0});
        while (!queue.empty()) {
            const auto [estimate, distance, at] = queue.top();
            queue.pop();
            if (cost[at] != distance) continue;
            if (options.max_expanded && result.stats.abstract_expanded >= options.max_expanded) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            ++result.stats.abstract_expanded;
            if (options.on_event) options.on_event({EventType::abstract_expand, cell(at), no_cell, distance});
            if (at == end) break;
            const auto visit = [&](NodeId next, Cost weight) {
                if (weight >= infinite_cost - distance || distance + weight >= cost[next]) return;
                cost[next] = distance + weight;
                parent[next] = at;
                queue.emplace(std::uint64_t(cost[next]) + grid.estimate(cell(next), to), cost[next], next);
                if (options.on_event) options.on_event({EventType::abstract_discover, cell(next), cell(at), cost[next]});
            };
            if (at == root) {
                for (const auto node : sectors[a].nodes)
                    visit(node, initial.distances[sectors[a].local(grid.point(cell(node)))]);
                if (a == b) visit(end, initial.distances[sectors[a].local(goal)]);
            } else {
                for (auto i = offsets[at]; i < offsets[at + 1]; ++i) visit(edges[i].to, edges[i].cost[footprint - 1]);
                const auto p = grid.point(cell(at));
                if (sector(p) == b) visit(end, final.distances[sectors[b].local(p)]);
            }
        }
        if (cost[end] == infinite_cost) return result;
        std::vector<Cell> route;
        for (auto at = end; at != root; at = parent[at]) route.push_back(cell(at));
        if (waypoints) {
            Cell previous = from;
            for (auto next = route.rbegin(); next != route.rend(); ++next) {
                if (*next != previous) waypoints->push_back(grid.point(*next));
                previous = *next;
            }
            result.status = SearchStatus::found;
            return result;
        }
        result.path.push_back(start);
        result.cost = 0;
        auto current = from;
        for (auto next = route.rbegin(); next != route.rend(); ++next) {
            const auto block = sector(grid.point(current));
            if (block == sector(grid.point(*next))) {
                if (!append_local(grid, sectors[block], current, *next, result))
                    throw std::logic_error("Invalid annotated hierarchy edge");
            } else {
                result.cost += 10;
                result.path.push_back(grid.point(*next));
            }
            current = *next;
        }
        result.status = SearchStatus::found;
        result.stats.refined = result.path.size();
        if (options.on_event) for (const auto p : result.path) options.on_event({EventType::refine, grid.id(p)});
        return result;
    }
};

AnnotatedHierarchy::AnnotatedHierarchy(const Grid& grid, const std::vector<int>& footprints, const HierarchyOptions& options)
    : impl_(std::make_unique<Implementation>(grid, footprints, options)) {}
AnnotatedHierarchy::~AnnotatedHierarchy() = default;
AnnotatedHierarchy::AnnotatedHierarchy(AnnotatedHierarchy&&) noexcept = default;
AnnotatedHierarchy& AnnotatedHierarchy::operator=(AnnotatedHierarchy&&) noexcept = default;
std::size_t AnnotatedHierarchy::node_count() const noexcept { return impl_->cells.size(); }
std::size_t AnnotatedHierarchy::edge_count() const noexcept { return impl_->edges.size(); }
SearchResult AnnotatedHierarchy::find(Point start, Point goal, int footprint, const SearchOptions& options) const {
    return impl_->find(start, goal, footprint, options);
}
HierarchyPlan AnnotatedHierarchy::plan(Point start, Point goal, int footprint, std::uint64_t budget,
                                       const std::function<void(const Event&)>& on_event) const {
    HierarchyPlan result;
    const auto search = impl_->find(start, goal, footprint, {Algorithm::astar, budget, on_event}, &result.waypoints);
    result.status = search.status;
    result.stats = search.stats;
    return result;
}

} // namespace pathlab
