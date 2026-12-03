#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <cstdlib>
#include <map>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace pathlab {
namespace {

using NodeId = std::int32_t;
constexpr NodeId no_node = -1;
constexpr std::uint16_t no_label = UINT16_MAX;

struct Arc {
    NodeId to;
    Cost weight;
    Cell exit = no_cell, entry = no_cell;
};

struct Node {
    Cell cell;
    std::vector<Arc> arcs;
};

struct Sector {
    int x, y, width, height;
    bool clear = true;
    std::vector<NodeId> nodes;
    std::vector<std::uint16_t> labels;

    int local(Point p) const { return p.x - x + (p.y - y) * width; }
    Point point(int local) const { return {x + local % width, y + local / width}; }
    bool contains(Point p) const {
        return p.x >= x && p.x < x + width && p.y >= y && p.y < y + height;
    }
    int size() const { return width * height; }
};

struct LocalTree {
    std::vector<Cost> distances;
    std::vector<int> parents;
};

LocalTree local_tree(const Grid& grid, const Sector& sector, Cell origin, Cell goal = no_cell) {
    const int start = sector.local(grid.point(origin));
    LocalTree tree{std::vector<Cost>(sector.size(), infinite_cost), std::vector<int>(sector.size(), -1)};
    using Entry = std::tuple<Cost, Cost, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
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
        for (const auto neighbor : grid.neighbors(cell)) {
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

bool append_local(const Grid& grid, const Sector& sector, Cell from, Cell to, SearchResult& result) {
    if (from == to) return true;
    if (sector.clear) {
        auto p = grid.point(from);
        const auto goal = grid.point(to);
        const auto sign = [](int value) { return (value > 0) - (value < 0); };
        result.cost += grid.estimate(from, to);
        while (p.x != goal.x || p.y != goal.y) {
            p.x += sign(goal.x - p.x);
            p.y += sign(goal.y - p.y);
            result.path.push_back(p);
        }
        return true;
    }
    const auto tree = local_tree(grid, sector, from, to);
    int at = sector.local(grid.point(to));
    if (tree.distances[at] == infinite_cost) return false;
    result.cost += tree.distances[at];
    const auto begin = result.path.size();
    for (; tree.parents[at] >= 0; at = tree.parents[at]) result.path.push_back(sector.point(at));
    std::reverse(result.path.begin() + begin, result.path.end());
    return true;
}

} // namespace

struct Hierarchy::Implementation {
    Grid grid;
    Abstraction method;
    HierarchyOptions options;
    int span, columns;
    std::vector<Sector> sectors;
    std::vector<Node> nodes;
    std::size_t arcs = 0;

    Implementation(const Grid& source, Abstraction abstraction, const HierarchyOptions& settings)
        : grid(source), method(abstraction), options(settings), span(options.sector_size),
          columns((grid.width() + span - 1) / span) {
        for (int y = 0; y < grid.height(); y += span) {
            for (int x = 0; x < grid.width(); x += span) {
                Sector sector{x, y, std::min(span, grid.width() - x), std::min(span, grid.height() - y)};
                for (int i = 0; i < sector.size() && sector.clear; ++i) sector.clear = grid.open(grid.id(sector.point(i)));
                sectors.push_back(std::move(sector));
                if (method == Abstraction::mma) label(sectors.back());
            }
        }
        for (auto& sector : sectors) {
            if (sector.x + sector.width < grid.width()) boundary(sector, true);
            if (sector.y + sector.height < grid.height()) boundary(sector, false);
        }
        if (method == Abstraction::hpa) for (const auto& sector : sectors) connect_portals(sector);
    }

    int sector_index(Cell cell) const {
        const auto p = grid.point(cell);
        return p.x / span + (p.y / span) * columns;
    }

    NodeId add_node(Sector& sector, Cell cell) {
        const auto id = static_cast<NodeId>(nodes.size());
        nodes.push_back({cell, {}});
        sector.nodes.push_back(id);
        return id;
    }

    void connect(NodeId a, NodeId b, Cost weight, Cell from = no_cell, Cell to = no_cell) {
        nodes[a].arcs.push_back({b, weight, from, to});
        nodes[b].arcs.push_back({a, weight, to, from});
        arcs += 2;
    }

    NodeId portal(Sector& sector, Cell cell) {
        for (const auto id : sector.nodes) if (nodes[id].cell == cell) return id;
        return add_node(sector, cell);
    }

    void label(Sector& sector) {
        const auto center = sector.point((sector.height / 2) * sector.width + sector.width / 2);
        if (sector.clear) {
            const auto representative = options.mma_representative == MmaRepresentative::centroid ?
                Point{sector.x + (sector.width - 1) / 2, sector.y + (sector.height - 1) / 2} : center;
            add_node(sector, grid.id(representative));
            return;
        }
        sector.labels.assign(sector.size(), no_label);
        std::vector<int> queue;
        for (int i = 0; i < sector.size(); ++i) {
            if (sector.labels[i] != no_label || !grid.open(grid.id(sector.point(i)))) continue;
            const auto label = static_cast<std::uint16_t>(sector.nodes.size());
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
                    if (sector.labels[local] != no_label || !grid.open(grid.id(p))) continue;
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
            add_node(sector, best.second);
        }
        if (sector.nodes.size() <= 1) std::vector<std::uint16_t>().swap(sector.labels);
    }

    NodeId region(const Sector& sector, Cell cell) const {
        return sector.nodes[sector.labels.empty() ? 0 : sector.labels[sector.local(grid.point(cell))]];
    }

    void boundary(Sector& sector, bool east) {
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
                if (grid.open(from) && grid.open(to)) {
                    if (first < 0) first = i;
                } else if (first >= 0) {
                    auto add = [&](int offset) {
                        const auto [a, b] = crossing(offset);
                        const auto left = portal(sector, a);
                        const auto right = portal(other, b);
                        connect(left, right, 10);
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
        if (options.mma_crossing == MmaCrossing::median) {
            std::map<std::pair<NodeId, NodeId>, std::vector<std::pair<Cell, Cell>>> candidates;
            for (int i = 0; i < count; ++i) {
                const auto [from, to] = crossing(i);
                if (grid.open(from) && grid.open(to)) {
                    candidates[{region(sector, from), region(other, to)}].emplace_back(from, to);
                }
            }
            for (const auto& [nodes_in_pair, crossings] : candidates) {
                const auto [a, b] = nodes_in_pair;
                const auto [from, to] = crossings[(crossings.size() - 1) / 2];
                connect(a, b, grid.estimate(nodes[a].cell, nodes[b].cell), from, to);
            }
            return;
        }
        std::map<std::pair<NodeId, NodeId>, std::tuple<Cost, Cell, Cell>> best;
        for (int i = 0; i < count; ++i) {
            const auto [from, to] = crossing(i);
            if (!grid.open(from) || !grid.open(to)) continue;
            const auto a = region(sector, from), b = region(other, to);
            const auto score = grid.estimate(nodes[a].cell, from) + grid.estimate(nodes[b].cell, to);
            const auto [it, inserted] = best.try_emplace({a, b}, score, from, to);
            if (!inserted) it->second = std::min(it->second, std::make_tuple(score, from, to));
        }
        for (const auto& [pair, candidate] : best) {
            const auto [score, from, to] = candidate;
            connect(pair.first, pair.second, grid.estimate(nodes[pair.first].cell, nodes[pair.second].cell), from, to);
        }
    }

    void connect_portals(const Sector& sector) {
        for (std::size_t i = 0; i + 1 < sector.nodes.size(); ++i) {
            const auto a = sector.nodes[i];
            const auto from = nodes[a].cell;
            LocalTree tree;
            if (!sector.clear) tree = local_tree(grid, sector, from);
            for (std::size_t j = i + 1; j < sector.nodes.size(); ++j) {
                const auto b = sector.nodes[j];
                const auto to = nodes[b].cell;
                const auto cost = sector.clear ? grid.estimate(from, to) : tree.distances[sector.local(grid.point(to))];
                if (cost != infinite_cost) connect(a, b, cost);
            }
        }
    }

    SearchResult find(Cell start, Cell goal, std::uint64_t budget,
                      const std::function<void(const Event&)>& report, std::vector<Point>* waypoints = nullptr) const {
        SearchResult result;
        if (!grid.open(start) || !grid.open(goal)) return result;
        const auto& first = sectors[sector_index(start)];
        const auto& last = sectors[sector_index(goal)];
        const auto size = static_cast<NodeId>(nodes.size());
        const bool hpa = method == Abstraction::hpa;
        const auto origin = hpa ? size : region(first, start);
        const auto end = hpa ? size + 1 : region(last, goal);
        std::vector<Arc> start_portals, goal_portals;
        if (hpa) {
            auto links = [&](const Sector& sector, Cell from, std::vector<Arc>& out) {
                LocalTree tree;
                if (!sector.clear) tree = local_tree(grid, sector, from);
                for (const auto portal : sector.nodes) {
                    const auto to = nodes[portal].cell;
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
        const auto cell = [&](NodeId id) { return id == size ? start : id == size + 1 ? goal : nodes[id].cell; };
        const auto estimate = [&](NodeId id) { return grid.estimate(cell(id), cell(end)); };
        std::vector<Cost> best(size + (hpa ? 2 : 0), infinite_cost);
        struct Parent { NodeId id = no_node; Cell exit = no_cell, entry = no_cell; };
        std::vector<Parent> parents(best.size());
        using Entry = std::tuple<std::uint64_t, Cost, NodeId>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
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
            auto visit = [&](Arc edge) {
                if (edge.weight >= infinite_cost - g) return;
                const auto cost = g + edge.weight;
                if (cost >= best[edge.to]) return;
                best[edge.to] = cost;
                parents[edge.to] = {at, edge.exit, edge.entry};
                const auto heuristic = estimate(edge.to);
                queue.emplace(std::uint64_t(cost) + heuristic, heuristic, edge.to);
                if (report) report({EventType::abstract_discover, cell(edge.to), cell(at), cost});
            };
            if (at == size) {
                for (const auto arc : start_portals) visit(arc);
            } else {
                for (const auto arc : nodes[at].arcs) visit(arc);
                if (hpa) {
                    const auto edge = std::find_if(goal_portals.begin(), goal_portals.end(), [&](Arc arc) { return arc.to == at; });
                    if (edge != goal_portals.end()) visit({end, edge->weight});
                }
            }
        }
        if (best[end] == infinite_cost) return result;
        std::vector<NodeId> route;
        for (NodeId id = end; id != origin; id = parents[id].id) route.push_back(id);
        std::reverse(route.begin(), route.end());
        if (waypoints) {
            Cell previous = start;
            auto append = [&](Cell next) {
                if (next != previous) waypoints->push_back(grid.point(next));
                previous = next;
            };
            for (const auto node : route) {
                if (hpa) append(cell(node));
                else { append(parents[node].exit); append(parents[node].entry); }
            }
            append(goal);
            result.status = SearchStatus::found;
            return result;
        }
        result.cost = 0;
        result.path.push_back(grid.point(start));
        auto current = start;
        auto refine = [&](Cell next) {
            const auto block = sector_index(current);
            if (block == sector_index(next)) {
                if (!append_local(grid, sectors[block], current, next, result)) {
                    throw std::logic_error("Invalid hierarchical edge");
                }
            } else {
                result.cost += 10;
                result.path.push_back(grid.point(next));
            }
            current = next;
        };
        for (const auto node : route) {
            if (hpa) refine(cell(node));
            else {
                refine(parents[node].exit);
                refine(parents[node].entry);
            }
        }
        refine(goal);
        result.status = SearchStatus::found;
        result.stats.refined = result.path.size();
        if (report) for (const auto p : result.path) report({EventType::refine, grid.id(p)});
        return result;
    }
};

Hierarchy::Hierarchy(const Grid& grid, Abstraction method, int sector_size)
    : Hierarchy(grid, method, HierarchyOptions{sector_size}) {}

Hierarchy::Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options) {
    if (grid.depth() != 1 || options.sector_size < 4 || options.sector_size > 64 || options.sector_size % 2 ||
        (method != Abstraction::hpa && method != Abstraction::mma) ||
        options.hpa_portals < HpaPortals::adaptive || options.hpa_portals > HpaPortals::interval ||
        options.hpa_wide_entrance < 2 || options.hpa_wide_entrance > 64 ||
        options.hpa_portal_stride < 2 || options.hpa_portal_stride > 64 ||
        options.mma_representative < MmaRepresentative::sector_center || options.mma_representative > MmaRepresentative::centroid ||
        options.mma_crossing < MmaCrossing::nearest || options.mma_crossing > MmaCrossing::median) {
        throw std::invalid_argument("Invalid hierarchy configuration");
    }
    impl_ = std::make_unique<Implementation>(grid, method, options);
}
Hierarchy::~Hierarchy() = default;
Hierarchy::Hierarchy(Hierarchy&&) noexcept = default;
Hierarchy& Hierarchy::operator=(Hierarchy&&) noexcept = default;
std::size_t Hierarchy::node_count() const noexcept { return impl_->nodes.size(); }
std::size_t Hierarchy::edge_count() const noexcept { return impl_->arcs; }
SearchResult Hierarchy::find(Point start, Point goal, std::uint64_t budget,
                             const std::function<void(const Event&)>& on_event) const {
    return impl_->find(impl_->grid.id(start), impl_->grid.id(goal), budget, on_event);
}
HierarchyPlan Hierarchy::plan(Point start, Point goal, std::uint64_t budget) const {
    HierarchyPlan result;
    result.status = impl_->find(impl_->grid.id(start), impl_->grid.id(goal), budget, {}, &result.waypoints).status;
    return result;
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
        if (!append_local(grid, impl_->sectors[block], a, b, result)) return {};
    } else {
        if (std::abs(from.x - to.x) + std::abs(from.y - to.y) != 1) return {};
        result.path.push_back(to);
        result.cost = 10;
    }
    result.status = SearchStatus::found;
    return result;
}

} // namespace pathlab
