#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <queue>
#include <stdexcept>

namespace pathlab {

struct SubgoalGraph::Implementation {
    using ArcList = detail::Buffer<Edge, MemoryKind::hierarchy>;
    Grid grid;
    detail::Buffer<Cell, MemoryKind::hierarchy> index, cells;
    std::vector<ArcList> arcs;

    struct Wave {
        const Implementation& owner;
        detail::Buffer<Cell, MemoryKind::workspace> parent, queue;
        detail::Buffer<std::uint32_t, MemoryKind::workspace> seen;
        std::uint32_t epoch = 0;

        explicit Wave(const Implementation& graph)
            : owner(graph), parent(graph.grid.size()), seen(graph.grid.size()) {}

        template<class Visit>
        bool reach(Cell start, Cell target, const Visit& visit) {
            const auto& grid = owner.grid;
            if (++epoch == 0) { std::fill(seen.begin(), seen.end(), 0); ++epoch; }
            queue.assign(1, start);
            seen[start] = epoch;
            for (std::size_t i = 0; i < queue.size(); ++i) {
                const auto cell = queue[i];
                visit(cell);
                if (cell == target) return true;
                if (cell != start && owner.index[cell] != no_cell) continue;
                const auto cost = grid.estimate(start, cell);
                for (const auto edge : grid.neighbors(cell)) {
                    if (seen[edge.cell] == epoch || cost + edge.cost != grid.estimate(start, edge.cell)) continue;
                    seen[edge.cell] = epoch;
                    parent[edge.cell] = cell;
                    queue.push_back(edge.cell);
                }
            }
            return false;
        }

        void append(Cell start, Cell target, std::vector<Point>& path) const {
            const auto begin = path.size();
            for (auto cell = target; cell != start; cell = parent[cell]) path.push_back(owner.grid.point(cell));
            std::reverse(path.begin() + begin, path.end());
        }
    };

    Implementation(const Grid& map, std::uint64_t remaining) : grid(map) {
        if (grid.depth() != 1 || grid.size() > 262144)
            throw std::invalid_argument("Subgoal graph needs a 2D grid with at most 262144 cells");
        index.assign(grid.size(), no_cell);
        for (Cell cell = 0; cell < grid.size(); ++cell) {
            if (!grid.open(cell)) continue;
            const auto p = grid.point(cell);
            bool corner = false;
            for (int dy : {-1, 1}) for (int dx : {-1, 1}) {
                if (grid.neighbor(cell, dx, 0) != no_cell && grid.neighbor(cell, 0, dy) != no_cell &&
                    !grid.open(grid.id({p.x + dx, p.y + dy}))) corner = true;
            }
            if (!corner) continue;
            index[cell] = static_cast<Cell>(cells.size());
            cells.push_back(cell);
        }
        arcs.resize(cells.size());
        Wave wave(*this);
        for (Cell id = 0; id < static_cast<Cell>(cells.size()); ++id) {
            wave.reach(cells[id], no_cell, [&](Cell reached) {
                if (!remaining) throw std::length_error("Subgoal graph preprocessing budget exhausted");
                --remaining;
                const auto to = index[reached];
                if (to != no_cell && to != id) arcs[id].push_back({to, grid.estimate(cells[id], reached)});
            });
        }
    }

    SearchResult find(Point start, Point goal, const SearchOptions& options) const {
        const auto from = grid.id(start), to = grid.id(goal);
        SearchResult result;
        if (!grid.open(from) || !grid.open(to)) return result;
        using Entry = std::tuple<std::uint64_t, Cost, Cell>;
        std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> frontier;
        const auto count = static_cast<Cell>(cells.size());
        const auto root = index[from] == no_cell ? count : index[from];
        const auto end = index[to] == no_cell ? count + 1 : index[to];
        const auto cell = [&](Cell node) { return node == count ? from : node == count + 1 ? to : cells[node]; };
        detail::Buffer<Cost, MemoryKind::workspace> cost(count + 2, infinite_cost), goal_link(count, infinite_cost);
        detail::Buffer<Cell, MemoryKind::workspace> parent(count + 2, no_cell);
        ArcList initial;
        Wave wave(*this);
        if (root == count) {
            if (wave.reach(from, to, [&](Cell visited) {
                const auto node = index[visited];
                if (node != no_cell) initial.push_back({node, grid.estimate(from, visited)});
            })) initial.push_back({end, grid.estimate(from, to)});
        }
        if (end == count + 1) wave.reach(to, no_cell, [&](Cell visited) {
            if (index[visited] != no_cell) goal_link[index[visited]] = grid.estimate(visited, to);
        });
        cost[root] = 0;
        frontier.emplace(grid.estimate(from, to), 0, root);
        if (options.on_event) options.on_event({EventType::abstract_discover, from, no_cell, 0});
        while (!frontier.empty()) {
            const auto [estimate, distance, at] = frontier.top();
            frontier.pop();
            if (distance != cost[at]) continue;
            if (options.max_expanded && result.stats.expanded >= options.max_expanded) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            ++result.stats.expanded;
            if (options.on_event) options.on_event({EventType::abstract_expand, cell(at), no_cell, distance});
            if (at == end) break;
            const auto visit = [&](Edge arc) {
                if (arc.cost >= infinite_cost - distance || distance + arc.cost >= cost[arc.cell]) return;
                cost[arc.cell] = distance + arc.cost;
                parent[arc.cell] = at;
                frontier.emplace(std::uint64_t(cost[arc.cell]) + grid.estimate(cell(arc.cell), to), cost[arc.cell], arc.cell);
                if (options.on_event) options.on_event({EventType::abstract_discover, cell(arc.cell), cell(at), cost[arc.cell]});
            };
            for (const auto arc : at == count ? initial : arcs[at]) visit(arc);
            if (end == count + 1 && at < count) visit({end, goal_link[at]});
        }
        if (cost[end] == infinite_cost) return result;
        std::vector<Cell> route;
        for (auto at = end; at != root; at = parent[at]) route.push_back(cell(at));
        result.path.push_back(start);
        auto previous = from;
        for (auto next = route.rbegin(); next != route.rend(); ++next) {
            if (!wave.reach(previous, *next, [](Cell) {})) throw std::logic_error("Invalid subgoal edge");
            wave.append(previous, *next, result.path);
            previous = *next;
        }
        result.stats.abstract_expanded = result.stats.expanded;
        result.stats.refined = result.path.size();
        result.cost = cost[end];
        result.status = SearchStatus::found;
        return result;
    }
};

SubgoalGraph::SubgoalGraph(const Grid& grid, std::uint64_t build_budget)
    : impl_(std::make_unique<Implementation>(grid, build_budget)) {}
SubgoalGraph::~SubgoalGraph() = default;
SubgoalGraph::SubgoalGraph(SubgoalGraph&&) noexcept = default;
SubgoalGraph& SubgoalGraph::operator=(SubgoalGraph&&) noexcept = default;
SearchResult SubgoalGraph::find(Point start, Point goal, const SearchOptions& options) const {
    return impl_->find(start, goal, options);
}

} // namespace pathlab
