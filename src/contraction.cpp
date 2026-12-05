#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <queue>
#include <set>
#include <stdexcept>

namespace pathlab {
namespace {
using ArcId = std::uint32_t;
constexpr ArcId no_arc = UINT32_MAX;
using QueueEntry = std::pair<Cost, Cell>;
using Queue = std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>>;
}

struct ContractionHierarchy::Implementation {
    struct Link {
        Cell a, b;
        Cost cost;
        ArcId left = no_arc, right = no_arc;
        Cell other(Cell from) const { return from == a ? b : a; }
    };
    Grid grid;
    detail::Buffer<Link, MemoryKind::hierarchy> links;
    std::vector<detail::Buffer<ArcId, MemoryKind::hierarchy>> up;
    std::size_t shortcuts = 0;

    Implementation(const Grid& map, std::size_t limit) : grid(map) {
        if (grid.depth() != 1 || grid.size() > 262144)
            throw std::invalid_argument("CH requires a 2D grid with at most 262144 cells");
        up.resize(grid.size());
        using Adjacency = std::map<Cell, ArcId>;
        std::vector<Adjacency> active(grid.size());
        const auto add = [&](Link edge) {
            if (links.size() == no_arc) throw std::length_error("Too many CH edges");
            const auto id = static_cast<ArcId>(links.size());
            links.push_back(edge);
            active[edge.a][edge.b] = active[edge.b][edge.a] = id;
        };
        std::set<std::pair<std::size_t, Cell>> order;
        for (Cell cell = 0; cell < grid.size(); ++cell) {
            if (!grid.open(cell)) continue;
            for (const auto edge : grid.neighbors(cell)) if (cell < edge.cell) add({cell, edge.cell, edge.cost});
            order.emplace(active[cell].size(), cell);
        }
        detail::Buffer<Cost, MemoryKind::workspace> best(grid.size());
        detail::Buffer<std::uint32_t, MemoryKind::workspace> stamp(grid.size());
        std::uint32_t epoch = 0;
        while (!order.empty()) {
            const auto cell = order.begin()->second;
            order.erase(order.begin());
            const auto adjacent = std::move(active[cell]);
            for (const auto& [neighbor, id] : adjacent) {
                up[cell].push_back(id);
                order.erase({active[neighbor].size(), neighbor});
                active[neighbor].erase(cell);
            }
            std::vector<Link> pending;
            for (auto left = adjacent.begin(); left != adjacent.end(); ++left) {
                const auto [a, first] = *left;
                if (std::next(left) == adjacent.end()) break;
                Cost maximum = 0;
                for (auto right = std::next(left); right != adjacent.end(); ++right)
                    maximum = std::max(maximum, links[right->second].cost);
                maximum += links[first].cost;
                if (++epoch == 0) { std::fill(stamp.begin(), stamp.end(), 0); ++epoch; }
                Queue work;
                work.emplace(0, a);
                stamp[a] = epoch;
                best[a] = 0;
                // An unfinished witness search only adds redundant shortcuts.
                int expanded = 0;
                while (!work.empty() && expanded < 64) {
                    const auto [cost, from] = work.top();
                    work.pop();
                    if (cost != best[from]) continue;
                    ++expanded;
                    for (const auto& [to, id] : active[from]) {
                        if (links[id].cost > maximum - cost) continue;
                        const auto next = cost + links[id].cost;
                        if (stamp[to] == epoch && next >= best[to]) continue;
                        stamp[to] = epoch;
                        best[to] = next;
                        work.emplace(next, to);
                    }
                }
                for (auto right = std::next(left); right != adjacent.end(); ++right) {
                    const auto [b, second] = *right;
                    const auto cost = links[first].cost + links[second].cost;
                    if (stamp[b] != epoch || best[b] > cost) pending.push_back({a, b, cost, first, second});
                }
            }
            for (const auto shortcut : pending) {
                if (shortcuts == limit) throw std::length_error("CH shortcut budget exhausted");
                add(shortcut);
                ++shortcuts;
            }
            for (const auto& neighbor : adjacent) order.emplace(active[neighbor.first].size(), neighbor.first);
        }
    }

    SearchResult find(Point start, Point goal, const SearchOptions& options) const {
        const auto source = grid.id(start), target = grid.id(goal);
        SearchResult result;
        if (!grid.open(source) || !grid.open(target)) return result;
        struct State { Cost cost = infinite_cost; ArcId parent = no_arc; };
        using Table = detail::Buffer<State, MemoryKind::workspace>;
        std::array<Table, 2> records{Table(grid.size()), Table(grid.size())};
        std::array<Queue, 2> queues;
        queues[0].emplace(0, source);
        queues[1].emplace(0, target);
        records[0][source].cost = records[1][target].cost = 0;
        auto answer = std::make_pair(infinite_cost, no_cell);
        while (!queues[0].empty() || !queues[1].empty()) {
            const int side = queues[0].empty() || (!queues[1].empty() && queues[1].top() < queues[0].top());
            auto& queue = queues[side];
            const auto [cost, cell] = queue.top();
            queue.pop();
            if (cost != records[side][cell].cost || cost > answer.first) continue;
            if (options.max_expanded && result.stats.expanded >= options.max_expanded) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            ++result.stats.expanded;
            if (options.on_event) options.on_event({EventType::expand, cell, no_cell, cost});
            const auto other = records[1 - side][cell].cost;
            if (other < infinite_cost - cost) answer = std::min(answer, std::make_pair(cost + other, cell));
            for (const auto id : up[cell]) {
                const auto& edge = links[id];
                const auto to = edge.other(cell);
                if (edge.cost >= infinite_cost - cost || cost + edge.cost >= records[side][to].cost) continue;
                records[side][to] = {cost + edge.cost, id};
                queue.emplace(cost + edge.cost, to);
                if (options.on_event) options.on_event({EventType::discover, to, cell, cost + edge.cost});
            }
        }
        const auto [cost, meet] = answer;
        if (meet == no_cell) return result;
        std::vector<ArcId> route;
        for (auto cell = meet; cell != source;) {
            const auto id = records[0][cell].parent;
            route.push_back(id);
            cell = links[id].other(cell);
        }
        std::reverse(route.begin(), route.end());
        for (auto cell = meet; cell != target;) {
            const auto id = records[1][cell].parent;
            route.push_back(id);
            cell = links[id].other(cell);
        }
        result.path.push_back(start);
        std::vector<ArcId> pending;
        auto cell = source;
        for (const auto arc : route) {
            pending.push_back(arc);
            while (!pending.empty()) {
                const auto id = pending.back();
                pending.pop_back();
                const auto& edge = links[id];
                if (edge.left != no_arc) {
                    pending.push_back(cell == edge.a ? edge.right : edge.left);
                    pending.push_back(cell == edge.a ? edge.left : edge.right);
                } else {
                    cell = edge.other(cell);
                    result.path.push_back(grid.point(cell));
                }
            }
        }
        result.cost = cost;
        result.status = SearchStatus::found;
        return result;
    }
};

ContractionHierarchy::ContractionHierarchy(const Grid& grid, std::size_t max_shortcuts)
    : impl_(std::make_unique<Implementation>(grid, max_shortcuts)) {}
ContractionHierarchy::~ContractionHierarchy() = default;
ContractionHierarchy::ContractionHierarchy(ContractionHierarchy&&) noexcept = default;
ContractionHierarchy& ContractionHierarchy::operator=(ContractionHierarchy&&) noexcept = default;
std::size_t ContractionHierarchy::shortcut_count() const noexcept { return impl_->shortcuts; }
SearchResult ContractionHierarchy::find(Point start, Point goal, const SearchOptions& options) const {
    return impl_->find(start, goal, options);
}

} // namespace pathlab
