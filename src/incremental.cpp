#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <set>
#include <stdexcept>

namespace pathlab {
namespace {

Cost add_cost(Cost a, Cost b) {
    return a >= infinite_cost - b ? infinite_cost : a + b;
}

} // namespace

struct IncrementalGridSearch::Implementation {
    using Key = std::tuple<std::uint64_t, Cost, Cell>;
    struct Record { Cost cost = infinite_cost, rhs = infinite_cost; };
    Grid grid;
    bool backward;
    Cell root, query;
    std::uint64_t shift = 0;
    detail::Buffer<Record, MemoryKind::workspace> records;
    std::set<Key> work;
    std::map<Cell, Key> scheduled;

    Implementation(const Grid& map, Point start, Point goal, Algorithm algorithm)
        : grid(map), backward(algorithm == Algorithm::dstar_lite),
          root(grid.id(backward ? goal : start)), query(grid.id(backward ? start : goal)) {
        if (grid.depth() != 1 || (algorithm != Algorithm::lpa && !backward) || root == no_cell || query == no_cell)
            throw std::invalid_argument("Incremental search needs valid 2D grid endpoints and LPA* or D* Lite");
        records.resize(grid.size());
        update(root);
    }

    Key key(Cell cell) const {
        const auto& r = records[cell];
        const auto best = std::min(r.cost, r.rhs);
        return {std::uint64_t(best) + grid.estimate(cell, query) + shift, best, cell};
    }

    void enqueue(Cell cell, Key priority) {
        work.insert(priority);
        scheduled.emplace(cell, priority);
    }

    void update(Cell cell) {
        if (const auto old = scheduled.find(cell); old != scheduled.end()) {
            work.erase(old->second);
            scheduled.erase(old);
        }
        auto& r = records[cell];
        r.rhs = infinite_cost;
        if (grid.open(cell)) {
            if (cell == root) r.rhs = 0;
            else for (const auto edge : grid.neighbors(cell)) {
                r.rhs = std::min(r.rhs, add_cost(records[edge.cell].cost, edge.cost));
            }
        }
        if (r.cost != r.rhs) enqueue(cell, key(cell));
    }

    void set_blocked(Point p, bool blocked) {
        const auto cell = grid.id(p);
        if (cell == no_cell) throw std::out_of_range("Cell outside grid");
        if (grid.open(cell) != blocked) return;
        grid.set_blocked(p, blocked);
        // Closing one cell can also invalidate diagonal edges adjacent to it.
        for (int y = p.y - 1; y <= p.y + 1; ++y) for (int x = p.x - 1; x <= p.x + 1; ++x) {
            const auto affected = grid.id({x, y});
            if (affected != no_cell) update(affected);
        }
    }

    SearchResult find(const SearchOptions& options) {
        SearchResult result;
        if (!grid.open(root) || !grid.open(query)) return result;
        while (!work.empty() && (*work.begin() < key(query) || records[query].cost != records[query].rhs)) {
            if (options.max_expanded && result.stats.expanded >= options.max_expanded) {
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            const auto priority = *work.begin();
            const auto cell = std::get<2>(priority);
            work.erase(work.begin());
            scheduled.erase(cell);
            ++result.stats.expanded;
            auto& record = records[cell];
            if (options.on_event) options.on_event({EventType::expand, cell, no_cell, record.rhs});
            const auto fresh = key(cell);
            if (priority < fresh) {
                enqueue(cell, fresh);
                continue;
            }
            if (record.cost > record.rhs) record.cost = record.rhs;
            else {
                record.cost = infinite_cost;
                update(cell);
            }
            for (const auto edge : grid.neighbors(cell)) update(edge.cell);
        }
        if (records[query].cost == infinite_cost) return result;
        for (auto cell = query;;) {
            result.path.push_back(grid.point(cell));
            if (cell == root) break;
            auto best = std::make_pair(infinite_cost, no_cell);
            for (const auto edge : grid.neighbors(cell))
                best = std::min(best, std::make_pair(add_cost(records[edge.cell].cost, edge.cost), edge.cell));
            if (best.first != records[cell].cost) throw std::logic_error("Inconsistent incremental path");
            cell = best.second;
        }
        if (!backward) std::reverse(result.path.begin(), result.path.end());
        result.cost = records[query].cost;
        result.status = SearchStatus::found;
        return result;
    }
};

IncrementalGridSearch::IncrementalGridSearch(const Grid& grid, Point start, Point goal, Algorithm algorithm)
    : impl_(std::make_unique<Implementation>(grid, start, goal, algorithm)) {}
IncrementalGridSearch::~IncrementalGridSearch() = default;
IncrementalGridSearch::IncrementalGridSearch(IncrementalGridSearch&&) noexcept = default;
IncrementalGridSearch& IncrementalGridSearch::operator=(IncrementalGridSearch&&) noexcept = default;
void IncrementalGridSearch::set_blocked(Point point, bool blocked) { impl_->set_blocked(point, blocked); }
void IncrementalGridSearch::move_start(Point point) {
    const auto cell = impl_->grid.id(point);
    if (!impl_->backward || cell == no_cell) throw std::invalid_argument("Only D* Lite can move its source");
    impl_->shift += impl_->grid.estimate(impl_->query, cell);
    impl_->query = cell;
}
SearchResult IncrementalGridSearch::find(const SearchOptions& options) { return impl_->find(options); }

} // namespace pathlab
