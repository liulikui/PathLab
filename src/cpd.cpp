#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <stdexcept>

namespace pathlab {

struct CompressedPathDatabase::Implementation {
    struct Row {
        Cell goal;
        detail::Buffer<std::uint32_t, MemoryKind::hierarchy> runs;
    };
    Grid grid;
    std::size_t capacity;
    std::vector<Row> rows;

    Implementation(const Grid& map, std::size_t limit) : grid(map), capacity(limit) {
        if (grid.depth() != 1 || !capacity) throw std::invalid_argument("CPD needs a 2D grid and at least one cached goal");
    }

    const Row& prepare(Cell goal) {
        const auto found = std::find_if(rows.begin(), rows.end(), [goal](const Row& row) { return row.goal == goal; });
        if (found != rows.end()) {
            std::rotate(found, found + 1, rows.end());
            return rows.back();
        }
        const auto reverse = search(grid, grid.point(goal), grid.point(goal), {Algorithm::flow});
        Row row{goal, {}};
        unsigned previous = 9;
        for (Cell cell = 0; cell < grid.size(); ++cell) {
            unsigned direction = 4;
            if (reverse.next[cell] != no_cell) {
                const auto a = grid.point(cell), b = grid.point(reverse.next[cell]);
                direction = (b.y - a.y + 1) * 3 + b.x - a.x + 1;
            }
            if (direction == previous) continue;
            row.runs.push_back((static_cast<std::uint32_t>(cell) << 4) | direction);
            previous = direction;
        }
        if (rows.size() == capacity) rows.erase(rows.begin());
        rows.push_back(std::move(row));
        return rows.back();
    }
};

CompressedPathDatabase::CompressedPathDatabase(const Grid& grid, std::size_t cached_goals)
    : impl_(std::make_unique<Implementation>(grid, cached_goals)) {}
CompressedPathDatabase::~CompressedPathDatabase() = default;
CompressedPathDatabase::CompressedPathDatabase(CompressedPathDatabase&&) noexcept = default;
CompressedPathDatabase& CompressedPathDatabase::operator=(CompressedPathDatabase&&) noexcept = default;
void CompressedPathDatabase::prepare(Point goal) {
    const auto cell = impl_->grid.id(goal);
    if (impl_->grid.open(cell)) impl_->prepare(cell);
}

SearchResult CompressedPathDatabase::find(Point start, Point goal, const SearchOptions& options) {
    const auto& grid = impl_->grid;
    auto cell = grid.id(start);
    const auto target = grid.id(goal);
    SearchResult result;
    if (!grid.open(cell) || !grid.open(target)) return result;
    result.path.push_back(start);
    Cost cost = 0;
    if (cell != target) {
        const auto& runs = impl_->prepare(target).runs;
        while (cell != target) {
            if (options.max_expanded && result.stats.expanded >= options.max_expanded) {
                result.path.clear();
                result.status = SearchStatus::budget_exhausted;
                return result;
            }
            const auto key = (static_cast<std::uint32_t>(cell) << 4) | 15;
            const int direction = *std::prev(std::upper_bound(runs.begin(), runs.end(), key)) & 15;
            if (direction == 4) {
                result.path.clear();
                return result;
            }
            const auto next = grid.neighbor(cell, direction % 3 - 1, direction / 3 - 1);
            cost += grid.estimate(cell, next);
            ++result.stats.expanded;
            if (options.on_event) options.on_event({EventType::refine, next, cell, cost});
            cell = next;
            result.path.push_back(grid.point(cell));
        }
    }
    result.status = SearchStatus::found;
    result.cost = cost;
    return result;
}

} // namespace pathlab
