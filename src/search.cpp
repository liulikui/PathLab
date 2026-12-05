#include "pathlab/pathlab.hpp"
#include "grid_path.hpp"

#include <algorithm>
#include <cstdlib>
#include <queue>
#include <stdexcept>
#include <tuple>

namespace pathlab {
namespace {

constexpr int page_size = 1024;
constexpr int page_side = 32;
struct Record {
    Cost cost = infinite_cost;
    Cell parent = no_cell;
};
using Page = std::array<Record, page_size>;
struct PageDeleter {
    void operator()(Page* page) const noexcept { detail::free_memory(page); }
};

class SearchState {
public:
    SearchState(const Graph& graph, const Grid* grid, bool flow, SearchResult& result)
        : width_(grid && grid->depth() == 1 ? grid->width() : 0),
          columns_((width_ + page_side - 1) / page_side),
          dense_(!flow && graph.size() <= 16384 ? graph.size() : 0),
          pages_(flow || !dense_.empty() ? 0 : width_ ? columns_ * ((grid->height() + page_side - 1) / page_side) :
                 (graph.size() + page_size - 1) / page_size), result_(result) {
        if (flow) {
            result_.distances.assign(graph.size(), infinite_cost);
            result_.next.assign(graph.size(), no_cell);
        }
    }

    Record get(Cell id) const {
        if (!dense_.empty()) return dense_[id];
        if (pages_.empty()) return {result_.distances[id], result_.next[id]};
        const auto [index, offset] = locate(id);
        const auto& page = pages_[index];
        return page ? (*page)[offset] : Record{};
    }

    void put(Cell id, Record record) {
        if (!dense_.empty()) {
            dense_[id] = record;
            return;
        }
        if (pages_.empty()) {
            result_.distances[id] = record.cost;
            result_.next[id] = record.parent;
            return;
        }
        const auto [index, offset] = locate(id);
        auto& page = pages_[index];
        if (!page) page.reset(new (detail::allocate_memory(sizeof(Page), alignof(Page), MemoryKind::workspace)) Page{});
        (*page)[offset] = record;
    }

private:
    std::pair<int, int> locate(Cell id) const {
        if (!width_) return {id / page_size, id % page_size};
        const int x = id % width_, y = id / width_;
        return {(y / page_side) * columns_ + x / page_side, (y % page_side) * page_side + x % page_side};
    }

    int width_, columns_;
    detail::Buffer<Record, MemoryKind::workspace> dense_;
    detail::Buffer<std::unique_ptr<Page, PageDeleter>, MemoryKind::workspace> pages_;
    SearchResult& result_;
};

struct Entry {
    Cell cell;
    Cost cost, heuristic;
};

struct Later {
    bool operator()(const Entry& a, const Entry& b) const {
        return std::make_tuple(std::uint64_t(a.cost) + a.heuristic, a.heuristic, a.cell) >
               std::make_tuple(std::uint64_t(b.cost) + b.heuristic, b.heuristic, b.cell);
    }
};

using Frontier = std::priority_queue<Entry, detail::Buffer<Entry, MemoryKind::workspace>, Later>;

template<class Heuristic>
void expand_neighbors(const Edges& edges, Entry at, SearchState& records, Frontier& frontier,
                      const Heuristic& heuristic, const std::function<void(const Event&)>& report) {
    for (const auto edge : edges) {
        if (edge.cost >= infinite_cost - at.cost) continue;
        const auto cost = at.cost + edge.cost;
        if (cost >= records.get(edge.cell).cost) continue;
        records.put(edge.cell, {cost, at.cell});
        frontier.push({edge.cell, cost, heuristic(edge.cell)});
        if (report) report({EventType::discover, edge.cell, at.cell, cost});
    }
}

int sign(int value) { return (value > 0) - (value < 0); }

} // namespace
namespace detail {

class JumpSearch {
public:
    JumpSearch(const Grid& grid, Cell goal, SearchStats& stats,
               const std::function<void(const Event&)>& report, bool trace_scans, const JpsPlus* index = nullptr)
        : grid_(grid), goal_(goal), stats_(stats), report_(report), trace_scans_(trace_scans), index_(index) {}

    Edges edges(Cell cell, Cell parent) const {
        Edges edges;
        const auto p = grid_.point(cell);
        auto probe = [&](int dx, int dy) {
            const auto next = jump(cell, dx, dy);
            if (next == no_cell) return;
            ++stats_.jumps;
            if (report_) report_({EventType::jump, next});
            const auto end = grid_.point(next);
            edges.add(next, static_cast<Cost>((dx && dy ? 14 : 10) *
                std::max(std::abs(end.x - p.x), std::abs(end.y - p.y))));
        };
        if (parent == no_cell) {
            for (const auto edge : grid_.neighbors(cell)) {
                const auto next = grid_.point(edge.cell);
                probe(next.x - p.x, next.y - p.y);
            }
        } else {
            const auto prev = grid_.point(parent);
            const int dx = sign(p.x - prev.x), dy = sign(p.y - prev.y);
            probe(dx, dy);
            if (dx && dy) {
                probe(dx, 0);
                probe(0, dy);
            } else {
                const auto before = grid_.id({p.x - dx, p.y - dy});
                for (const int side : {-1, 1}) {
                    const int sx = side * dy, sy = side * dx;
                    if (grid_.neighbor(cell, sx, sy) != no_cell && grid_.neighbor(before, sx, sy) == no_cell) {
                        probe(sx, sy);
                        probe(dx + sx, dy + sy);
                    }
                }
            }
        }
        return edges;
    }

private:
    Cell jump(Cell from, int dx, int dy) const {
        if (index_) {
            const auto p = grid_.point(from), goal = grid_.point(goal_);
            const int distance = index_->rays_[(dy + 1) * 3 + dx + 1][from];
            const int x = goal.x - p.x, y = goal.y - p.y;
            if (dx && dy && sign(x) == dx && sign(y) == dy) {
                const int steps = std::min(std::abs(x), std::abs(y));
                if (steps <= std::abs(distance)) {
                    const auto turn = grid_.id({p.x + dx * steps, p.y + dy * steps});
                    if (turn == goal_ || jump(turn, std::abs(x) > steps ? dx : 0,
                                             std::abs(y) > steps ? dy : 0) == goal_) return turn;
                }
            } else if ((!dx || !dy) && (!dx ? x == 0 && sign(y) == dy : y == 0 && sign(x) == dx) &&
                       std::max(std::abs(x), std::abs(y)) <= std::abs(distance)) {
                return goal_;
            }
            return distance > 0 ? grid_.id({p.x + dx * distance, p.y + dy * distance}) : no_cell;
        }
        if ((!dx || !dy) && (!report_ || !trace_scans_) && !grid_.rows_.empty()) {
            const auto [cell, scanned] = grid_.jump_ray(from, dx, dy, goal_);
            stats_.scanned += scanned;
            return cell;
        }
        for (auto current = from;;) {
            const auto next = grid_.neighbor(current, dx, dy);
            if (next == no_cell) return no_cell;
            ++stats_.scanned;
            if (report_ && trace_scans_) report_({EventType::scan, next});
            if (next == goal_) return next;
            if (dx && dy) {
                if (jump(next, dx, 0) != no_cell || jump(next, 0, dy) != no_cell) return next;
            } else {
                for (const int side : {-1, 1}) {
                    const int sx = side * dy, sy = side * dx;
                    if (grid_.neighbor(next, sx, sy) != no_cell && grid_.neighbor(current, sx, sy) == no_cell) return next;
                }
            }
            current = next;
        }
    }

    const Grid& grid_;
    Cell goal_;
    SearchStats& stats_;
    const std::function<void(const Event&)>& report_;
    bool trace_scans_;
    const JpsPlus* index_;
};

} // namespace detail
namespace {

void build_path(const Graph& graph, const SearchState& state, Cell root, Cell end, bool flow, bool jump,
                std::vector<Point>& path) {
    while (end != root) {
        auto p = graph.point(end);
        const auto parent = state.get(end).parent;
        if (!jump) {
            path.push_back(p);
            end = parent;
            continue;
        }
        const auto a = graph.point(parent);
        const int dx = sign(a.x - p.x), dy = sign(a.y - p.y), dz = sign(a.z - p.z);
        const auto length = std::max({std::abs(a.x - p.x), std::abs(a.y - p.y), std::abs(a.z - p.z)});
        for (int i = 0; i < length; ++i) {
            path.push_back(p);
            p = {p.x + dx, p.y + dy, p.z + dz};
        }
        end = parent;
    }
    path.push_back(graph.point(root));
    if (!flow) std::reverse(path.begin(), path.end());
}

} // namespace

static Cost euclidean(Point a, Point b, bool round_up) {
    const std::int64_t dx = a.x - b.x, dy = a.y - b.y;
    const auto squared = static_cast<std::uint64_t>(100 * (dx * dx + dy * dy));
    std::uint64_t rest = squared, root = 0, bit = std::uint64_t{1} << 62;
    while (bit > rest) bit >>= 2;
    while (bit) {
        if (rest >= root + bit) { rest -= root + bit; root = (root >> 1) + bit; }
        else root >>= 1;
        bit >>= 2;
    }
    return static_cast<Cost>(root + (round_up && rest != 0));
}

static SearchResult run_search(const Graph& graph, Point start, Point goal, const SearchOptions& options,
                               const JpsPlus* index = nullptr) {
    const auto algorithm = options.algorithm;
    if (algorithm != Algorithm::astar && algorithm != Algorithm::dijkstra &&
        algorithm != Algorithm::jps && algorithm != Algorithm::flow && algorithm != Algorithm::theta)
        throw std::invalid_argument("Unknown algorithm");
    const auto* grid = dynamic_cast<const Grid*>(&graph);
    const bool theta = algorithm == Algorithm::theta;
    if ((theta || algorithm == Algorithm::jps) && (!grid || grid->depth() != 1)) {
        throw std::invalid_argument("This algorithm requires a uniform 2D grid");
    }
    const bool flow = algorithm == Algorithm::flow;
    const auto from = graph.id(start), to = graph.id(goal);
    const auto root = flow ? to : from, end = flow ? from : to;
    SearchResult result;
    if (!graph.open(root) || (!flow && !graph.open(end))) return result;
    SearchState state(graph, grid, flow, result);
    const auto& report = options.on_event;
    std::optional<detail::JumpSearch> jump;
    if (algorithm == Algorithm::jps) jump.emplace(*grid, end, result.stats, report, options.trace_scans, index);
    const bool informed = algorithm == Algorithm::astar || algorithm == Algorithm::jps;
    const auto heuristic = [&](Cell cell) {
        return theta ? euclidean(graph.point(cell), goal, false) : informed ? graph.estimate(cell, end) : 0;
    };
    Frontier frontier;
    frontier.push({root, 0, heuristic(root)});
    std::vector<Point> line;
    state.put(root, {0, no_cell});
    if (report) report({EventType::discover, root, no_cell, 0});
    while (!frontier.empty()) {
        const auto entry = frontier.top();
        frontier.pop();
        const auto record = state.get(entry.cell);
        if (entry.cost != record.cost) continue;
        if (options.max_expanded && result.stats.expanded >= options.max_expanded) {
            result.status = SearchStatus::budget_exhausted;
            result.distances = {};
            result.next = {};
            return result;
        }
        ++result.stats.expanded;
        if (report) report({EventType::expand, entry.cell, no_cell, entry.cost});
        if (!flow && entry.cell == end) break;
        const auto edges = jump ? jump->edges(entry.cell, record.parent) : graph.neighbors(entry.cell);
        if (!theta) {
            expand_neighbors(edges, entry, state, frontier, heuristic, report);
            continue;
        }
        for (const auto edge : edges) {
            const auto point = grid->point(edge.cell);
            auto parent = entry.cell;
            auto cost = std::uint64_t(entry.cost) + euclidean(grid->point(parent), point, true);
            if (record.parent != no_cell) {
                const auto anchor = grid->point(record.parent);
                const auto direct = std::uint64_t(state.get(record.parent).cost) + euclidean(anchor, point, true);
                if (direct <= cost && detail::straight_grid_path(anchor, point, [&](Point a, Point b) {
                    return grid->neighbor(grid->id(a), b.x - a.x, b.y - a.y) != no_cell;
                }, line)) {
                    cost = direct;
                    parent = record.parent;
                }
            }
            if (cost >= state.get(edge.cell).cost) continue;
            state.put(edge.cell, {static_cast<Cost>(cost), parent});
            frontier.push({edge.cell, static_cast<Cost>(cost), heuristic(edge.cell)});
            if (report) report({EventType::discover, edge.cell, parent, static_cast<Cost>(cost)});
        }
    }
    if (graph.open(end) && state.get(end).cost != infinite_cost) {
        result.status = SearchStatus::found;
        result.cost = state.get(end).cost;
        build_path(graph, state, root, end, flow, jump.has_value(), result.path);
    }
    return result;
}

JpsPlus::JpsPlus(const Grid& grid) : grid_(grid) {
    if (grid.depth() != 1 || std::max(grid.width(), grid.height()) > INT16_MAX)
        throw std::invalid_argument("JPS+ needs a 2D grid with sides at most 32767");
    const auto ray = [this](int dx, int dy) -> auto& { return rays_[(dy + 1) * 3 + dx + 1]; };
    const auto build = [&](int dx, int dy) {
        auto& distances = ray(dx, dy);
        distances.resize(grid.size());
        for (int y = dy > 0 ? grid.height() - 1 : 0; y >= 0 && y < grid.height(); y += dy > 0 ? -1 : 1) {
            for (int x = dx > 0 ? grid.width() - 1 : 0; x >= 0 && x < grid.width(); x += dx > 0 ? -1 : 1) {
                const auto cell = grid.id({x, y});
                const auto next = grid.neighbor(cell, dx, dy);
                if (next == no_cell) continue;
                bool stop = false;
                if (dx && dy) stop = ray(dx, 0)[next] > 0 || ray(0, dy)[next] > 0;
                else for (const auto side : {-1, 1}) {
                    if (grid.neighbor(next, side * dy, side * dx) != no_cell &&
                        grid.neighbor(cell, side * dy, side * dx) == no_cell) stop = true;
                }
                const int after = distances[next];
                distances[cell] = static_cast<std::int16_t>(stop ? 1 : after > 0 ? after + 1 : after - 1);
            }
        }
    };
    for (const auto sign : {-1, 1}) { build(sign, 0); build(0, sign); }
    for (const auto dy : {-1, 1}) for (const auto dx : {-1, 1}) build(dx, dy);
}

SearchResult JpsPlus::find(Point start, Point goal, const SearchOptions& options) const {
    auto query = options;
    query.algorithm = Algorithm::jps;
    return run_search(grid_, start, goal, query, this);
}

SearchResult search(const Graph& graph, Point start, Point goal, const SearchOptions& options) {
    const auto algorithm = options.algorithm;
    if (algorithm == Algorithm::lpa || algorithm == Algorithm::dstar_lite ||
        algorithm == Algorithm::jps_plus || algorithm == Algorithm::cpd || algorithm == Algorithm::contraction ||
        algorithm == Algorithm::subgoal) {
        const auto* grid = dynamic_cast<const Grid*>(&graph);
        if (!grid) throw std::invalid_argument("This algorithm requires a 2D grid");
        if (algorithm == Algorithm::jps_plus) return JpsPlus(*grid).find(start, goal, options);
        if (algorithm == Algorithm::cpd) return CompressedPathDatabase(*grid).find(start, goal, options);
        if (algorithm == Algorithm::contraction) return ContractionHierarchy(*grid).find(start, goal, options);
        if (algorithm == Algorithm::subgoal) return SubgoalGraph(*grid).find(start, goal, options);
        return IncrementalGridSearch(*grid, start, goal, algorithm).find(options);
    }
    return run_search(graph, start, goal, options);
}

} // namespace pathlab
