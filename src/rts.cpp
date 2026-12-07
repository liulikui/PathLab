#include "pathlab/pathlab.hpp"
#include "hierarchy_path.hpp"
#include "coordination.hpp"
#include "navigation_query.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <set>
#include <stdexcept>
#include <tuple>
#include <unordered_set>

namespace pathlab {
namespace {

std::uint64_t mix(std::uint64_t n) noexcept {
    n = (n ^ (n >> 30)) * 0xbf58476d1ce4e5b9ULL;
    n = (n ^ (n >> 27)) * 0x94d049bb133111ebULL;
    return n ^ (n >> 31);
}

std::uint64_t tile_hash(Cell id, Tile tile) noexcept {
    const auto bits = static_cast<unsigned>(tile.height) | (unsigned(tile.ramp) << 8) |
        (unsigned(tile.ground) << 9) | (unsigned(tile.air) << 10);
    return bits ? mix((std::uint64_t(id) << 11) | bits) : 0;
}

struct StateHash {
    std::uint64_t value = 0xcbf29ce484222325ULL;
    void add(std::uint64_t n) noexcept { value = (value ^ mix(n)) * 0x100000001b3ULL; }
};

constexpr Cell large_repair_map = 512 * 512;
constexpr std::uint64_t repair_work_per_tick = 512;
// Twelve is divisible by all four speeds, so matching movement phases share a collision pass.
constexpr unsigned movement_phases[] = {0, 1, 1 | 1 << 6, 1 | 1 << 4 | 1 << 8, 1 | 1 << 3 | 1 << 6 | 1 << 9};

bool movement_due(const UnitState& state, std::uint64_t tick, unsigned phase) {
    return (movement_phases[state.unit.move_speed] & (1u << phase)) &&
        (tick >= state.next_move_tick || state.next_move_tick - tick == unsigned(state.unit.move_interval));
}

void check_profile(Layer layer, int radius) {
    if ((layer != Layer::ground && layer != Layer::air) || radius < 0 || radius > 8) {
        throw std::invalid_argument("Invalid movement layer or radius (0-8)");
    }
}

} // namespace
namespace detail {

class TerrainGraph final : public Graph {
public:
    TerrainGraph(int width, int height, std::shared_ptr<const detail::Buffer<Tile, MemoryKind::terrain>> tiles,
                 std::vector<Cell> blocked, Layer layer, int side, bool flat)
        : width_(width), height_(height), tiles_(std::move(tiles)), blocked_(std::move(blocked)),
          layer_(layer), low_((side - 1) / 2), high_(side / 2), flat_(flat || layer == Layer::air) {
        std::sort(blocked_.begin(), blocked_.end());
    }

    Cell size() const noexcept override { return width_ * height_; }
    bool flat() const noexcept { return flat_; }
    Cell id(Point p) const noexcept override {
        return p.x >= 0 && p.x < width_ && p.y >= 0 && p.y < height_ && p.z == 0 ?
            p.x + p.y * width_ : no_cell;
    }
    Point point(Cell id) const noexcept override {
        return id < 0 || id >= size() ? Point{-1, -1, -1} : Point{id % width_, id / width_, 0};
    }
    bool open(Cell id) const noexcept override {
        if (static_centers_) {
            if (!static_centers_->open(id)) return false;
            if (!occupancy_) return true;
            const int side = low_ + high_ + 1;
            for (int dy = -low_; dy <= high_; ++dy) {
                const Cell row = id + dy * width_ - low_;
                const int offset = row & 63;
                auto bits = (*occupancy_)[row >> 6] >> offset;
                if (offset + side > 64) bits |= (*occupancy_)[(row >> 6) + 1] << (64 - offset);
                bits &= (std::uint64_t{1} << side) - 1;
                if (!bits) continue;
                const auto p = point(id);
                for (int dx = 0; dx < side; ++dx) {
                    if ((bits & (std::uint64_t{1} << dx)) && !excluded({p.x - low_ + dx, p.y + dy})) return false;
                }
            }
            return true;
        }
        const auto p = point(id);
        if (p.x < low_ || p.y < low_ || p.x + high_ >= width_ || p.y + high_ >= height_) return false;
        for (int y = -low_; y <= high_; ++y) {
            for (int x = -low_; x <= high_; ++x) if (blocked(id + x + y * width_)) return false;
        }
        return true;
    }

    Grid centers() const {
        if (static_centers_) {
            auto result = *static_centers_;
            if (occupancy_) {
                for (std::size_t word = 0; word < occupancy_->size(); ++word) {
                    const auto bits = (*occupancy_)[word];
                    if (!bits) continue;
                    for (int bit = 0; bit < 64; ++bit) {
                        if (!(bits & (std::uint64_t{1} << bit))) continue;
                        const auto p = point(static_cast<Cell>(word * 64 + bit));
                        if (excluded(p)) continue;
                        for (int y = -high_; y <= low_; ++y) for (int x = -high_; x <= low_; ++x) {
                            const Point center{p.x + x, p.y + y};
                            if (id(center) != no_cell) result.set_blocked(center);
                        }
                    }
                }
            }
            return result;
        }
        Grid raw(width_, height_);
        for (Cell cell = 0; cell < size(); ++cell) {
            const auto& tile = (*tiles_)[cell];
            if (layer_ == Layer::ground ? tile.ground : tile.air) raw.set_blocked(raw.point(cell));
        }
        for (const auto cell : blocked_) raw.set_blocked(raw.point(cell));
        return high_ ? raw.with_footprint(low_ + high_ + 1) : std::move(raw);
    }

    void prepare_static_collision() {
        static_centers_ = std::make_shared<Grid>(centers());
        blocked_.clear();
        if (flat_) return;
        auto steps = std::make_shared<detail::Buffer<std::uint8_t, MemoryKind::terrain>>(size());
        for (Cell cell = 0; cell < size(); ++cell) {
            if (!static_centers_->open(cell)) continue;
            const auto start = point(cell);
            for (int dy = -1; dy <= 1; ++dy) for (int dx = -1; dx <= 1; ++dx) {
                if ((dx || dy) && permits_step(cell, start, dx, dy)) (*steps)[cell] |= step_bit(dx, dy);
            }
        }
        static_steps_ = std::move(steps);
    }

    TerrainGraph with_occupancy(const detail::Buffer<std::uint64_t, MemoryKind::occupancy>& occupancy, const Unit& own) const {
        auto view = *this;
        view.occupancy_ = &occupancy;
        view.own_ = footprint(own);
        return view;
    }
    bool permits_step(Cell from, Point p, int dx, int dy) const noexcept {
        return permits_step(from, dx, dy, [&](int ox, int oy) { return open(id({p.x + ox, p.y + oy})); });
    }
    template<class IsOpen>
    bool permits_step(Cell from, int dx, int dy, const IsOpen& is_open) const noexcept {
        if (static_steps_ && !((*static_steps_)[from] & step_bit(dx, dy))) return false;
        if (!is_open(dx, dy)) return false;
        const auto next = from + dx + dy * width_;
        if (!dx || !dy) return cardinal(from, next);
        const auto side_x = from + dx;
        const auto side_y = from + dy * width_;
        return is_open(dx, 0) && is_open(0, dy) && cardinal(from, side_x) && cardinal(from, side_y) &&
               cardinal(side_x, next) && cardinal(side_y, next);
    }
    Edges neighbors(Cell cell) const noexcept override {
        Edges edges;
        if (!open(cell)) return edges;
        const auto p = point(cell);
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if ((dx || dy) && permits_step(cell, p, dx, dy)) {
                    edges.add(id({p.x + dx, p.y + dy}), dx && dy ? 14 : 10);
                }
            }
        }
        return edges;
    }

private:
    struct Footprint {
        int left = 0, top = 0, right = 0, bottom = 0;
        bool contains(Point p) const { return p.x >= left && p.x < right && p.y >= top && p.y < bottom; }
    };
    static Footprint footprint(const Unit& unit) {
        const int side = unit.footprint_side ? unit.footprint_side : 2 * unit.radius + 1;
        const int x = unit.position.x - (side - 1) / 2, y = unit.position.y - (side - 1) / 2;
        return {x, y, x + side, y + side};
    }
    static std::uint8_t step_bit(int dx, int dy) {
        const int i = (dy + 1) * 3 + dx + 1;
        return static_cast<std::uint8_t>(1u << (i > 4 ? i - 1 : i));
    }
    bool excluded(Point p) const { return own_.contains(p); }
    bool blocked(Cell cell) const noexcept {
        const auto& tile = (*tiles_)[cell];
        return (layer_ == Layer::ground ? tile.ground : tile.air) ||
               std::binary_search(blocked_.begin(), blocked_.end(), cell);
    }
    bool cardinal(Cell from, Cell to) const noexcept {
        if (flat_ || static_steps_) return true;
        for (int dy = -low_; dy <= high_; ++dy) {
            for (int dx = -low_; dx <= high_; ++dx) {
                const auto offset = dx + dy * width_;
                const auto& a = (*tiles_)[from + offset];
                const auto& b = (*tiles_)[to + offset];
                if (a.height != b.height &&
                    (std::abs(int(a.height) - int(b.height)) != 1 || (!a.ramp && !b.ramp))) return false;
            }
        }
        return true;
    }

    int width_, height_;
    std::shared_ptr<const detail::Buffer<Tile, MemoryKind::terrain>> tiles_;
    std::vector<Cell> blocked_;
    std::shared_ptr<const Grid> static_centers_;
    std::shared_ptr<const detail::Buffer<std::uint8_t, MemoryKind::terrain>> static_steps_;
    const detail::Buffer<std::uint64_t, MemoryKind::occupancy>* occupancy_ = nullptr;
    Footprint own_;
    Layer layer_;
    int low_, high_;
    bool flat_;
};

} // namespace detail
namespace {
using detail::TerrainGraph;

int unit_side(const Unit& unit) { return unit.footprint_side ? unit.footprint_side : 2 * unit.radius + 1; }

int direction(int value) noexcept { return (value > 0) - (value < 0); }

bool permits(const Graph& graph, Point from, Point to) {
    const int dx = to.x - from.x, dy = to.y - from.y;
    if (std::abs(dx) > 1 || std::abs(dy) > 1 || (!dx && !dy) || !graph.open(graph.id(from))) return false;
    return static_cast<const TerrainGraph&>(graph).permits_step(graph.id(from), from, dx, dy);
}

SearchResult straight_stage(const Graph& graph, Point from, Point goal) {
    SearchResult result;
    if (detail::straight_grid_path(from, goal, [&](Point a, Point b) { return permits(graph, a, b); }, result.path)) {
        result.status = SearchStatus::found;
        result.cost = graph.estimate(graph.id(from), graph.id(goal));
    }
    return result;
}

class RepairWindow final : public Graph {
public:
    RepairWindow(const Graph& graph, const Grid& grid, Point start, int span,
                 std::uint32_t* cache = nullptr, std::uint32_t stamp = 0)
        : graph_(static_cast<const TerrainGraph&>(graph)),
          x_(std::max(0, (start.x / span - 1) * span)), y_(std::max(0, (start.y / span - 1) * span)),
          width_(std::min(grid.width(), (start.x / span + 2) * span) - x_),
          height_(std::min(grid.height(), (start.y / span + 2) * span) - y_), stride_(grid.width()),
          origin_(x_ + y_ * stride_), cache_(cache), tag_(stamp << 2) {}

    Cell size() const noexcept override { return width_ * height_; }
    Cell id(Point p) const noexcept override {
        p.x -= x_; p.y -= y_;
        return p.z == 0 && p.x >= 0 && p.y >= 0 && p.x < width_ && p.y < height_ ? p.x + p.y * width_ : no_cell;
    }
    Point point(Cell cell) const noexcept override { return {x_ + cell % width_, y_ + cell / width_}; }
    bool overlaps(Point p, int side) const noexcept {
        const int low = (side - 1) / 2, high = side / 2;
        return p.x + high >= x_ && p.x - low < x_ + width_ &&
               p.y + high >= y_ && p.y - low < y_ + height_;
    }
    bool open(Cell cell) const noexcept override {
        if (cell < 0 || cell >= size()) return false;
        const auto row = cell / width_;
        return open_at(cell, origin_ + row * stride_ + cell - row * width_);
    }
    Edges neighbors(Cell cell) const noexcept override {
        Edges result;
        if (cell < 0 || cell >= size()) return result;
        const auto row = cell / width_;
        const auto column = cell - row * width_;
        const auto global = origin_ + row * stride_ + column;
        if (!open_at(cell, global)) return result;
        for (int dy = row > 0 ? -1 : 0; dy <= (row + 1 < height_ ? 1 : 0); ++dy) {
            for (int dx = column > 0 ? -1 : 0; dx <= (column + 1 < width_ ? 1 : 0); ++dx) {
                if (!dx && !dy) continue;
                if (graph_.permits_step(global, dx, dy, [&](int ox, int oy) {
                    return open_at(cell + ox + oy * width_, global + ox + oy * stride_);
                })) result.add(cell + dx + dy * width_, dx && dy ? 14 : 10);
            }
        }
        return result;
    }

private:
    bool open_at(Cell cell, Cell global) const noexcept {
        if (!cache_) return graph_.open(global);
        auto& entry = cache_[cell];
        if ((entry & ~std::uint32_t{3}) != tag_) {
            entry = tag_ | (graph_.open(global) ? 2u : 1u);
        }
        return (entry & 2u) != 0;
    }

    const TerrainGraph& graph_;
    int x_, y_, width_, height_, stride_;
    Cell origin_;
    std::uint32_t* cache_;
    std::uint32_t tag_;
};

bool swept_overlap(const Unit& a, Point a_next, const Unit& b, Point b_start) {
    return detail::swept_grid_overlap(a.position, a_next, unit_side(a), b_start, b.position, unit_side(b));
}

template<class Operation>
auto measured(UnitState& state, std::uint64_t tick, bool timeline, const char* name, Operation operation) {
    const auto begin = std::chrono::steady_clock::now();
    auto result = operation();
    const auto elapsed = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - begin).count();
    auto& record = state.performance[name];
    ++record.calls;
    record.elapsed_ns += elapsed;
    if (timeline) {
        auto& apis = state.profile_apis;
        const auto found = std::find(apis.begin(), apis.end(), name);
        const auto api = static_cast<std::size_t>(found - apis.begin());
        if (found == apis.end()) apis.emplace_back(name);
        auto& samples = state.profile_timeline;
        if (samples.empty() || samples.back().tick != tick) samples.push_back({tick, {}, {}});
        auto& sample = samples.back();
        auto call = std::find_if(sample.calls.begin(), sample.calls.end(), [api](const auto& item) { return item.api == api; });
        if (call == sample.calls.end()) {
            sample.calls.push_back({api, {}});
            call = std::prev(sample.calls.end());
        }
        ++sample.total.calls;
        sample.total.elapsed_ns += elapsed;
        ++call->total.calls;
        call->total.elapsed_ns += elapsed;
    }
    return result;
}

const char* algorithm_name(RtsAlgorithm algorithm) {
    switch (algorithm) {
        case RtsAlgorithm::astar: return "search / A*";
        case RtsAlgorithm::dijkstra: return "search / Dijkstra";
        case RtsAlgorithm::jps: return "route / JPS";
        case RtsAlgorithm::flow: return "search / Flow";
        case RtsAlgorithm::hpa: return "route / HPA*";
        case RtsAlgorithm::mma: return "route / MMA";
        case RtsAlgorithm::sc2: return "search / A*";
        case RtsAlgorithm::theta: return "segment / Theta*";
        case RtsAlgorithm::jps_plus: return "segment / JPS+";
        case RtsAlgorithm::lpa: return "segment / LPA*";
        case RtsAlgorithm::dstar_lite: return "segment / D* Lite";
        case RtsAlgorithm::cpd: return "segment / CPD";
        case RtsAlgorithm::contraction: return "segment / CH";
        case RtsAlgorithm::subgoal: return "segment / Subgoal Graph";
        case RtsAlgorithm::haa: return "Hierarchy::annotated plan";
        case RtsAlgorithm::anya: return "segment / horizontal intervals";
        case RtsAlgorithm::polyanya: return "segment / mesh intervals";
    }
    return "route";
}

bool extended_route(RtsAlgorithm algorithm) {
    return algorithm >= RtsAlgorithm::theta && algorithm <= RtsAlgorithm::polyanya;
}

Algorithm grid_algorithm(RtsAlgorithm algorithm) {
    switch (algorithm) {
        case RtsAlgorithm::dijkstra: return Algorithm::dijkstra;
        case RtsAlgorithm::jps: return Algorithm::jps;
        case RtsAlgorithm::flow: return Algorithm::flow;
        case RtsAlgorithm::theta: return Algorithm::theta;
        case RtsAlgorithm::jps_plus: return Algorithm::jps_plus;
        case RtsAlgorithm::lpa: return Algorithm::lpa;
        case RtsAlgorithm::dstar_lite: return Algorithm::dstar_lite;
        case RtsAlgorithm::cpd: return Algorithm::cpd;
        case RtsAlgorithm::contraction: return Algorithm::contraction;
        case RtsAlgorithm::subgoal: return Algorithm::subgoal;
        default: return Algorithm::astar;
    }
}

bool interval_route(RtsAlgorithm algorithm) {
    return algorithm == RtsAlgorithm::anya || algorithm == RtsAlgorithm::polyanya;
}

RtsSpace route_space(const RtsOptions& options) {
    if (options.space != RtsSpace::automatic) return options.space;
    if (options.algorithm == RtsAlgorithm::mma) return RtsSpace::mma;
    if (options.algorithm == RtsAlgorithm::haa) return RtsSpace::haa;
    if (options.algorithm == RtsAlgorithm::hpa || extended_route(options.algorithm)) return RtsSpace::hpa;
    return RtsSpace::automatic;
}

Grid sector_clearance(const TerrainGraph& terrain, const Grid& world, Point origin, int span) {
    Grid crop(std::min(span, world.width() - origin.x), std::min(span, world.height() - origin.y));
    for (int y = 0; y < crop.height(); ++y) for (int x = 0; x < crop.width(); ++x) {
        if (!terrain.open(world.id({x + origin.x, y + origin.y}))) crop.set_blocked({x, y});
    }
    return crop;
}

SearchResult discrete_segments(const Grid& grid, const std::vector<Point>& anchors, const SearchResult& original) {
    if (anchors.empty()) return {};
    SearchResult result;
    result.status = SearchStatus::found;
    result.stats = original.stats;
    result.path.push_back(anchors.front());
    std::vector<Point> segment;
    for (std::size_t i = 1; i < anchors.size(); ++i) {
        if (!detail::straight_grid_path(anchors[i - 1], anchors[i], [&](Point a, Point b) {
            return grid.neighbor(grid.id(a), b.x - a.x, b.y - a.y) != no_cell;
        }, segment)) return {};
        result.path.insert(result.path.end(), segment.begin() + 1, segment.end());
    }
    result.cost = detail::grid_path_cost(grid, result.path);
    return result;
}

SearchResult mesh_segment(const NavigationMesh& mesh, const Grid& crop, Point start, Point goal, std::uint64_t budget) {
    const auto route = mesh.find({start.x + .5, start.y + .5}, {goal.x + .5, goal.y + .5}, budget);
    if (route.status != SearchStatus::found) return {};
    std::vector<Point> anchors{start};
    for (std::size_t i = 1; i + 1 < route.path.size(); ++i) {
        const auto p = route.path[i];
        // A geometric corner can touch several centers. Pick a legal center
        // in a fixed order, then validate every resulting one-cell move.
        const auto x = static_cast<int>(p.x), y = static_cast<int>(p.y);
        const auto nearest = [&](Point a) {
            return crop.estimate(crop.id(anchors.back()), crop.id(a)) + crop.estimate(crop.id(a), crop.id(goal));
        };
        auto best = std::make_pair(infinite_cost, no_cell);
        for (const auto candidate : {Point{x - 1, y - 1}, Point{x, y - 1}, Point{x - 1, y}, Point{x, y}}) {
            const auto cell = crop.id(candidate);
            if (!crop.open(cell)) continue;
            std::vector<Point> segment;
            if (!detail::straight_grid_path(anchors.back(), candidate, [&](Point a, Point b) {
                return crop.neighbor(crop.id(a), b.x - a.x, b.y - a.y) != no_cell;
            }, segment)) continue;
            best = std::min(best, std::make_pair(nearest(candidate), cell));
        }
        if (best.second == no_cell) return {};
        anchors.push_back(crop.point(best.second));
    }
    anchors.push_back(goal);
    SearchResult search_result;
    search_result.stats.expanded = route.expanded;
    return discrete_segments(crop, anchors, search_result);
}

SearchResult translate_and_validate(SearchResult result, const Graph& terrain, Point origin) {
    if (result.status != SearchStatus::found) return result;
    for (auto& point : result.path) { point.x += origin.x; point.y += origin.y; }
    if (std::adjacent_find(result.path.begin(), result.path.end(), [&](Point a, Point b) {
        return !permits(terrain, a, b);
    }) != result.path.end()) return {};
    return result;
}

SearchResult rts_route(const Graph& graph, Point start, Point goal,
                       const RtsOptions& options) {
    if (options.algorithm < RtsAlgorithm::astar || options.algorithm > RtsAlgorithm::polyanya) {
        throw std::invalid_argument("Unknown RTS algorithm");
    }
    if (options.algorithm == RtsAlgorithm::sc2) {
        return search(graph, start, goal, {Algorithm::astar, options.max_expanded});
    }
    const auto space = route_space(options);
    if (space == RtsSpace::automatic && (options.algorithm == RtsAlgorithm::astar ||
        options.algorithm == RtsAlgorithm::dijkstra || options.algorithm == RtsAlgorithm::flow)) {
        const SearchOptions search_options{static_cast<Algorithm>(options.algorithm), options.max_expanded};
        const auto& terrain = static_cast<const TerrainGraph&>(graph);
        if (terrain.flat() && graph.size() >= 262144 &&
            (options.algorithm == RtsAlgorithm::flow ||
             (options.algorithm == RtsAlgorithm::dijkstra && graph.open(graph.id(start)) && graph.open(graph.id(goal)) &&
              graph.estimate(graph.id(start), graph.id(goal)) > 2560))) {
            return search(terrain.centers(), start, goal, search_options);
        }
        return search(graph, start, goal, search_options);
    }
    const auto& terrain = static_cast<const TerrainGraph&>(graph);
    const auto centers = terrain.centers();
    if (space != RtsSpace::automatic && (extended_route(options.algorithm) || options.space != RtsSpace::automatic)) {
        const auto fallback = Hierarchy(centers, space == RtsSpace::mma ? Abstraction::mma : Abstraction::hpa, options.hierarchy,
            terrain.flat() ? nullptr : std::make_shared<TerrainGraph>(terrain));
        if (space != RtsSpace::haa && options.algorithm == RtsAlgorithm::astar)
            return fallback.find(start, goal, options.max_expanded);
        const auto plan = space == RtsSpace::haa && terrain.flat()
            ? AnnotatedHierarchy(centers, {1}, options.hierarchy).plan(start, goal, 1, options.max_expanded)
            : fallback.plan(start, goal, options.max_expanded);
        if (plan.status != SearchStatus::found) { SearchResult result; result.status = plan.status; return result; }
        SearchResult result;
        result.path.push_back(start);
        result.cost = 0;
        auto current = start;
        const auto span = options.hierarchy.sector_size;
        for (std::size_t stage = 0; stage < plan.waypoints.size();) {
            SearchResult part;
            if (space != RtsSpace::haa && stage + 1 < plan.waypoints.size()) {
                const RepairWindow window(terrain, centers, current, span);
                if (detail::append_portal_shortcut(window, plan.waypoints, stage, options.max_expanded, result,
                    [&](Point a, Point b) { return permits(terrain, a, b); })) {
                    current = result.path.back();
                    continue;
                }
            }
            const auto next = plan.waypoints[stage++];
            if (current.x / span == next.x / span && current.y / span == next.y / span) {
                const Point origin{current.x / span * span, current.y / span * span};
                const auto crop = sector_clearance(terrain, centers, origin, span);
                const Point a{current.x - origin.x, current.y - origin.y}, b{next.x - origin.x, next.y - origin.y};
                try {
                    part = detail::refine_sector(crop, a, b, options.algorithm, {Algorithm::astar, options.max_expanded});
                    part = translate_and_validate(std::move(part), terrain, origin);
                } catch (const std::length_error&) {
                    // Use the existing bounded refinement when a local index is too dense.
                }
            }
            if (part.status != SearchStatus::found) part = fallback.refine(current, next);
            if (part.status != SearchStatus::found) return {};
            result.path.insert(result.path.end(), part.path.begin() + 1, part.path.end());
            result.cost += part.cost;
            result.stats.expanded += part.stats.expanded;
            current = next;
        }
        result.status = SearchStatus::found;
        result.stats.refined = result.path.size();
        return result;
    }
    if (options.algorithm != RtsAlgorithm::jps) {
        return Hierarchy(centers, options.algorithm == RtsAlgorithm::hpa ? Abstraction::hpa : Abstraction::mma,
                         options.hierarchy, terrain.flat() ? nullptr : std::make_shared<TerrainGraph>(terrain))
            .find(start, goal, options.max_expanded);
    }
    auto proposed = search(centers, start, goal, {Algorithm::jps, options.max_expanded});
    if (proposed.status == SearchStatus::budget_exhausted) return proposed;
    if (proposed.status == SearchStatus::found) {
        bool valid = true;
        for (std::size_t i = 1; valid && i < proposed.path.size(); ++i) {
            const auto edges = graph.neighbors(graph.id(proposed.path[i - 1]));
            const auto next = graph.id(proposed.path[i]);
            valid = std::any_of(edges.begin(), edges.end(), [next](const auto& edge) { return edge.cell == next; });
        }
        if (valid) return proposed;
    }
    // Cliffs impose edge restrictions that a bitmap alone cannot represent.
    return search(graph, start, goal, {Algorithm::astar, options.max_expanded});
}

} // namespace

SearchResult detail::refine_sector(const Grid& grid, Point from, Point goal, RtsAlgorithm algorithm,
                                   SearchOptions options) {
    if (interval_route(algorithm)) {
        return mesh_segment(NavigationMesh::from_grid(grid, algorithm == RtsAlgorithm::polyanya),
                            grid, from, goal, options.max_expanded ? options.max_expanded : 4096);
    }
    options.algorithm = grid_algorithm(algorithm);
    if (algorithm == RtsAlgorithm::astar) {
        SearchResult direct;
        if (detail::straight_grid_path(from, goal, [&](Point a, Point b) {
            return grid.neighbor(grid.id(a), b.x - a.x, b.y - a.y) != no_cell;
        }, direct.path)) {
            direct.status = SearchStatus::found;
            direct.cost = grid.estimate(grid.id(from), grid.id(goal));
            return direct;
        }
    }
    auto result = search(grid, from, goal, options);
    if (algorithm == RtsAlgorithm::theta && result.status == SearchStatus::found)
        return discrete_segments(grid, result.path, result);
    return result;
}

RtsMap::RtsMap(int width, int height) : grid_(width, height), tiles_(std::make_shared<detail::Buffer<Tile, MemoryKind::terrain>>(grid_.size())) {}

Tile RtsMap::tile(Point p) const { return tiles_->at(grid_.id(p)); }

void RtsMap::set_tile(Point p, Tile value) {
    const auto id = grid_.id(p);
    const auto old = tiles_->at(id);
    const bool was_elevated = old.height != 0;
    if (!tiles_.unique()) tiles_ = std::make_shared<detail::Buffer<Tile, MemoryKind::terrain>>(*tiles_);
    (*tiles_)[id] = value;
    tile_hash_ ^= tile_hash(id, old) ^ tile_hash(id, value);
    if (was_elevated && !value.height) --elevated_cells_;
    if (!was_elevated && value.height) ++elevated_cells_;
    ++revision_;
}

std::uint64_t RtsMap::state_hash() const noexcept {
    StateHash hash;
    hash.add(grid_.width()); hash.add(grid_.height()); hash.add(revision_); hash.add(tile_hash_);
    for (const auto& [key, footprint] : footprints_) {
        hash.add(key); hash.add(footprint.ground); hash.add(footprint.air);
        hash.add(footprint.cells.size());
        for (Cell id : footprint.cells) hash.add(id);
    }
    return hash.value;
}

void RtsMap::set_footprint(std::int32_t key, const std::vector<Point>& cells, bool ground, bool air) {
    Footprint footprint{{}, ground, air};
    for (const auto point : cells) {
        const auto id = grid_.id(point);
        if (id == no_cell) throw std::out_of_range("Footprint outside map");
        footprint.cells.push_back(id);
    }
    footprints_.insert_or_assign(key, std::move(footprint));
    ++revision_;
}

void RtsMap::remove_footprint(std::int32_t key) {
    if (footprints_.erase(key)) ++revision_;
}

std::vector<Cell> RtsMap::footprint_cells(Point p, int radius) const {
    check_profile(Layer::ground, radius);
    return footprint_cells_side(p, 2 * radius + 1);
}

std::vector<Cell> RtsMap::footprint_cells_side(Point p, int side) const {
    if (side < 1 || side > 17) throw std::invalid_argument("Invalid footprint");
    if (grid_.id(p) == no_cell) throw std::out_of_range("Footprint center outside map");
    std::vector<Cell> cells;
    for (int y = -(side - 1) / 2; y <= side / 2; ++y) {
        for (int x = -(side - 1) / 2; x <= side / 2; ++x) cells.push_back(grid_.id({p.x + x, p.y + y}));
    }
    return cells;
}

std::unique_ptr<Graph> RtsMap::graph(Layer layer, int radius, const std::vector<Cell>& occupied, int footprint_side) const {
    check_profile(layer, radius);
    const int side = footprint_side ? footprint_side : 2 * radius + 1;
    if (side < 1 || side > 17) throw std::invalid_argument("Invalid footprint");
    std::vector<Cell> blocked;
    for (const auto& [key, footprint] : footprints_) {
        if (layer == Layer::ground ? footprint.ground : footprint.air) {
            blocked.insert(blocked.end(), footprint.cells.begin(), footprint.cells.end());
        }
    }
    for (const auto cell : occupied) if (cell >= 0 && cell < grid_.size()) blocked.push_back(cell);
    return std::make_unique<TerrainGraph>(grid_.width(), grid_.height(), tiles_, std::move(blocked), layer, side,
                                          elevated_cells_ == 0);
}

SearchResult RtsMap::route(Point start, Point goal, Layer layer, int radius, const RtsOptions& options) const {
    const auto terrain = graph(layer, radius);
    return rts_route(*terrain, start, goal, options);
}

std::size_t Squad::occupancy_group(Layer layer) const noexcept {
    return !options_.shared_unit_occupancy && layer == Layer::air ? 1 : 0;
}

Squad::Squad(const RtsMap& map, std::vector<Unit> units, const RtsOptions& options) : map_(map), options_(options) {
    if (options_.algorithm == RtsAlgorithm::sc2) {
        options_.algorithm = RtsAlgorithm::astar;
        options_.movement = RtsMovement::sc2_push;
    }
    set_movement_rule(options_.movement);
    set_avoidance(options_.avoidance);
    std::sort(units.begin(), units.end(), [](const Unit& a, const Unit& b) { return a.id < b.id; });
    const auto& grid = map_.grid();
    std::map<std::pair<Layer, int>, std::shared_ptr<const Graph>> spawn_graphs;
    units_.reserve(units.size());
    for (const auto unit : units) {
        if (unit.move_interval < 1 || unit.move_interval > 4) {
            throw std::invalid_argument("RTS move interval must be 1-4 ticks");
        }
        if (unit.move_speed < 1 || unit.move_speed > 4) {
            throw std::invalid_argument("RTS move speed must be 1-4 steps");
        }
        const auto [entry, inserted] = spawn_graphs.try_emplace({unit.layer, unit_side(unit)});
        if (inserted) entry->second = map_.graph(unit.layer, unit.radius, {}, unit_side(unit));
        const auto& graph = *entry->second;
        const auto cells = map_.footprint_cells_side(unit.position, unit_side(unit));
        if ((!units_.empty() && units_.back().unit.id == unit.id) || !graph.open(graph.id(unit.position)) ||
            std::any_of(cells.begin(), cells.end(), [&](Cell cell) { return occupied_cell(unit.layer, cell); })) {
            throw std::invalid_argument("Invalid or overlapping unit spawn");
        }
        auto& occupied = occupied_[occupancy_group(unit.layer)];
        if (occupied.empty()) occupied.resize((grid.size() + 63) / 64);
        mark_occupancy(unit, true);
        units_.push_back({unit, std::nullopt, {}});
    }
    command_revision_ = map_.revision();
    prepare_navigation();
    if (hierarchical() || grid.size() >= large_repair_map) {
        const int span = hierarchical() ? options_.hierarchy.sector_size : std::max(64, options_.hierarchy.sector_size);
        const auto side = 3 * std::min(span, std::max(grid.width(), grid.height()));
        repair_collision_cache_.resize(std::min(side, grid.width()) * std::min(side, grid.height()));
    }
    if (hierarchical() && !units_.empty()) {
        predicted_motion_.reserve(units_.size() - 1);
    }
}

void Squad::prepare_navigation() {
    if (index_revision_ != map_.revision()) {
        indexes_.clear();
        annotated_indexes_.clear();
        sector_tools_.clear();
        static_graphs_.clear();
        index_revision_ = map_.revision();
    }
    const auto space = route_space(options_);
    const auto method = space == RtsSpace::mma ? Abstraction::mma : Abstraction::hpa;
    std::set<Layer> annotated_changed;
    for (const auto& state : units_) {
        const auto& unit = state.unit;
        const auto key = std::make_pair(unit.layer, unit_side(unit));
        if (static_graphs_.count(key)) continue;
        const auto graph = map_.graph(unit.layer, unit.radius, {}, key.second);
        auto terrain = std::make_shared<TerrainGraph>(static_cast<TerrainGraph&>(*graph));
        terrain->prepare_static_collision();
        static_graphs_.emplace(key, terrain);
        if (space == RtsSpace::haa && terrain->flat() && key.second <= 7)
            annotated_changed.insert(unit.layer);
        if (!hierarchical()) continue;
        auto index = std::make_unique<Hierarchy>(terrain->centers(), method, options_.hierarchy,
            terrain->flat() ? nullptr : terrain);
        if (staged_planning() && space == RtsSpace::mma) index->prepare_mma_landmarks();
        indexes_.emplace(key, std::move(index));
    }
    for (const auto layer : annotated_changed) {
        std::vector<int> sizes;
        for (const auto& [key, terrain] : static_graphs_) {
            if (key.first == layer && key.second <= 7 && terrain->flat()) sizes.push_back(key.second);
        }
        const auto base = map_.graph(layer, 0);
        const auto& terrain = static_cast<const TerrainGraph&>(*base);
        annotated_indexes_[layer] = std::make_unique<AnnotatedHierarchy>(terrain.centers(), sizes, options_.hierarchy);
    }
}

bool Squad::hierarchical() const noexcept {
    return route_space(options_) != RtsSpace::automatic;
}

bool Squad::staged_planning() const noexcept {
    return options_.incremental_hierarchy && hierarchical() && map_.grid().size() >= large_repair_map;
}

void Squad::reset_route(UnitState& state) {
    repairs_.erase(state.unit.id);
    for (auto& [passage, waiters] : passage_waiters_) waiters.erase(state.unit.id);
    for (auto it = reservations_.begin(); it != reservations_.end();) {
        if (it->second.owner == state.unit.id) it = reservations_.erase(it);
        else ++it;
    }
    state.goal.reset();
    state.path.clear();
    state.waypoints.clear();
    state.next_waypoint = 0;
    state.segment_blocked = false;
    state.direct_segments = false;
}

void Squad::schedule_plan(const std::vector<std::int32_t>& selected_ids) {
    if (!staged_planning() || (pending_plans_.empty() && selected_ids.size() == 1)) {
        plan(selected_ids);
        return;
    }
    idle_steps_ = 0;
    command_revision_ = map_.revision();
    for (auto& state : units_) {
        const auto id = state.unit.id;
        if (!state.target || std::find(selected_ids.begin(), selected_ids.end(), id) == selected_ids.end()) continue;
        reset_route(state);
        state.target_redirected = false;
        if (std::find(pending_plans_.begin(), pending_plans_.end(), id) == pending_plans_.end()) pending_plans_.push_back(id);
    }
    const auto& grid = map_.grid();
    const auto priority = [&](std::int32_t id) {
        const auto& state = *std::lower_bound(units_.begin(), units_.end(), id,
            [](const UnitState& unit, std::int32_t value) { return unit.unit.id < value; });
        const auto target = grid.id(*state.target);
        return std::make_tuple(occupancy_group(state.unit.layer), target,
                               grid.estimate(grid.id(state.unit.position), target), id);
    };
    std::sort(pending_plans_.begin(), pending_plans_.end(), [&](auto a, auto b) { return priority(a) < priority(b); });
}

void Squad::command(Point target) {
    std::vector<std::int32_t> ids;
    for (const auto& state : units_) ids.push_back(state.unit.id);
    command(target, ids);
}

void Squad::command(Point target, const std::vector<std::int32_t>& selected_ids) {
    if (map_.grid().id(target) == no_cell) throw std::out_of_range("Target outside map");
    for (const auto id : selected_ids) {
        const auto state = std::lower_bound(units_.begin(), units_.end(), id,
            [](const UnitState& unit, std::int32_t key) { return unit.unit.id < key; });
        if (state != units_.end() && state->unit.id == id) state->target = target;
    }
    if (command_revision_ != map_.revision()) {
        std::vector<std::int32_t> active;
        for (const auto& state : units_) if (state.target) active.push_back(state.unit.id);
        schedule_plan(active);
    } else {
        schedule_plan(selected_ids);
    }
}

std::vector<std::int32_t> Squad::place_units(Point target, std::int32_t anchor,
                                              const std::vector<std::int32_t>& selected_ids, bool duplicate) {
    const auto& grid = map_.grid();
    if (grid.id(target) == no_cell || units_.empty()) return {};
    const std::set<std::int32_t> sources(selected_ids.begin(), selected_ids.end());
    if (!sources.count(anchor)) return {};
    const auto last_id = units_.back().unit.id;
    if (duplicate && std::int64_t(last_id) + static_cast<std::int64_t>(sources.size()) > std::numeric_limits<std::int32_t>::max())
        return {};
    std::vector<std::size_t> indices;
    Point origin;
    std::array<std::unordered_set<Cell>, 2> vacated, destinations;
    for (const auto id : sources) {
        const auto state = std::lower_bound(units_.begin(), units_.end(), id,
            [](const UnitState& unit, std::int32_t key) { return unit.unit.id < key; });
        if (state == units_.end() || state->unit.id != id) return {};
        indices.push_back(static_cast<std::size_t>(state - units_.begin()));
        const auto& unit = state->unit;
        if (id == anchor) origin = unit.position;
        if (!duplicate) {
            const auto cells = map_.footprint_cells_side(unit.position, unit_side(unit));
            vacated[occupancy_group(unit.layer)].insert(cells.begin(), cells.end());
        }
    }
    prepare_navigation();
    std::vector<Unit> placed;
    std::vector<std::int32_t> ids;
    placed.reserve(indices.size());
    ids.reserve(indices.size());
    for (const auto index : indices) {
        auto unit = units_[index].unit;
        unit.position.x += target.x - origin.x;
        unit.position.y += target.y - origin.y;
        if (!static_graph(unit).open(grid.id(unit.position))) return {};
        const auto group = occupancy_group(unit.layer);
        const auto cells = map_.footprint_cells_side(unit.position, unit_side(unit));
        for (const auto cell : cells) {
            if ((occupied_cell(unit.layer, cell) && !vacated[group].count(cell)) ||
                !destinations[group].insert(cell).second) return {};
        }
        if (duplicate) unit.id = last_id + static_cast<std::int32_t>(placed.size() + 1);
        placed.push_back(unit);
        ids.push_back(unit.id);
    }
    if (duplicate) {
        units_.reserve(units_.size() + placed.size());
        for (const auto& unit : placed) units_.push_back({unit, std::nullopt, {}});
    } else {
        pending_plans_.erase(std::remove_if(pending_plans_.begin(), pending_plans_.end(),
            [&](auto id) { return sources.count(id); }), pending_plans_.end());
        for (const auto index : indices) mark_occupancy(units_[index].unit, false);
        for (std::size_t i = 0; i < indices.size(); ++i) {
            auto& state = units_[indices[i]];
            reset_route(state);
            incremental_stages_.erase(state.unit.id);
            state.target.reset();
            state.pushed_by.reset();
            state.target_redirected = false;
            state.unit = placed[i];
            state.next_move_tick = 0;
        }
    }
    for (const auto& unit : placed) mark_occupancy(unit, true);
    return ids;
}

void Squad::plan(const std::vector<std::int32_t>& selected_ids) {
    const auto& grid = map_.grid();
    idle_steps_ = 0;
    command_revision_ = map_.revision();
    prepare_navigation();
    std::array<std::set<Cell>, 2> claimed;
    std::array<std::map<Cell, const Unit*>, 2> idle_occupants;
    const std::unordered_set<std::int32_t> chosen(selected_ids.begin(), selected_ids.end());
    const auto selected = [&](const auto& state) {
        return state.target && chosen.count(state.unit.id);
    };
    for (const auto& state : units_) {
        if (selected(state) || std::find(pending_plans_.begin(), pending_plans_.end(), state.unit.id) != pending_plans_.end()) continue;
        const auto group = occupancy_group(state.unit.layer);
        const auto cells = map_.footprint_cells_side(state.goal.value_or(state.unit.position), unit_side(state.unit));
        if (options_.movement == RtsMovement::sc2_push && !state.goal && !state.target) {
            for (auto cell : cells) idle_occupants[group].emplace(cell, &state.unit);
        } else {
            claimed[group].insert(cells.begin(), cells.end());
        }
    }
    std::vector<UnitState*> moving;
    for (auto& state : units_) if (selected(state)) moving.push_back(&state);
    // Front units receive their slots first so they do not stop behind following units.
    const auto priority = [&](const UnitState& state) {
        const auto destination = grid.id(*state.target);
        return std::make_tuple(occupancy_group(state.unit.layer), destination,
                               grid.estimate(grid.id(state.unit.position), destination), state.unit.id);
    };
    std::sort(moving.begin(), moving.end(), [&](const UnitState* a, const UnitState* b) {
        return priority(*a) < priority(*b);
    });
    for (auto* moving_state : moving) {
        auto& state = *moving_state;
        reset_route(state);
        state.target_redirected = false;
        const auto target_id = grid.id(*state.target);
        const auto& unit = state.unit;
        const auto* graph = &static_graph(unit);
        const auto group = occupancy_group(unit.layer);
        auto& layer_claims = claimed[group];
        const auto* index = hierarchical() ? indexes_.at({unit.layer, unit_side(unit)}).get() : nullptr;
        using Candidate = std::tuple<Cost, std::int64_t, Cell>;
        const Candidate none{infinite_cost, 0, no_cell};
        auto best = none;
        auto target = grid.point(target_id);
        if (index && !index->connected(unit.position, target)) {
            const auto landing = measured(state, tick_, options_.profile_timeline, "Hierarchy::reachable slot", [&] {
                return index->project_reachable(unit.position, target);
            });
            if (!landing) continue;
            target = *landing;
            state.target_redirected = true;
        }
        const auto rally_id = grid.id(target);
        const auto dx = target.x - unit.position.x, dy = target.y - unit.position.y;
        const auto available = [&](Point point, int padding) {
            const int low = (unit_side(unit) - 1) / 2 + padding, high = unit_side(unit) / 2 + padding;
            for (int y = std::max(0, point.y - low); y <= std::min(grid.height() - 1, point.y + high); ++y) {
                for (int x = std::max(0, point.x - low); x <= std::min(grid.width() - 1, point.x + high); ++x) {
                    const auto cell = grid.id({x, y});
                    if (layer_claims.count(cell)) return false;
                    const auto occupant = idle_occupants[group].find(cell);
                    if (occupant != idle_occupants[group].end() &&
                        (grid.id(point) != target_id || occupant->second->layer != unit.layer ||
                         unit_side(*occupant->second) >= unit_side(unit))) return false;
                }
            }
            return true;
        };
        const auto consider = [&](Cell cell, int padding = 0) {
            if (!graph->open(cell)) return;
            const auto p = grid.point(cell);
            const auto forward = std::int64_t(p.x - target.x) * dx + std::int64_t(p.y - target.y) * dy;
            const Candidate candidate{grid.estimate(cell, rally_id), -forward, cell};
            if (candidate < best && (!index || index->connected(unit.position, p)) && available(p, padding)) best = candidate;
        };
        const auto ring_limit = index ? options_.hierarchy.sector_size + 1 : std::max(grid.width(), grid.height());
        const auto find_slot = [&](int padding) {
            for (int ring = 0; ring < ring_limit && 10u * ring <= std::get<0>(best); ++ring) {
                for (int offset = -ring; offset <= ring; ++offset) {
                    consider(grid.id({target.x + offset, target.y - ring}), padding);
                    if (ring) consider(grid.id({target.x + offset, target.y + ring}), padding);
                    if (ring && std::abs(offset) < ring) {
                        consider(grid.id({target.x - ring, target.y + offset}), padding);
                        consider(grid.id({target.x + ring, target.y + offset}), padding);
                    }
                }
            }
        };
        // Leave an approach lane when several units converge over different routes.
        const bool large_formation = staged_planning() && options_.shared_unit_occupancy &&
            std::any_of(units_.begin(), units_.end(), [&](const auto& other) {
                return &other != &state && occupancy_group(other.unit.layer) == occupancy_group(unit.layer) &&
                    other.target && grid.id(*other.target) == target_id;
            });
        if (state.target_redirected || large_formation) find_slot(unit_side(unit));
        if (std::get<2>(best) == no_cell) find_slot(0);
        if (index && std::get<2>(best) == no_cell) consider(grid.id(unit.position));
        if (std::get<2>(best) == no_cell) continue;
        auto propose = [&] {
            const auto goal = grid.point(std::get<2>(best));
            if (!index) return measured(state, tick_, options_.profile_timeline, algorithm_name(options_.algorithm), [&] {
                return rts_route(*graph, unit.position, goal, options_);
            });
            HierarchyPlan abstract;
            const auto annotated = annotated_indexes_.find(unit.layer);
            if (annotated != annotated_indexes_.end() && unit_side(unit) <= 7) {
                abstract = measured(state, tick_, options_.profile_timeline, "Hierarchy::annotated plan", [&] {
                    return annotated->second->plan(unit.position, goal, unit_side(unit), options_.max_expanded);
                });
            }
            if (abstract.status == SearchStatus::unreachable) {
                abstract = measured(state, tick_, options_.profile_timeline, "Hierarchy::plan", [&] {
                    return index->plan(unit.position, goal, options_.max_expanded);
                });
            }
            state.waypoints = std::move(abstract.waypoints);
            SearchResult result;
            result.status = abstract.status;
            return result;
        };
        auto route = propose();
        if (!index && route.status == SearchStatus::unreachable) {
            const auto reachable = measured(state, tick_, options_.profile_timeline, "search / reachable flow", [&] {
                return search(*graph, unit.position, unit.position, {Algorithm::flow, options_.max_expanded});
            });
            best = none;
            for (Cell id = 0; id < static_cast<Cell>(reachable.distances.size()); ++id) {
                if (reachable.distances[id] != infinite_cost) consider(id);
            }
            if (std::get<2>(best) != no_cell) route = propose();
        }
        if (std::get<2>(best) != no_cell && route.status == SearchStatus::found) {
            state.goal = grid.point(std::get<2>(best));
            const auto cells = map_.footprint_cells_side(*state.goal, unit_side(unit));
            layer_claims.insert(cells.begin(), cells.end());
            if (!route.path.empty()) state.path.assign(route.path.begin() + 1, route.path.end());
        }
    }
}

bool Squad::set_unit_footprint(std::int32_t id, int side) {
    if (side < 1 || side > 7) return false;
    const auto found = std::find_if(units_.begin(), units_.end(), [id](const auto& state) { return state.unit.id == id; });
    if (found == units_.end()) return false;
    const auto& unit = found->unit;
    std::vector<Cell> occupied;
    for (const auto& other : units_) {
        if (&other == &*found || occupancy_group(other.unit.layer) != occupancy_group(unit.layer)) continue;
        const auto cells = map_.footprint_cells_side(other.unit.position, unit_side(other.unit));
        occupied.insert(occupied.end(), cells.begin(), cells.end());
    }
    const auto graph = map_.graph(unit.layer, 0, occupied, side);
    if (!graph->open(graph->id(unit.position))) return false;
    repairs_.erase(id);
    incremental_stages_.erase(id);
    mark_occupancy(found->unit, false);
    found->unit.footprint_side = side;
    mark_occupancy(found->unit, true);
    prepare_navigation();
    if (found->target) command(*found->target, {id});
    return true;
}

SearchResult Squad::experimental_segment(const Unit& unit, Point from, Point goal) {
    const auto span = options_.hierarchy.sector_size;
    const Point origin{from.x / span * span, from.y / span * span};
    if (goal.x / span != from.x / span || goal.y / span != from.y / span) return {};
    const auto algorithm = options_.algorithm;
    const auto& terrain = static_graph(unit);
    const SectorKey key{unit.layer, unit_side(unit), origin.x, origin.y};
    const auto stored = std::find_if(sector_tools_.begin(), sector_tools_.end(), [&](const auto& entry) { return entry.first == key; });
    if (stored == sector_tools_.end()) {
        sector_tools_.emplace_front(key, SectorTools{sector_clearance(terrain, map_.grid(), origin, span)});
        if (sector_tools_.size() > 8) sector_tools_.pop_back();
    } else sector_tools_.splice(sector_tools_.begin(), sector_tools_, stored);
    auto& tools = sector_tools_.front().second;
    const auto& crop = tools.grid;
    const Point a{from.x - origin.x, from.y - origin.y}, b{goal.x - origin.x, goal.y - origin.y};
    const auto query = SearchOptions{grid_algorithm(algorithm),
        options_.max_expanded ? std::min<std::uint64_t>(options_.max_expanded, 4096) : 4096};
    SearchResult path;
    if (algorithm == RtsAlgorithm::jps_plus) {
        if (!tools.jumps) tools.jumps.emplace(crop);
        path = tools.jumps->find(a, b, query);
    } else if (algorithm == RtsAlgorithm::cpd) {
        if (!tools.database) tools.database.emplace(crop, 4);
        path = tools.database->find(a, b, query);
    } else if (algorithm == RtsAlgorithm::contraction) {
        if (!tools.contraction) tools.contraction.emplace(crop);
        path = tools.contraction->find(a, b, query);
    } else if (algorithm == RtsAlgorithm::subgoal) {
        if (!tools.subgoals) tools.subgoals.emplace(crop, 3000000);
        path = tools.subgoals->find(a, b, query);
    } else if (interval_route(algorithm)) {
        if (!tools.mesh) tools.mesh.emplace(NavigationMesh::from_grid(crop, algorithm == RtsAlgorithm::polyanya));
        path = mesh_segment(*tools.mesh, crop, a, b, query.max_expanded);
    } else if (algorithm == RtsAlgorithm::lpa || algorithm == RtsAlgorithm::dstar_lite) {
        auto found = incremental_stages_.find(unit.id);
        const auto source = crop.id(a), target = crop.id(b);
        if (found != incremental_stages_.end() && (found->second.key != key || found->second.goal != target ||
            (algorithm == RtsAlgorithm::lpa && found->second.from != source))) {
            incremental_stages_.erase(found);
            found = incremental_stages_.end();
        }
        if (found == incremental_stages_.end()) {
            found = incremental_stages_.emplace(unit.id, IncrementalStage{key, source, target,
                index_revision_, crop, IncrementalGridSearch(crop, a, b, query.algorithm)}).first;
        }
        auto& state = found->second;
        if (state.revision != index_revision_) {
            for (Cell cell = 0; cell < crop.size(); ++cell) {
                if (state.grid.open(cell) != crop.open(cell)) state.search.set_blocked(crop.point(cell), !crop.open(cell));
            }
            state.grid = crop;
            state.revision = index_revision_;
        }
        if (algorithm == RtsAlgorithm::dstar_lite && state.from != source) {
            state.search.move_start(a);
            state.from = source;
        }
        path = state.search.find(query);
    } else {
        path = detail::refine_sector(crop, a, b, algorithm, query);
    }
    return translate_and_validate(std::move(path), terrain, origin);
}

SearchResult Squad::segment_route(UnitState& state, Point from, Point goal, const Graph& clearance, bool prefetch) {
    const auto direct = [&] {
        return measured(state, tick_, options_.profile_timeline,
            prefetch ? "Hierarchy::prefetch" : "Hierarchy::straight stage", [&] {
                return straight_stage(clearance, from, goal);
            });
    };
    const bool straight_first = options_.algorithm == RtsAlgorithm::astar && options_.space != RtsSpace::automatic;
    if (straight_first) {
        auto result = direct();
        if (result.status == SearchStatus::found) return result;
    }
    if ((extended_route(options_.algorithm) && options_.algorithm != RtsAlgorithm::haa) ||
        options_.space != RtsSpace::automatic) {
        try {
            auto result = measured(state, tick_, options_.profile_timeline, algorithm_name(options_.algorithm), [&] {
                return experimental_segment(state.unit, from, goal);
            });
            if (result.status == SearchStatus::found) return result;
        } catch (const std::length_error&) {
            // A dense sector can exceed an experimental index's build budget.
        }
    }
    const auto detailed = [&] {
        return indexes_.at({state.unit.layer, unit_side(state.unit)})->refine(from, goal);
    };
    if (prefetch) {
        return measured(state, tick_, options_.profile_timeline, "Hierarchy::prefetch", [&] {
            if (!straight_first) {
                auto result = straight_stage(clearance, from, goal);
                if (result.status == SearchStatus::found) return result;
            }
            return detailed();
        });
    }
    if (!straight_first) {
        auto result = direct();
        if (result.status == SearchStatus::found) return result;
    }
    return measured(state, tick_, options_.profile_timeline, "Hierarchy::refine", detailed);
}

SearchResult Squad::next_segment(UnitState& state, Point from, const Graph& clearance, bool prefetch) {
    const auto space = route_space(options_);
    if ((space == RtsSpace::hpa || space == RtsSpace::mma) && shortcut_checks_ &&
        state.next_waypoint + 1 < state.waypoints.size()) {
        const auto cap = options_.max_expanded ? std::min(shortcut_expansions_, options_.max_expanded) : shortcut_expansions_;
        detail::PortalShortcutBudget work{shortcut_checks_, cap, shortcut_searches_};
        auto shortcut = measured(state, tick_, options_.profile_timeline,
            prefetch ? "Hierarchy::portal prefetch" : "Hierarchy::portal shortcut", [&] {
                const RepairWindow window(clearance, map_.grid(), from, options_.hierarchy.sector_size,
                                          repair_collision_cache_.data(), next_repair_stamp());
                return detail::portal_shortcut(window, from, state.waypoints, state.next_waypoint, work,
                    [&](Point a, Point b) { return permits(clearance, a, b); });
            });
        shortcut_expansions_ -= cap - work.expansions;
        shortcut_checks_ = work.ray_checks;
        shortcut_searches_ = work.searches;
        if (shortcut.status == SearchStatus::found) return shortcut;
    }
    auto segment = segment_route(state, from, state.waypoints[state.next_waypoint], clearance, prefetch);
    if (segment.status == SearchStatus::found) ++state.next_waypoint;
    return segment;
}

void Squad::refine(UnitState& state, const Graph& clearance) {
    const auto& grid = map_.grid();
    const auto position = state.unit.position;
    while (state.next_waypoint < state.waypoints.size() &&
           grid.id(state.waypoints[state.next_waypoint]) == grid.id(position)) ++state.next_waypoint;
    if (state.next_waypoint == state.waypoints.size()) return;
    auto segment = next_segment(state, position, clearance);
    if (segment.status != SearchStatus::found) return;
    state.path.assign(segment.path.begin() + 1, segment.path.end());
}

void Squad::repair_segment(UnitState& state, const Graph& live, const Graph& terrain) {
    const auto& unit = state.unit;
    const auto strategy = options_.avoidance;
    if (strategy == RtsAvoidance::wait || strategy == RtsAvoidance::reserve) return;

    auto& repair = repairs_.try_emplace(unit.id, Repair{tick_}).first->second;
    const auto& grid = map_.grid();
    const int span = options_.hierarchy.sector_size;
    if (tick_ < repair.next_attempt) return;
    const RepairWindow window(live, grid, unit.position, span, repair_collision_cache_.data(), next_repair_stamp());
    StateHash nearby;
    for (const auto& other : units_) {
        if (&other == &state || occupancy_group(other.unit.layer) != occupancy_group(unit.layer)) continue;
        if (!window.overlaps(other.unit.position, unit_side(other.unit))) continue;
        nearby.add(other.unit.id);
        nearby.add(grid.id(other.unit.position));
        nearby.add(unit_side(other.unit));
    }
    if (strategy == RtsAvoidance::adaptive && tick_ - repair.blocked_since < 2 &&
        !state.path.empty() && permits(terrain, unit.position, state.path.front())) {
        return;
    }
    const bool changed = repair.nearby_occupancy != nearby.value;
    repair.nearby_occupancy = nearby.value;
    repair.next_attempt = tick_ + (changed ? 3 : 8);

    if ((strategy == RtsAvoidance::adaptive || strategy == RtsAvoidance::cooperative) && !state.path.empty()) {
        const auto repaired = measured(state, tick_, options_.profile_timeline, "movement / cooperative window", [&] {
            return cooperative_step(state, live, terrain);
        });
        if (repaired || strategy == RtsAvoidance::cooperative) return;
    }

    // The current stage is the last emitted waypoint. A successful splice
    // preserves the remaining abstract route and never leaves the 3x3 sector window.
    const auto first = state.next_waypoint && !state.path.empty() ? state.next_waypoint - 1 : state.next_waypoint;
    if (strategy == RtsAvoidance::adaptive || strategy == RtsAvoidance::local) {
        std::array<std::size_t, 4> candidates{};
        std::size_t count = 0;
        for (auto stage = first; stage < std::min(first + 4, state.waypoints.size()); ++stage) {
            const auto target = state.waypoints[stage];
            if (grid.id(target) == grid.id(unit.position) || !window.open(window.id(target))) continue;
            auto straight = measured(state, tick_, options_.profile_timeline, "Hierarchy::straight stage", [&] {
                return straight_stage(live, unit.position, target);
            });
            if (straight.status == SearchStatus::found) {
                state.path.assign(straight.path.begin() + 1, straight.path.end());
                state.next_waypoint = stage + 1;
                return;
            }
            candidates[count++] = stage;
        }
        const auto phases = count + (strategy == RtsAvoidance::adaptive ? 1u : 0u);
        const auto phase = phases ? repair.next_candidate % phases : 0;
        if (phase < count) {
            const auto budget = std::min({repair_work_, std::uint64_t{128},
                options_.max_expanded ? options_.max_expanded : std::uint64_t{128}});
            if (!budget) return;
            const auto stage = candidates[phase];
            ++repair.next_candidate;
            const auto target = state.waypoints[stage];
            auto route = measured(state, tick_, options_.profile_timeline, "search / local stage repair", [&] {
                auto result = search(window, unit.position, target, {Algorithm::astar, budget});
                if (result.status == SearchStatus::found) {
                    detail::smooth_grid_path(result.path, [&](Point a, Point b) { return permits(live, a, b); });
                }
                return result;
            });
            repair_work_ -= route.stats.expanded;
            if (route.status == SearchStatus::found) {
                state.path.assign(route.path.begin() + 1, route.path.end());
                state.next_waypoint = stage + 1;
                return;
            }
            if (phase + 1 < phases) repair.next_attempt = tick_ + 1;
            return;
        }
        if (count && tick_ - repair.blocked_since >= 4) ++repair.next_candidate;
    }
    if ((strategy != RtsAvoidance::adaptive && strategy != RtsAvoidance::abstract) || abstract_repair_used_) return;
    if (strategy == RtsAvoidance::adaptive && tick_ - repair.blocked_since < 4) {
        repair.next_attempt = tick_ + 1;
        return;
    }
    abstract_repair_used_ = true;
    const auto& index = indexes_.at({unit.layer, unit_side(unit)});
    const auto limit = options_.max_expanded ? std::min<std::uint64_t>(options_.max_expanded, 4096) : 4096;
    auto plan = measured(state, tick_, options_.profile_timeline, "Hierarchy::replan around blockage", [&] {
        return index->plan_avoiding(unit.position, *state.goal, limit, [&](Point from, Point to) {
            if (window.id(from) == no_cell && window.id(to) == no_cell) return true;
            return live.open(live.id(from)) && live.open(live.id(to));
        });
    });
    if (plan.status != SearchStatus::found || plan.waypoints.empty()) return;
    const auto stage = plan.waypoints.front();
    auto segment = segment_route(state, unit.position, stage, live);
    const bool clear = segment.status == SearchStatus::found && std::adjacent_find(segment.path.begin(), segment.path.end(),
        [&](Point from, Point to) { return !permits(live, from, to); }) == segment.path.end();
    if (!clear) {
        const auto budget = std::min({repair_work_, std::uint64_t{128},
            options_.max_expanded ? options_.max_expanded : std::uint64_t{128}});
        if (!budget || !window.open(window.id(stage))) return;
        segment = measured(state, tick_, options_.profile_timeline, "Hierarchy::refine replan", [&] {
            auto result = search(window, unit.position, stage, {Algorithm::astar, budget});
            if (result.status == SearchStatus::found) {
                detail::smooth_grid_path(result.path, [&](Point a, Point b) { return permits(live, a, b); });
            }
            return result;
        });
        repair_work_ -= segment.stats.expanded;
    }
    if (segment.status != SearchStatus::found || segment.path.size() < 2) return;
    state.waypoints = std::move(plan.waypoints);
    state.next_waypoint = 1;
    state.path.assign(segment.path.begin() + 1, segment.path.end());
}

bool Squad::cooperative_step(UnitState& state, const Graph& live, const Graph& terrain) {
    constexpr int horizon = cooperative_horizon_, diameter = 2 * horizon + 1;
    constexpr std::size_t capacity = 96;
    const auto limit = std::min<std::uint64_t>(capacity, repair_work_);
    if (!limit) return false;
    const auto& grid = map_.grid();
    const RepairWindow window(terrain, grid, state.unit.position, options_.hierarchy.sector_size);
    struct Move { Point position; std::size_t time, parent; };
    std::array<Move, capacity> queue;
    queue[0] = {state.unit.position, 0, 0};
    std::size_t queued = 1;
    std::array<std::array<bool, diameter * diameter>, horizon + 1> visited{};
    const auto rejoin_end = state.path.begin() + std::min<std::size_t>(horizon, state.path.size());
    predicted_motion_.clear();
    for (const auto& other : units_) {
        if (&other == &state || occupancy_group(other.unit.layer) != occupancy_group(state.unit.layer)) continue;
        MotionPrediction prediction{other.unit, {}};
        prediction.positions[0] = other.unit.position;
        const auto wait = other.next_move_tick > tick_ ? other.next_move_tick - tick_ : 0;
        for (std::size_t t = 1; t < prediction.positions.size(); ++t) {
            const auto steps = other.unit.move_interval == 1 ? t :
                t <= wait ? 0 : 1 + (t - wait - 1) / other.unit.move_interval;
            prediction.positions[t] = !steps || other.path.empty() ? other.unit.position :
                other.path[std::min<std::size_t>(steps, other.path.size()) - 1];
        }
        const int reach = horizon + std::max(unit_side(state.unit), unit_side(other.unit));
        if (std::any_of(prediction.positions.begin(), prediction.positions.end(), [&](Point p) {
            return std::abs(p.x - state.unit.position.x) <= reach && std::abs(p.y - state.unit.position.y) <= reach;
        })) predicted_motion_.push_back(prediction);
    }
    for (std::size_t cursor = 0; cursor < queued; ++cursor) {
        --repair_work_;
        const auto at = queue[cursor];
        const auto id = grid.id(at.position);
        const auto rejoin = std::find_if(state.path.begin(), rejoin_end, [&](Point p) { return grid.id(p) == id; });
        if (at.time && rejoin != rejoin_end) {
            std::vector<Point> prefix;
            for (auto i = cursor; i; i = queue[i].parent) prefix.push_back(queue[i].position);
            if (grid.id(prefix.back()) == grid.id(state.unit.position)) return true;
            std::vector<Point> path(prefix.rbegin(), prefix.rend());
            path.insert(path.end(), rejoin + 1, state.path.end());
            state.path = std::move(path);
            return true;
        }
        if (at.time == horizon) continue;
        const auto& graph = at.time == 0 ? live : terrain;
        const auto consider = [&](Point destination) {
            if (queued >= limit || window.id(destination) == no_cell) return;
            const int x = destination.x - state.unit.position.x + horizon;
            const int y = destination.y - state.unit.position.y + horizon;
            auto& seen = visited[at.time + 1][x + y * diameter];
            if (seen) return;
            auto mover = state.unit; mover.position = at.position;
            for (const auto& other : predicted_motion_) {
                auto predicted = other.unit;
                predicted.position = other.positions[at.time + 1];
                if (swept_overlap(mover, destination, predicted, other.positions[at.time])) return;
            }
            seen = true;
            queue[queued++] = {destination, at.time + 1, cursor};
        };
        consider(at.position);
        for (const auto edge : graph.neighbors(graph.id(at.position))) consider(graph.point(edge.cell));
    }
    return false;
}

bool Squad::reserve_passage(UnitState& state, const Graph& terrain) {
    const auto strategy = options_.avoidance;
    if (strategy != RtsAvoidance::adaptive && strategy != RtsAvoidance::reserve) return true;
    if (state.path.empty()) return true;
    const auto& grid = map_.grid();
    const int span = options_.hierarchy.sector_size, side = unit_side(state.unit);
    const auto sector = [&](Point p) { return p.x / span + ((grid.width() + span - 1) / span) * (p.y / span); };
    auto from = state.unit.position;
    const auto check = [&](Point to) {
        const auto entrance_point = from;
        from = to;
        const auto a = sector(entrance_point), b = sector(to);
        if (a == b || grid.estimate(grid.id(state.unit.position), grid.id(entrance_point)) > 10u * (2 * side + 1)) return 0;
        const int dx = direction(to.x - entrance_point.x), dy = direction(to.y - entrance_point.y);
        if (dx && dy) return 0;
        for (int offset : {-side, side}) {
            const Point entrance{entrance_point.x + offset * dy, entrance_point.y + offset * dx};
            const Point exit{to.x + offset * dy, to.y + offset * dx};
            if (terrain.open(terrain.id(entrance)) && terrain.open(terrain.id(exit))) return 0;
        }
        const auto gate = std::make_tuple(occupancy_group(state.unit.layer), std::min(a, b), std::max(a, b));
        const auto it = reservations_.find(gate);
        if (it != reservations_.end() && it->second.owner == state.unit.id) return 1;
        auto& waiters = passage_waiters_[gate];
        waiters.try_emplace(state.unit.id, PassageWait{tick_, tick_}).first->second.last_seen = tick_;
        if (it != reservations_.end()) return -1;
        const auto next = std::min_element(waiters.begin(), waiters.end(), [](const auto& left, const auto& right) {
            return std::tie(left.second.since, left.first) < std::tie(right.second.since, right.first);
        });
        if (next->first != state.unit.id) return -1;
        waiters.erase(next);
        reservations_.emplace(gate, Reservation{state.unit.id, tick_ + (4u * side + 8) * state.unit.move_interval, entrance_point, to});
        return 1;
    };
    for (std::size_t i = 0; i < std::min(state.path.size(), std::size_t(2 * side + 2)); ++i) {
        const auto verdict = check(state.path[i]);
        if (verdict != 0) return verdict > 0;
    }
    if (state.path.size() <= std::size_t(2 * side + 1) && state.next_waypoint < state.waypoints.size()) {
        const auto to = state.waypoints[state.next_waypoint];
        if (grid.estimate(grid.id(from), grid.id(to)) == 10) return check(to) >= 0;
    }
    return true;
}

bool Squad::has_pending_repairs() const noexcept {
    return std::any_of(repairs_.begin(), repairs_.end(), [&](const auto& entry) {
        return tick_ - entry.second.blocked_since < 24;
    });
}

bool Squad::has_pending_work() const noexcept {
    return !pending_plans_.empty() || has_pending_repairs();
}

bool Squad::set_unit_move_interval(std::int32_t id, int ticks) {
    if (ticks < 1 || ticks > 4) return false;
    const auto state = std::lower_bound(units_.begin(), units_.end(), id,
        [](const UnitState& unit, std::int32_t key) { return unit.unit.id < key; });
    if (state == units_.end() || state->unit.id != id) return false;
    if (state->unit.move_interval != ticks) {
        state->unit.move_interval = ticks;
        state->next_move_tick = 0;
        idle_steps_ = 0;
        for (auto& entry : reservations_) {
            if (entry.second.owner == id) {
                entry.second.expires = tick_ + (4u * unit_side(state->unit) + 8) * ticks;
            }
        }
    }
    return true;
}

bool Squad::set_unit_move_speed(std::int32_t id, int steps) {
    if (steps < 1 || steps > 4) return false;
    const auto state = std::lower_bound(units_.begin(), units_.end(), id,
        [](const UnitState& unit, std::int32_t key) { return unit.unit.id < key; });
    if (state == units_.end() || state->unit.id != id) return false;
    state->unit.move_speed = steps;
    return true;
}

void Squad::set_avoidance(RtsAvoidance avoidance) {
    if (avoidance < RtsAvoidance::adaptive || avoidance > RtsAvoidance::cooperative) {
        throw std::invalid_argument("Unknown RTS avoidance strategy");
    }
    options_.avoidance = avoidance;
    repairs_.clear();
    reservations_.clear();
    passage_waiters_.clear();
    idle_steps_ = 0;
}


void Squad::set_movement_rule(RtsMovement movement) {
    if (movement < RtsMovement::avoid || movement > RtsMovement::reservation) {
        throw std::invalid_argument("Unknown RTS movement rule");
    }
    if (options_.movement == movement) return;
    options_.movement = movement;
    std::vector<std::int32_t> active;
    const auto& grid = map_.grid();
    for (auto& state : units_) {
        state.pushed_by.reset();
        if (state.target && (!state.goal || grid.id(state.unit.position) != grid.id(*state.goal))) {
            active.push_back(state.unit.id);
        }
    }
    if (!active.empty()) schedule_plan(active);
}

bool Squad::coordinated_step(unsigned phase, bool& prefetched) {
    const auto& grid = map_.grid();
    std::vector<detail::MotionRequest> requests;
    std::vector<Cell> next;
    requests.reserve(units_.size());
    next.reserve(units_.size());
    for (auto& state : units_) {
        state.pushed_by.reset();
        const auto& unit = state.unit;
        const auto& terrain = static_graph(unit);
        const auto position = grid.id(unit.position);
        if (!movement_due(state, tick_, phase)) {
            requests.push_back({&terrain, position, position, position, unit_side(unit), occupancy_group(unit.layer), false});
            next.push_back(position);
            continue;
        }
        if (state.goal && position != grid.id(*state.goal)) {
            if (hierarchical() && state.path.empty()) refine(state, terrain);
            if (hierarchical() && options_.incremental_hierarchy && !prefetched && !state.path.empty() &&
                state.path.size() <= 2 && state.next_waypoint < state.waypoints.size()) {
                prefetch_segment(state, terrain);
                prefetched = true;
            }
            if (state.path.empty() || !permits(terrain, unit.position, state.path.front())) {
                const auto prefix = std::min<std::size_t>(state.path.size(), 5);
                const auto rejoin = prefix ? state.path[prefix - 1] : *state.goal;
                const auto budget = std::min<std::uint64_t>(128, repair_work_);
                if (!phase && budget && grid.estimate(position, grid.id(rejoin)) <= 140) {
                    auto repair = measured(state, tick_, options_.profile_timeline, "movement / rejoin stage", [&] {
                        auto shortcut = straight_stage(terrain, unit.position, rejoin);
                        if (shortcut.status == SearchStatus::found) return shortcut;
                        const RepairWindow window(terrain, grid, unit.position, options_.hierarchy.sector_size);
                        return search(window, unit.position, rejoin, {Algorithm::astar, budget});
                    });
                    repair_work_ -= repair.stats.expanded;
                    if (repair.status == SearchStatus::found && repair.path.size() > 1) {
                        state.path.erase(state.path.begin(), state.path.begin() + prefix);
                        state.path.insert(state.path.begin(), repair.path.begin() + 1, repair.path.end());
                    }
                }
            }
        }
        const bool has_step = state.goal && position != grid.id(*state.goal) && !state.path.empty() &&
            permits(terrain, unit.position, state.path.front());
        const auto wanted = has_step ? grid.id(state.path.front()) : position;
        const auto target = has_step ? grid.id(state.path[std::min<std::size_t>(state.path.size(), 4) - 1]) :
            !state.path.empty() ? grid.id(state.path.front()) :
            state.next_waypoint < state.waypoints.size() ? grid.id(state.waypoints[state.next_waypoint]) :
            state.goal ? grid.id(*state.goal) : position;
        requests.push_back({&terrain, position, wanted, target, unit_side(unit), occupancy_group(unit.layer), state.goal.has_value()});
        next.push_back(wanted);
    }
    const auto first = std::find_if(requests.begin(), requests.end(), [](const auto& request) {
        return request.position != request.preferred || request.position != request.target;
    });
    if (first == requests.end()) return false;
    bool conflict = std::any_of(requests.begin(), requests.end(), [](const auto& request) {
        return request.preferred == request.position && request.position != request.target;
    });
    for (std::size_t a = 0; a < requests.size() && !conflict; ++a) {
        for (std::size_t b = 0; b < a; ++b) {
            if (requests[a].group == requests[b].group &&
                detail::swept_grid_overlap(units_[a].unit.position, grid.point(next[a]), requests[a].side,
                                           units_[b].unit.position, grid.point(next[b]), requests[b].side)) {
                conflict = true;
                break;
            }
        }
    }
    if (conflict) {
        const auto name = options_.movement == RtsMovement::pibt ? "movement / PIBT" :
            options_.movement == RtsMovement::lacam ? "movement / LaCAM" : "movement / space-time reservation";
        next = measured(units_[first - requests.begin()], tick_, options_.profile_timeline, name, [&] {
            return detail::coordinate_step(grid, requests, options_.movement);
        });
    }
    bool moved = false;
    for (std::size_t i = 0; i < units_.size(); ++i) {
        if (next[i] != requests[i].position) mark_occupancy(units_[i].unit, false);
    }
    for (std::size_t i = 0; i < units_.size(); ++i) {
        if (next[i] == requests[i].position) continue;
        auto& state = units_[i];
        state.unit.position = grid.point(next[i]);
        state.next_move_tick = tick_ + state.unit.move_interval;
        mark_occupancy(state.unit, true);
        if (!state.path.empty() && grid.id(state.path.front()) == next[i]) state.path.erase(state.path.begin());
        repairs_.erase(state.unit.id);
        moved = true;
    }
    return moved;
}

const TerrainGraph& Squad::static_graph(const Unit& unit) const {
    return *static_graphs_.at({unit.layer, unit_side(unit)});
}

TerrainGraph Squad::movement_graph(const UnitState& state) const {
    return static_graph(state.unit).with_occupancy(occupied_[occupancy_group(state.unit.layer)], state.unit);
}

bool Squad::occupied_cell(Layer layer, Cell cell) const noexcept {
    const auto& bits = occupied_[occupancy_group(layer)];
    return !bits.empty() && (bits[cell >> 6] & (std::uint64_t{1} << (cell & 63)));
}

void Squad::mark_occupancy(const Unit& unit, bool occupied) {
    auto& bits = occupied_[occupancy_group(unit.layer)];
    const auto& grid = map_.grid();
    const int side = unit_side(unit), low = (side - 1) / 2, high = side / 2;
    for (int y = -low; y <= high; ++y) for (int x = -low; x <= high; ++x) {
        const auto cell = grid.id({unit.position.x + x, unit.position.y + y});
        if (cell == no_cell) continue;
        const auto mask = std::uint64_t{1} << (cell & 63);
        if (occupied) bits[cell >> 6] |= mask;
        else bits[cell >> 6] &= ~mask;
    }
}

bool Squad::try_push(std::size_t index, const std::vector<Point>& previous) {
    auto& mover = units_[index];
    const auto& unit = mover.unit;
    const auto start = unit.position;
    const auto next = mover.path.front();
    if (!permits(static_graph(unit), start, next)) return false;

    const auto& grid = map_.grid();
    const int side = unit_side(unit);
    const auto can_yield = [&](std::size_t i) {
        const auto& other = units_[i];
        const int size = unit_side(other.unit);
        const bool idle = !other.goal || grid.id(*other.goal) == grid.id(other.unit.position);
        return other.unit.layer == unit.layer && !other.pushed_by &&
               grid.id(previous[i]) == grid.id(other.unit.position) &&
               (size < side || (size == side && side <= 2 && idle));
    };
    const auto lateral = [&](std::size_t i, Point p) {
        const int offset = (unit_side(units_[i].unit) % 2 == 0) - (side % 2 == 0);
        return std::abs((next.x - start.x) * (2 * (p.y - start.y) + offset) -
                        (next.y - start.y) * (2 * (p.x - start.x) + offset));
    };

    std::vector<std::size_t> blockers, neighbors;
    std::vector<Point> ends;
    ends.reserve(units_.size());
    for (std::size_t i = 0; i < units_.size(); ++i) {
        const auto& other = units_[i].unit;
        ends.push_back(other.position);
        if (i == index || occupancy_group(other.layer) != occupancy_group(unit.layer)) continue;
        neighbors.push_back(i);
        if (!swept_overlap(unit, next, other, previous[i])) continue;
        if (!can_yield(i)) return false;
        blockers.push_back(i);
    }
    if (blockers.empty()) return false;
    // Move the outside of the row first so inner units can follow it sideways.
    std::stable_sort(blockers.begin(), blockers.end(), [&](auto a, auto b) {
        return lateral(a, ends[a]) > lateral(b, ends[b]);
    });

    std::vector<std::size_t> shifted;
    for (auto i : blockers) {
        const auto& blocker = units_[i].unit;
        const auto old = blocker.position;
        if (grid.id(ends[i]) != grid.id(old)) continue;
        const auto edges = static_graph(blocker).neighbors(grid.id(old));
        std::vector<std::tuple<int, Cost, Cell>> candidates;
        for (const auto edge : edges) {
            const auto p = grid.point(edge.cell);
            if (detail::swept_grid_overlap(start, start, side, old, p, unit_side(blocker))) continue;
            const bool advance = !detail::swept_grid_overlap(start, next, side, old, p, unit_side(blocker));
            const bool aside = lateral(i, p) > lateral(i, old);
            if (advance || aside) candidates.emplace_back(aside ? (advance ? 0 : 1) : 2, edge.cost, edge.cell);
        }
        std::sort(candidates.begin(), candidates.end());
        for (const auto& candidate : candidates) {
            const auto p = grid.point(std::get<2>(candidate));
            const int dx = p.x - old.x, dy = p.y - old.y;
            // Propagate this one-cell displacement through a bounded local chain.
            // Until the whole chain fits, ends still describes the last valid plan.
            std::vector<std::size_t> chain{i};
            bool clear = true;
            for (std::size_t k = 0; clear && k < chain.size(); ++k) {
                const auto& member = units_[chain[k]].unit;
                const auto from = member.position;
                const Point to{from.x + dx, from.y + dy};
                if (!permits(static_graph(member), from, to) ||
                    detail::swept_grid_overlap(start, start, side, from, to, unit_side(member))) {
                    clear = false;
                    break;
                }
                for (auto j : neighbors) {
                    // Chain members translate together and retain their original separation.
                    const auto& other = units_[j].unit;
                    if (!detail::swept_grid_overlap(from, to, unit_side(member), previous[j], ends[j], unit_side(other))) continue;
                    if (std::find(chain.begin(), chain.end(), j) != chain.end()) continue;
                    if (!can_yield(j) || grid.id(ends[j]) != grid.id(other.position) ||
                        chain.size() >= static_cast<std::size_t>(2 * side + 1)) {
                        clear = false;
                        break;
                    }
                    chain.push_back(j);
                }
            }
            if (!clear) continue;
            for (auto j : chain) {
                ends[j].x += dx;
                ends[j].y += dy;
                shifted.push_back(j);
            }
            break;
        }
    }
    if (shifted.empty()) return false;
    const bool advance = std::none_of(neighbors.begin(), neighbors.end(), [&](auto j) {
        return detail::swept_grid_overlap(start, next, side, previous[j], ends[j], unit_side(units_[j].unit));
    });
    // Vacate every old footprint before writing any new one (neighbors may follow each other).
    for (auto j : shifted) mark_occupancy(units_[j].unit, false);
    if (advance) mark_occupancy(unit, false);
    for (auto j : shifted) {
        auto& blocker = units_[j];
        measured(blocker, tick_, options_.profile_timeline, "movement / yield", [&] {
            blocker.unit.position = ends[j];
            blocker.pushed_by = unit.id;
            blocker.path.clear();
            repairs_.erase(blocker.unit.id);
            mark_occupancy(blocker.unit, true);
            return true;
        });
    }
    if (advance) {
        mover.unit.position = next;
        mover.next_move_tick = tick_ + unit.move_interval;
        mover.path.erase(mover.path.begin());
        mark_occupancy(unit, true);
    }
    return true;
}

std::uint32_t Squad::next_repair_stamp() {
    if (++repair_collision_stamp_ == (1u << 30)) {
        std::fill(repair_collision_cache_.begin(), repair_collision_cache_.end(), 0);
        repair_collision_stamp_ = 1;
    }
    return repair_collision_stamp_;
}

void Squad::repair_grid_path(UnitState& state, const Graph& live) {
    const auto& unit = state.unit;
    auto& repair = repairs_.try_emplace(unit.id, Repair{tick_, tick_ + 2}).first->second;
    const bool persistent = tick_ - repair.blocked_since >= 8;
    const std::uint64_t limit = persistent ? 384 : 192;
    const auto budget = std::min({repair_work_, limit, options_.max_expanded ? options_.max_expanded : limit});
    if (tick_ < repair.next_attempt || !budget) return;
    repair.next_attempt = tick_ + 3;
    const auto& grid = map_.grid();
    const auto span = options_.hierarchy.sector_size;
    // Let a short-lived conflict clear itself. Persistent conflicts can rejoin
    // farther ahead, with the same shared expansion budget for the tick.
    const RepairWindow window(live, grid, unit.position, persistent ? std::max(64, span) : span,
                              repair_collision_cache_.data(), next_repair_stamp());
    const auto phase = repair.next_candidate++ % 3;
    const std::size_t short_range = 4 * unit_side(unit) + 8;
    const std::size_t lookahead = persistent && phase < 2 ? std::size_t(span * (phase == 0 ? 2 : 1)) :
        phase == 1 ? (short_range + 1) / 2 : short_range;
    const auto from = window.id(unit.position);
    auto next = state.path.end();
    Point target = *state.goal;
    if (!state.path.empty()) {
        for (auto i = std::min(state.path.size(), lookahead); i > 0; --i) {
            const auto candidate = state.path.begin() + i - 1;
            const auto cell = window.id(*candidate);
            if (cell == from || !window.open(cell)) continue;
            target = *candidate;
            next = candidate + 1;
            break;
        }
    }
    if (!window.open(window.id(target)) || window.id(target) == from) return;
    auto detour = measured(state, tick_, options_.profile_timeline, "search / local grid repair", [&] {
        return search(window, unit.position, target, {Algorithm::astar, budget});
    });
    repair_work_ -= detour.stats.expanded;
    if (detour.status != SearchStatus::found || detour.path.size() < 2) return;
    detour.path.erase(detour.path.begin());
    detour.path.insert(detour.path.end(), next, state.path.end());
    state.path = std::move(detour.path);
}

void Squad::recover_formation() {
    const auto& grid = map_.grid();
    const bool hierarchy = hierarchical();
    if (hierarchy || grid.size() >= large_repair_map) {
        if (hierarchy && options_.movement < RtsMovement::pibt && options_.avoidance != RtsAvoidance::adaptive) return;
        for (auto& state : units_) {
            if (!state.goal || !state.target) continue;
            const auto start = grid.id(state.unit.position), goal = grid.id(*state.goal);
            const auto span = options_.hierarchy.sector_size;
            const auto clicked = grid.id(*state.target);
            const auto target = state.target_redirected ? goal : clicked;
            const auto nearby_slot = hierarchy ? grid.estimate(start, target) <= 10u * (2 * span + unit_side(state.unit)) :
                grid.estimate(start, goal) <= 10u * (4 * unit_side(state.unit) + 4);
            if (start == goal || !nearby_slot) continue;
            const auto graph = movement_graph(state);
            const auto work = std::min<std::uint64_t>(repair_work_, 256);
            if (!work) return;
            const RepairWindow window(graph, grid, state.unit.position, span,
                                      repair_collision_cache_.data(), next_repair_stamp());
            const auto root = window.id(state.unit.position);
            std::vector<Cell> parent(window.size(), no_cell), reached{root};
            std::vector<Cost> distances(window.size(), 0);
            parent[root] = root;
            measured(state, tick_, options_.profile_timeline, "search / local formation recovery", [&] {
                for (std::size_t i = 0; i < reached.size() && i < work; ++i) {
                    const auto from = reached[i];
                    for (const auto edge : window.neighbors(from)) {
                        if (parent[edge.cell] != no_cell) continue;
                        parent[edge.cell] = from;
                        distances[edge.cell] = distances[from] + edge.cost;
                        reached.push_back(edge.cell);
                    }
                }
                return reached.size();
            });
            repair_work_ -= std::min<std::uint64_t>(work, reached.size());
            auto best = std::make_tuple(grid.estimate(start, target), Cost{0}, root);
            const auto reserved = [&](Point p) {
                return std::any_of(units_.begin(), units_.end(), [&](const auto& other) {
                    if (&other == &state || !other.goal || occupancy_group(other.unit.layer) != occupancy_group(state.unit.layer)) return false;
                    auto a = state.unit; a.position = p;
                    auto b = other.unit; b.position = *other.goal;
                    return swept_overlap(a, p, b, *other.goal);
                });
            };
            for (const auto i : reached) {
                const auto p = window.point(i);
                const auto candidate = std::make_tuple(grid.estimate(grid.id(p), target), distances[i], i);
                if (candidate < best && !reserved(p)) best = candidate;
            }
            const auto destination = std::get<2>(best);
            if (destination == root) {
                if ((state.target_redirected || grid.estimate(start, target) <= grid.estimate(goal, target)) &&
                    !reserved(state.unit.position)) {
                    reset_route(state);
                    state.goal = state.unit.position;
                }
                continue;
            }
            std::vector<Point> route;
            for (auto at = destination; at != root; at = parent[at]) route.push_back(window.point(at));
            reset_route(state);
            state.goal = window.point(destination);
            state.path.assign(route.rbegin(), route.rend());
            return;
        }
        return;
    }
    const auto budget = options_.max_expanded ? std::min<std::uint64_t>(8192, options_.max_expanded) : 8192;
    for (auto& state : units_) {
        if (!state.goal || !state.target) continue;
        const auto& unit = state.unit;
        const auto start = grid.id(unit.position), goal = grid.id(*state.goal), target = grid.id(*state.target);
        if (start == goal) continue;
        const auto graph = movement_graph(state);
        // A settled unit may close access to the original slot for a wide follower.
        // Keep the search near the formation and reuse A* expansions for reachability.
        const auto radius = grid.estimate(goal, target) + 20 * unit_side(unit);
        using Candidate = std::tuple<Cost, Cost, Cell>;
        Candidate best{infinite_cost, infinite_cost, no_cell};
        const auto query = [&](Cell destination, const std::function<void(const Event&)>& observe = {}) {
            return measured(state, tick_, options_.profile_timeline, "search / formation recovery", [&] {
                return search(graph, unit.position, grid.point(destination), {Algorithm::astar, budget, observe});
            });
        };
        Cell preferred = goal;
        if (!graph.open(preferred)) {
            Candidate nearest{infinite_cost, infinite_cost, no_cell};
            const auto slot = *state.goal;
            const int extent = 4 * unit_side(unit);
            for (int y = std::max(0, slot.y - extent); y <= std::min(grid.height() - 1, slot.y + extent); ++y) {
                for (int x = std::max(0, slot.x - extent); x <= std::min(grid.width() - 1, slot.x + extent); ++x) {
                    const auto cell = grid.id({x, y});
                    const auto distance = grid.estimate(cell, target);
                    const Candidate candidate{distance, grid.estimate(cell, start), cell};
                    if (cell != start && distance <= radius && candidate < nearest && graph.open(cell)) nearest = candidate;
                }
            }
            preferred = std::get<2>(nearest);
        }
        SearchResult route;
        if (preferred != no_cell) {
            route = query(preferred, [&](const Event& event) {
                if (event.type != EventType::expand || event.cell == start) return;
                const auto distance = grid.estimate(event.cell, target);
                if (distance <= radius) best = std::min(best, Candidate{distance, event.cost, event.cell});
            });
        }
        if (route.status != SearchStatus::found) {
            const auto here = grid.estimate(start, target);
            if (here < grid.estimate(goal, target) && here <= std::get<0>(best)) {
                // The unit is already at a better slot than its blocked assignment.
                state.goal = unit.position;
                repairs_.erase(state.unit.id);
                state.path.clear();
                state.waypoints.clear();
                state.next_waypoint = 0;
                continue;
            }
            if (std::get<2>(best) != no_cell) route = query(std::get<2>(best));
        }
        if (route.status != SearchStatus::found || route.path.size() < 2) continue;
        // Recover one unit at a time, keeping the other units' live collision profiles.
        state.goal = route.path.back();
        repairs_.erase(state.unit.id);
        state.path.assign(route.path.begin() + 1, route.path.end());
        state.waypoints.clear();
        state.next_waypoint = 0;
        return;
    }
}

void Squad::prefetch_segment(UnitState& state, const Graph& terrain) {
    if (state.path.empty() || state.path.size() > 2 || state.next_waypoint >= state.waypoints.size()) return;
    auto segment = next_segment(state, state.path.back(), terrain, true);
    if (segment.status != SearchStatus::found) return;
    state.path.insert(state.path.end(), segment.path.begin() + 1, segment.path.end());
}

void Squad::step() { step({}); }

void Squad::step(const std::function<void(unsigned)>& on_substep) {
    ++tick_;
    repair_work_ = repair_work_per_tick;
    shortcut_checks_ = detail::portal_ray_budget;
    shortcut_expansions_ = detail::portal_expansion_budget;
    shortcut_searches_ = detail::portal_searches_per_tick;
    abstract_repair_used_ = false;
    if (command_revision_ != map_.revision()) {
        prepare_navigation();
        reservations_.clear();
        passage_waiters_.clear();
        std::vector<std::int32_t> active;
        for (const auto& state : units_) if (state.target) active.push_back(state.unit.id);
        schedule_plan(active);
    }
    if (!pending_plans_.empty()) {
        // Front units start first. The remaining units plan on subsequent ticks.
        const auto end = pending_plans_.begin() + std::min<std::size_t>(2, pending_plans_.size());
        const std::vector<std::int32_t> batch(pending_plans_.begin(), end);
        pending_plans_.erase(pending_plans_.begin(), end);
        plan(batch);
    }
    const auto& grid = map_.grid();
    for (auto it = passage_waiters_.begin(); it != passage_waiters_.end();) {
        auto& waiters = it->second;
        for (auto waiting = waiters.begin(); waiting != waiters.end();) {
            if (tick_ - waiting->second.last_seen > 2) waiting = waiters.erase(waiting);
            else ++waiting;
        }
        if (waiters.empty()) it = passage_waiters_.erase(it);
        else ++it;
    }
    for (auto it = reservations_.begin(); it != reservations_.end();) {
        const auto& lease = it->second;
        const auto owner = std::find_if(units_.begin(), units_.end(), [&](const auto& state) { return state.unit.id == lease.owner; });
        const auto cleared = [&] {
            const auto p = owner->unit.position;
            return (p.x - lease.exit.x) * (lease.exit.x - lease.entrance.x) +
                   (p.y - lease.exit.y) * (lease.exit.y - lease.entrance.y) >= unit_side(owner->unit);
        };
        if (tick_ >= lease.expires || owner == units_.end() || !owner->goal ||
            grid.id(owner->unit.position) == grid.id(*owner->goal) || cleared()) it = reservations_.erase(it);
        else ++it;
    }
    unsigned phases = 1;
    for (const auto& state : units_) {
        if (state.unit.move_speed > 1 && state.goal && !detail::same_position(state.unit.position, *state.goal))
            phases |= movement_phases[state.unit.move_speed];
    }
    const bool coordinated = options_.movement >= RtsMovement::pibt;
    bool moved = false, prefetched = false;
    for (unsigned phase = 0; phases; ++phase) {
        const unsigned bit = 1u << phase;
        if (!(phases & bit)) continue;
        if (phase && on_substep) on_substep(phase);
        moved |= coordinated ? coordinated_step(phase, prefetched) : sequential_step(phase, prefetched);
        phases &= ~bit;
    }
    if (options_.shared_unit_occupancy || coordinated) {
        if (moved) idle_steps_ = 0;
        else if (idle_steps_ < 4 && !has_pending_work() && ++idle_steps_ == 4) recover_formation();
    }
}

bool Squad::sequential_step(unsigned phase, bool& prefetched) {
    const auto& grid = map_.grid();
    bool moved = false;
    std::vector<Point> previous;
    const bool pushing = options_.movement == RtsMovement::sc2_push;
    if (options_.shared_unit_occupancy || pushing) {
        previous.reserve(units_.size());
        for (auto& state : units_) {
            previous.push_back(state.unit.position);
            state.pushed_by.reset();
        }
    }
    for (std::size_t i = 0; i < units_.size(); ++i) {
        const auto index = options_.incremental_hierarchy || options_.shared_unit_occupancy ? (i + tick_) % units_.size() : i;
        auto& state = units_[index];
        auto& unit = state.unit;
        if (!movement_due(state, tick_, phase) || state.pushed_by || !state.goal ||
            grid.id(unit.position) == grid.id(*state.goal)) continue;
        const auto graph = measured(state, tick_, options_.profile_timeline, "RtsMap::occupancy_view", [&] {
            return movement_graph(state);
        });
        const auto* terrain = hierarchical() ? &static_graph(unit) : nullptr;
        bool refined_segment = state.path.empty() && state.next_waypoint < state.waypoints.size();
        if (refined_segment) {
            refine(state, pushing ? *terrain : graph);
        }
        if (hierarchical() && !state.path.empty() && grid.id(state.path.front()) == grid.id(unit.position)) {
            state.path.erase(state.path.begin());
            continue;
        }
        const bool blocked_step = state.path.empty() || !measured(state, tick_, options_.profile_timeline, "RtsMap::can_step", [&] {
            return permits(graph, unit.position, state.path.front());
        });
        const bool reserves = options_.avoidance == RtsAvoidance::adaptive || options_.avoidance == RtsAvoidance::reserve;
        if (terrain && reserves && !measured(state, tick_, options_.profile_timeline, "movement / passage reservation", [&] {
            return reserve_passage(state, *terrain);
        })) continue;
        if (blocked_step) {
            if (pushing && !state.path.empty() && measured(state, tick_, options_.profile_timeline, "movement / push", [&] {
                return try_push(index, previous);
            })) {
                moved = true;
                continue;
            }
            if (terrain) {
                refined_segment = true;
                repair_segment(state, graph, *terrain);
                if (state.path.empty() || !permits(graph, unit.position, state.path.front())) continue;
            } else if (grid.size() >= large_repair_map) {
                repair_grid_path(state, graph);
                if (state.path.empty() || !permits(graph, unit.position, state.path.front())) continue;
            } else {
                if (phase) continue;
                state.waypoints.clear();
                state.next_waypoint = 0;
                auto route = measured(state, tick_, options_.profile_timeline, algorithm_name(options_.algorithm), [&] {
                        return rts_route(graph, unit.position, *state.goal, options_);
                    });
                state.path.clear();
                if (!route.path.empty()) state.path.assign(route.path.begin() + 1, route.path.end());
            }
        }
        if (!state.path.empty()) {
            bool clear = true;
            for (std::size_t j = 0; j < previous.size(); ++j) {
                if (j != index && occupancy_group(unit.layer) == occupancy_group(units_[j].unit.layer) &&
                    swept_overlap(unit, state.path.front(), units_[j].unit, previous[j])) {
                    clear = false;
                    break;
                }
            }
            if (!clear) continue;
            mark_occupancy(unit, false);
            unit.position = state.path.front();
            state.next_move_tick = tick_ + unit.move_interval;
            mark_occupancy(unit, true);
            repairs_.erase(unit.id);
            state.path.erase(state.path.begin());
            moved = true;
            if (terrain && options_.incremental_hierarchy && !refined_segment && !prefetched &&
                !state.path.empty() && state.path.size() <= 2 && state.next_waypoint < state.waypoints.size()) {
                prefetch_segment(state, *terrain);
                prefetched = true;
            }
        }
    }
    return moved;
}

void Squad::clear_profile_timeline() noexcept {
    for (auto& state : units_) state.profile_timeline.clear();
}

std::uint64_t Squad::state_hash() const noexcept {
    StateHash hash;
    hash.add(map_.state_hash()); hash.add(tick_); hash.add(command_revision_);
    hash.add(idle_steps_); hash.add(static_cast<unsigned>(options_.algorithm));
    hash.add(static_cast<unsigned>(options_.movement)); hash.add(options_.max_expanded);
    hash.add(static_cast<unsigned>(options_.avoidance));
    if (options_.space != RtsSpace::automatic) hash.add(static_cast<unsigned>(options_.space));
    hash.add(options_.incremental_hierarchy); hash.add(options_.shared_unit_occupancy);
    const auto& h = options_.hierarchy;
    hash.add(h.sector_size); hash.add(static_cast<unsigned>(h.hpa_portals)); hash.add(h.hpa_wide_entrance);
    hash.add(h.hpa_portal_stride); hash.add(static_cast<unsigned>(h.mma_representative)); hash.add(static_cast<unsigned>(h.mma_crossing));
    const auto cell = [&](Point p) { return map_.grid().id(p); };
    for (const auto& state : units_) {
        const auto& unit = state.unit;
        hash.add(unit.id); hash.add(cell(unit.position)); hash.add(static_cast<unsigned>(unit.layer));
        hash.add(unit.radius); hash.add(unit.footprint_side);
        hash.add(unit.move_interval); hash.add(state.next_move_tick);
        hash.add(unit.move_speed);
        hash.add(state.goal ? cell(*state.goal) : no_cell);
        hash.add(state.target ? cell(*state.target) : no_cell);
        hash.add(state.next_waypoint); hash.add(state.segment_blocked); hash.add(state.direct_segments);
        hash.add(state.target_redirected);
        hash.add(state.pushed_by.has_value()); hash.add(state.pushed_by.value_or(0));
        hash.add(state.waypoints.size());
        for (auto p : state.waypoints) hash.add(cell(p));
        hash.add(state.path.size());
        for (auto p : state.path) hash.add(cell(p));
    }
    hash.add(pending_plans_.size());
    for (const auto id : pending_plans_) hash.add(id);
    for (const auto& [id, repair] : repairs_) {
        hash.add(id); hash.add(repair.blocked_since); hash.add(repair.next_attempt); hash.add(repair.nearby_occupancy);
        hash.add(repair.next_candidate);
    }
    for (const auto& [key, lease] : reservations_) {
        const auto [layer, a, b] = key;
        hash.add(layer); hash.add(a); hash.add(b); hash.add(lease.owner); hash.add(lease.expires);
        hash.add(cell(lease.entrance)); hash.add(cell(lease.exit));
    }
    for (const auto& [key, waiters] : passage_waiters_) {
        const auto [layer, a, b] = key;
        hash.add(layer); hash.add(a); hash.add(b); hash.add(waiters.size());
        for (const auto& [id, wait] : waiters) { hash.add(id); hash.add(wait.since); hash.add(wait.last_seen); }
    }
    return hash.value;
}

} // namespace pathlab
