#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <set>
#include <stdexcept>
#include <tuple>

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

void check_profile(Layer layer, int radius) {
    if ((layer != Layer::ground && layer != Layer::air) || radius < 0 || radius > 8) {
        throw std::invalid_argument("Invalid movement layer or radius (0-8)");
    }
}

class TerrainGraph final : public Graph {
public:
    TerrainGraph(int width, int height, std::shared_ptr<const std::vector<Tile>> tiles,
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
        const auto p = point(id);
        if (p.x < low_ || p.y < low_ || p.x + high_ >= width_ || p.y + high_ >= height_) return false;
        for (int y = -low_; y <= high_; ++y) {
            for (int x = -low_; x <= high_; ++x) if (blocked(id + x + y * width_)) return false;
        }
        return true;
    }

    Grid centers() const {
        Grid raw(width_, height_);
        for (Cell cell = 0; cell < size(); ++cell) {
            const auto& tile = (*tiles_)[cell];
            if (layer_ == Layer::ground ? tile.ground : tile.air) raw.set_blocked(raw.point(cell));
        }
        for (const auto cell : blocked_) raw.set_blocked(raw.point(cell));
        return high_ ? raw.with_footprint(low_ + high_ + 1) : std::move(raw);
    }
    Edges neighbors(Cell cell) const noexcept override {
        Edges edges;
        if (!open(cell)) return edges;
        const auto p = point(cell);
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                if (!dx && !dy) continue;
                const auto next = id({p.x + dx, p.y + dy});
                if (!open(next)) continue;
                if (dx && dy) {
                    const auto side_x = id({p.x + dx, p.y});
                    const auto side_y = id({p.x, p.y + dy});
                    if (cardinal(cell, side_x) && cardinal(cell, side_y) &&
                        cardinal(side_x, next) && cardinal(side_y, next)) edges.add(next, 14);
                } else if (cardinal(cell, next)) edges.add(next, 10);
            }
        }
        return edges;
    }

private:
    bool blocked(Cell cell) const noexcept {
        const auto& tile = (*tiles_)[cell];
        return (layer_ == Layer::ground ? tile.ground : tile.air) ||
               std::binary_search(blocked_.begin(), blocked_.end(), cell);
    }
    bool cardinal(Cell from, Cell to) const noexcept {
        if (!open(to)) return false;
        if (flat_) return true;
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
    std::shared_ptr<const std::vector<Tile>> tiles_;
    std::vector<Cell> blocked_;
    Layer layer_;
    int low_, high_;
    bool flat_;
};

int unit_side(const Unit& unit) { return unit.footprint_side ? unit.footprint_side : 2 * unit.radius + 1; }

bool swept_overlap(const Unit& a, Point a_next, const Unit& b, Point b_start) {
    // One-cell steps give relative speeds of at most two cells per axis. With
    // integer footprint edges, contact times can only be 0, 1/2 or 1.
    const int a_low = (unit_side(a) - 1) / 2, b_low = (unit_side(b) - 1) / 2;
    const auto overlap = [&](int a_from, int a_to, int b_from, int b_to, int quarter) {
        const int offset = (4 - quarter) * (a_from - b_from) + quarter * (a_to - b_to)
                           - 4 * (a_low - b_low);
        return offset < 4 * unit_side(b) && offset > -4 * unit_side(a);
    };
    for (const int quarter : {1, 3}) {
        if (overlap(a.position.x, a_next.x, b_start.x, b.position.x, quarter) &&
            overlap(a.position.y, a_next.y, b_start.y, b.position.y, quarter)) return true;
    }
    return false;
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
    }
    return "route";
}

SearchResult rts_route(const Graph& graph, Point start, Point goal,
                       const RtsOptions& options) {
    if (options.algorithm < RtsAlgorithm::astar || options.algorithm > RtsAlgorithm::sc2) {
        throw std::invalid_argument("Unknown RTS algorithm");
    }
    if (options.algorithm == RtsAlgorithm::sc2) {
        return search(graph, start, goal, {Algorithm::astar, options.max_expanded});
    }
    if (options.algorithm == RtsAlgorithm::astar || options.algorithm == RtsAlgorithm::dijkstra ||
        options.algorithm == RtsAlgorithm::flow) {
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
    const auto centers = static_cast<const TerrainGraph&>(graph).centers();
    auto proposed = options.algorithm == RtsAlgorithm::jps ? search(centers, start, goal, {Algorithm::jps, options.max_expanded}) :
        Hierarchy(centers, options.algorithm == RtsAlgorithm::hpa ? Abstraction::hpa : Abstraction::mma,
                  options.hierarchy).find(start, goal, options.max_expanded);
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

RtsMap::RtsMap(int width, int height) : grid_(width, height), tiles_(std::make_shared<std::vector<Tile>>(grid_.size())) {}

Tile RtsMap::tile(Point p) const { return tiles_->at(grid_.id(p)); }

void RtsMap::set_tile(Point p, Tile value) {
    const auto id = grid_.id(p);
    const auto old = tiles_->at(id);
    const bool was_elevated = old.height != 0;
    if (!tiles_.unique()) tiles_ = std::make_shared<std::vector<Tile>>(*tiles_);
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
    std::sort(units.begin(), units.end(), [](const Unit& a, const Unit& b) { return a.id < b.id; });
    std::array<std::vector<Cell>, 2> occupied;
    for (const auto unit : units) {
        auto& layer_cells = occupied[occupancy_group(unit.layer)];
        const auto graph = map_.graph(unit.layer, unit.radius, layer_cells, unit_side(unit));
        if ((!units_.empty() && units_.back().unit.id == unit.id) || !graph->open(graph->id(unit.position))) {
            throw std::invalid_argument("Invalid or overlapping unit spawn");
        }
        const auto cells = map_.footprint_cells_side(unit.position, unit_side(unit));
        layer_cells.insert(layer_cells.end(), cells.begin(), cells.end());
        units_.push_back({unit, std::nullopt, {}});
    }
}

void Squad::command(Point target) {
    std::vector<std::int32_t> ids;
    for (const auto& state : units_) ids.push_back(state.unit.id);
    command(target, ids);
}

void Squad::command(Point target, const std::vector<std::int32_t>& selected_ids) {
    if (map_.grid().id(target) == no_cell) throw std::out_of_range("Target outside map");
    for (auto& state : units_) {
        if (std::find(selected_ids.begin(), selected_ids.end(), state.unit.id) != selected_ids.end()) state.target = target;
    }
    if (command_revision_ != map_.revision()) {
        std::vector<std::int32_t> active;
        for (const auto& state : units_) if (state.target) active.push_back(state.unit.id);
        plan(active);
    } else {
        plan(selected_ids);
    }
}

void Squad::plan(const std::vector<std::int32_t>& selected_ids) {
    const auto& grid = map_.grid();
    idle_steps_ = 0;
    command_revision_ = map_.revision();
    if (index_revision_ != command_revision_) {
        indexes_.clear();
        index_revision_ = command_revision_;
    }
    std::array<std::set<Cell>, 2> claimed;
    const auto selected = [&](const auto& state) {
        return state.target && std::find(selected_ids.begin(), selected_ids.end(), state.unit.id) != selected_ids.end();
    };
    for (const auto& state : units_) {
        if (selected(state)) continue;
        auto& layer_claims = claimed[occupancy_group(state.unit.layer)];
        const auto cells = map_.footprint_cells_side(state.goal.value_or(state.unit.position), unit_side(state.unit));
        layer_claims.insert(cells.begin(), cells.end());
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
        const auto target_id = grid.id(*state.target);
        const auto& unit = state.unit;
        const auto graph = measured(state, tick_, options_.profile_timeline, "RtsMap::graph", [&] {
            return map_.graph(unit.layer, unit.radius, {}, unit_side(unit));
        });
        auto& layer_claims = claimed[occupancy_group(unit.layer)];
        state.goal.reset();
        state.path.clear();
        state.waypoints.clear();
        state.next_waypoint = 0;
        state.segment_blocked = false;
        using Candidate = std::tuple<Cost, std::int64_t, Cell>;
        const Candidate none{infinite_cost, 0, no_cell};
        auto best = none;
        const auto target = grid.point(target_id);
        const auto dx = target.x - unit.position.x, dy = target.y - unit.position.y;
        const auto consider = [&](Cell cell) {
            if (!graph->open(cell)) return;
            const auto p = grid.point(cell);
            const auto forward = std::int64_t(p.x - target.x) * dx + std::int64_t(p.y - target.y) * dy;
            const Candidate candidate{grid.estimate(cell, target_id), -forward, cell};
            if (candidate >= best) return;
            const auto cells = map_.footprint_cells_side(grid.point(cell), unit_side(unit));
            if (std::none_of(cells.begin(), cells.end(), [&](Cell id) { return layer_claims.count(id) > 0; })) best = candidate;
        };
        for (int ring = 0; ring < std::max(grid.width(), grid.height()) && 10u * ring <= std::get<0>(best); ++ring) {
            for (int offset = -ring; offset <= ring; ++offset) {
                consider(grid.id({target.x + offset, target.y - ring}));
                if (ring) consider(grid.id({target.x + offset, target.y + ring}));
                if (ring && std::abs(offset) < ring) {
                    consider(grid.id({target.x - ring, target.y + offset}));
                    consider(grid.id({target.x + ring, target.y + offset}));
                }
            }
        }
        if (std::get<2>(best) == no_cell) continue;
        const bool segmented = options_.incremental_hierarchy &&
            (options_.algorithm == RtsAlgorithm::hpa || options_.algorithm == RtsAlgorithm::mma);
        auto propose = [&] {
            const auto goal = grid.point(std::get<2>(best));
            if (!segmented) return measured(state, tick_, options_.profile_timeline, algorithm_name(options_.algorithm), [&] {
                return rts_route(*graph, unit.position, goal, options_);
            });
            auto& index = indexes_[{unit.layer, unit_side(unit)}];
            if (!index) index = measured(state, tick_, options_.profile_timeline, "Hierarchy::build", [&] {
                return std::make_unique<Hierarchy>(static_cast<const TerrainGraph&>(*graph).centers(),
                    options_.algorithm == RtsAlgorithm::hpa ? Abstraction::hpa : Abstraction::mma, options_.hierarchy);
            });
            auto abstract = measured(state, tick_, options_.profile_timeline, "Hierarchy::plan", [&] {
                return index->plan(unit.position, goal, options_.max_expanded);
            });
            state.waypoints = std::move(abstract.waypoints);
            SearchResult result;
            result.status = abstract.status;
            return result;
        };
        auto route = propose();
        if (route.status == SearchStatus::unreachable) {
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
    found->unit.footprint_side = side;
    if (found->target) command(*found->target, {id});
    return true;
}

void Squad::refine(UnitState& state, const Graph& graph) {
    if (state.next_waypoint >= state.waypoints.size()) return;
    const auto& unit = state.unit;
    const auto& index = indexes_.at({unit.layer, unit_side(unit)});
    auto part = measured(state, tick_, options_.profile_timeline, "Hierarchy::refine", [&] {
        return index->refine(unit.position, state.waypoints[state.next_waypoint]);
    });
    // Guide a new segment through static terrain so a movable unit can yield
    // when we reach it. Use live occupancy when repairing a blocked segment.
    const auto terrain = options_.movement == RtsMovement::sc2_push && !state.segment_blocked ?
        map_.graph(unit.layer, unit.radius, {}, unit_side(unit)) : nullptr;
    const auto& validation = terrain ? *terrain : graph;
    bool valid = part.status == SearchStatus::found;
    for (std::size_t i = 1; valid && i < part.path.size(); ++i) {
        const auto edges = validation.neighbors(validation.id(part.path[i - 1]));
        const auto next = validation.id(part.path[i]);
        valid = std::any_of(edges.begin(), edges.end(), [next](Edge edge) { return edge.cell == next; });
    }
    if (valid) {
        state.segment_blocked = false;
        ++state.next_waypoint;
        if (part.path.size() > 1) state.path.assign(part.path.begin() + 1, part.path.end());
        return;
    }
    auto local = measured(state, tick_, options_.profile_timeline, "search / segment detour", [&] {
        return search(graph, unit.position, state.waypoints[state.next_waypoint], {Algorithm::astar, options_.max_expanded});
    });
    if (local.status == SearchStatus::found) {
        state.segment_blocked = false;
        ++state.next_waypoint;
        if (local.path.size() > 1) state.path.assign(local.path.begin() + 1, local.path.end());
        return;
    }
    // A blocked portal or region representative need not block the destination.
    // This repair consumes the same scheduled refinement turn as the failed segment.
    const auto budget = options_.max_expanded ? std::min<std::uint64_t>(8192, options_.max_expanded) : 8192;
    auto direct = measured(state, tick_, options_.profile_timeline, "search / blocked segment repair", [&] {
        return search(graph, unit.position, *state.goal, {Algorithm::astar, budget});
    });
    if (direct.status == SearchStatus::found) {
        state.path.assign(direct.path.begin() + 1, direct.path.end());
        state.waypoints.clear();
        state.next_waypoint = 0;
        state.segment_blocked = false;
    } else if (measured(state, tick_, options_.profile_timeline, "search / segment connectivity", [&] {
        const auto terrain = map_.graph(unit.layer, unit.radius, {}, unit_side(unit));
        return search(*terrain, unit.position, state.waypoints[state.next_waypoint], {Algorithm::astar, budget});
    }).status == SearchStatus::unreachable) {
        state.waypoints.clear();
        state.next_waypoint = 0;
    }
}

void Squad::set_movement_rule(RtsMovement movement) {
    if (movement != RtsMovement::avoid && movement != RtsMovement::sc2_push) {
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
    if (!active.empty()) plan(active);
}

std::unique_ptr<Graph> Squad::movement_graph(const UnitState& state, const UnitState* yielding) const {
    const auto& unit = state.unit;
    std::vector<Cell> occupied;
    for (const auto& other : units_) {
        if (&other == &state || &other == yielding ||
            occupancy_group(other.unit.layer) != occupancy_group(unit.layer)) continue;
        const auto cells = map_.footprint_cells_side(other.unit.position, unit_side(other.unit));
        occupied.insert(occupied.end(), cells.begin(), cells.end());
    }
    return map_.graph(unit.layer, unit.radius, occupied, unit_side(unit));
}

bool Squad::try_push(std::size_t index, const std::vector<Point>& previous) {
    auto& mover = units_[index];
    const auto& unit = mover.unit;
    const Point next = mover.path.front();
    const auto& grid = map_.grid();
    std::size_t blocker_index = units_.size();
    for (std::size_t i = 0; i < units_.size(); ++i) {
        const auto& other = units_[i];
        if (i == index || occupancy_group(other.unit.layer) != occupancy_group(unit.layer) ||
            !swept_overlap(unit, next, other.unit, previous[i])) continue;
        if (blocker_index != units_.size()) return false;
        blocker_index = i;
    }
    if (blocker_index == units_.size()) return false;
    auto& blocker = units_[blocker_index];
    const int mass = unit_side(unit) * unit_side(unit);
    const int resistance = unit_side(blocker.unit) * unit_side(blocker.unit);
    const bool idle = !blocker.goal || grid.id(*blocker.goal) == grid.id(blocker.unit.position);
    if (blocker.unit.layer != unit.layer || blocker.pushed_by ||
        grid.id(blocker.unit.position) != grid.id(previous[blocker_index]) ||
        (mass <= resistance && !(mass == resistance && resistance <= 4 && idle))) return false;

    const auto mover_graph = movement_graph(mover, &blocker);
    const auto edges = mover_graph->neighbors(grid.id(unit.position));
    if (std::none_of(edges.begin(), edges.end(), [&](Edge edge) { return edge.cell == grid.id(next); })) return false;
    const auto yield_graph = movement_graph(blocker, &mover);
    const auto lateral = [&](Point point) {
        const int center_offset = (unit_side(blocker.unit) % 2 == 0) - (unit_side(unit) % 2 == 0);
        const int dx = 2 * (point.x - unit.position.x) + center_offset;
        const int dy = 2 * (point.y - unit.position.y) + center_offset;
        return std::abs((next.x - unit.position.x) * dy - (next.y - unit.position.y) * dx);
    };
    const auto old = blocker.unit.position;
    const auto candidates = yield_graph->neighbors(grid.id(old));
    std::optional<std::tuple<int, Cost, Cell>> best;
    for (const auto edge : candidates) {
        const auto destination = grid.point(edge.cell);
        auto shifted = blocker.unit;
        shifted.position = destination;
        bool clear = true;
        for (std::size_t j = 0; j < units_.size(); ++j) {
            if (j == index || j == blocker_index ||
                occupancy_group(units_[j].unit.layer) != occupancy_group(blocker.unit.layer)) continue;
            if (swept_overlap(blocker.unit, destination, units_[j].unit, previous[j])) {
                clear = false;
                break;
            }
        }
        if (!clear) continue;
        const bool advance = !swept_overlap(unit, next, shifted, old);
        const bool aside = lateral(destination) > lateral(old);
        if (!advance && (!aside || swept_overlap(unit, unit.position, shifted, old))) continue;
        const auto candidate = std::make_tuple(aside ? (advance ? 0 : 1) : 2, edge.cost, edge.cell);
        if (!best || candidate < *best) best = candidate;
    }
    if (!best) return false;
    measured(blocker, tick_, options_.profile_timeline, "movement / yield", [&] {
        blocker.unit.position = grid.point(std::get<2>(*best));
        blocker.pushed_by = unit.id;
        blocker.path.clear();
        return true;
    });
    if (std::get<0>(*best) != 1) {
        mover.unit.position = next;
        mover.path.erase(mover.path.begin());
    }
    return true;
}

void Squad::recover_formation() {
    const auto& grid = map_.grid();
    const auto budget = options_.max_expanded ? std::min<std::uint64_t>(8192, options_.max_expanded) : 8192;
    for (auto& state : units_) {
        if (!state.goal || !state.target) continue;
        const auto& unit = state.unit;
        const auto start = grid.id(unit.position), goal = grid.id(*state.goal), target = grid.id(*state.target);
        if (start == goal) continue;
        const auto graph = measured(state, tick_, options_.profile_timeline, "RtsMap::graph", [&] {
            return movement_graph(state);
        });
        // A settled unit may close access to the original slot for a wide follower.
        // Keep the search near the formation and reuse A* expansions for reachability.
        const auto radius = grid.estimate(goal, target) + 20 * unit_side(unit);
        using Candidate = std::tuple<Cost, Cost, Cell>;
        Candidate best{infinite_cost, infinite_cost, no_cell};
        const auto query = [&](Cell destination, const std::function<void(const Event&)>& observe = {}) {
            return measured(state, tick_, options_.profile_timeline, "search / formation recovery", [&] {
                return search(*graph, unit.position, grid.point(destination), {Algorithm::astar, budget, observe});
            });
        };
        Cell preferred = goal;
        if (!graph->open(preferred)) {
            Candidate nearest{infinite_cost, infinite_cost, no_cell};
            const auto slot = *state.goal;
            const int extent = 4 * unit_side(unit);
            for (int y = std::max(0, slot.y - extent); y <= std::min(grid.height() - 1, slot.y + extent); ++y) {
                for (int x = std::max(0, slot.x - extent); x <= std::min(grid.width() - 1, slot.x + extent); ++x) {
                    const auto cell = grid.id({x, y});
                    const auto distance = grid.estimate(cell, target);
                    const Candidate candidate{distance, grid.estimate(cell, start), cell};
                    if (cell != start && distance <= radius && candidate < nearest && graph->open(cell)) nearest = candidate;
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
        state.path.assign(route.path.begin() + 1, route.path.end());
        state.waypoints.clear();
        state.next_waypoint = 0;
        return;
    }
}

void Squad::prefetch_segment() {
    for (std::size_t i = 0; i < units_.size(); ++i) {
        auto& state = units_[(i + tick_) % units_.size()];
        if (state.path.empty() || state.path.size() > 2 || state.next_waypoint >= state.waypoints.size()) continue;
        const auto& unit = state.unit;
        const auto& index = indexes_.at({unit.layer, unit_side(unit)});
        auto segment = measured(state, tick_, options_.profile_timeline, "Hierarchy::prefetch", [&] {
            return index->refine(state.path.back(), state.waypoints[state.next_waypoint]);
        });
        if (segment.status != SearchStatus::found) return;
        const auto terrain = map_.graph(unit.layer, unit.radius, {}, unit_side(unit));
        for (std::size_t j = 1; j < segment.path.size(); ++j) {
            const auto next = terrain->id(segment.path[j]);
            const auto edges = terrain->neighbors(terrain->id(segment.path[j - 1]));
            if (std::none_of(edges.begin(), edges.end(), [next](Edge edge) { return edge.cell == next; })) return;
        }
        state.path.insert(state.path.end(), segment.path.begin() + 1, segment.path.end());
        ++state.next_waypoint;
        return;
    }
}

void Squad::step() {
    ++tick_;
    if (command_revision_ != map_.revision()) {
        std::vector<std::int32_t> active;
        for (const auto& state : units_) if (state.target) active.push_back(state.unit.id);
        plan(active);
    }
    const auto& grid = map_.grid();
    bool segment_spent = false;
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
        if (state.pushed_by || !state.goal || grid.id(unit.position) == grid.id(*state.goal)) continue;
        const auto graph = measured(state, tick_, options_.profile_timeline, "RtsMap::graph", [&] {
            return movement_graph(state);
        });
        if (state.path.empty() && state.next_waypoint < state.waypoints.size()) {
            if (segment_spent) continue;
            segment_spent = true;
            refine(state, *graph);
        }
        const auto edges = measured(state, tick_, options_.profile_timeline, "Graph::neighbors", [&] {
            return graph->neighbors(graph->id(unit.position));
        });
        const bool blocked_step = state.path.empty() || std::none_of(edges.begin(), edges.end(), [&](Edge edge) {
            return edge.cell == graph->id(state.path.front());
        });
        if (blocked_step) {
            if (pushing && !state.path.empty() && measured(state, tick_, options_.profile_timeline, "movement / push", [&] {
                return try_push(index, previous);
            })) {
                moved = true;
                continue;
            }
            if (state.path.empty() && state.next_waypoint < state.waypoints.size()) continue;
            if (!state.path.empty() && !state.waypoints.empty() && state.next_waypoint > 0) {
                --state.next_waypoint;
                state.path.clear();
                state.segment_blocked = true;
                continue;
            }
            state.waypoints.clear();
            state.next_waypoint = 0;
            auto route = options_.incremental_hierarchy &&
                (options_.algorithm == RtsAlgorithm::hpa || options_.algorithm == RtsAlgorithm::mma) ?
                measured(state, tick_, options_.profile_timeline, "search / A* fallback", [&] {
                    return search(*graph, unit.position, *state.goal, {Algorithm::astar, options_.max_expanded});
                }) : measured(state, tick_, options_.profile_timeline, algorithm_name(options_.algorithm), [&] {
                    return rts_route(*graph, unit.position, *state.goal, options_);
                });
            state.path.clear();
            if (!route.path.empty()) state.path.assign(route.path.begin() + 1, route.path.end());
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
            unit.position = state.path.front();
            state.path.erase(state.path.begin());
            moved = true;
        }
    }
    if (options_.incremental_hierarchy && !segment_spent) prefetch_segment();
    if (options_.shared_unit_occupancy) {
        if (moved) idle_steps_ = 0;
        else if (idle_steps_ < 4 && ++idle_steps_ == 4) recover_formation();
    }
}

void Squad::clear_profile_timeline() noexcept {
    for (auto& state : units_) state.profile_timeline.clear();
}

std::uint64_t Squad::state_hash() const noexcept {
    StateHash hash;
    hash.add(map_.state_hash()); hash.add(tick_); hash.add(command_revision_);
    hash.add(idle_steps_); hash.add(static_cast<unsigned>(options_.algorithm));
    hash.add(static_cast<unsigned>(options_.movement)); hash.add(options_.max_expanded);
    hash.add(options_.incremental_hierarchy); hash.add(options_.shared_unit_occupancy);
    const auto& h = options_.hierarchy;
    hash.add(h.sector_size); hash.add(static_cast<unsigned>(h.hpa_portals)); hash.add(h.hpa_wide_entrance);
    hash.add(h.hpa_portal_stride); hash.add(static_cast<unsigned>(h.mma_representative)); hash.add(static_cast<unsigned>(h.mma_crossing));
    const auto cell = [&](Point p) { return map_.grid().id(p); };
    for (const auto& state : units_) {
        const auto& unit = state.unit;
        hash.add(unit.id); hash.add(cell(unit.position)); hash.add(static_cast<unsigned>(unit.layer));
        hash.add(unit.radius); hash.add(unit.footprint_side);
        hash.add(state.goal ? cell(*state.goal) : no_cell);
        hash.add(state.target ? cell(*state.target) : no_cell);
        hash.add(state.next_waypoint); hash.add(state.segment_blocked);
        hash.add(state.pushed_by.has_value()); hash.add(state.pushed_by.value_or(0));
        hash.add(state.waypoints.size());
        for (auto p : state.waypoints) hash.add(cell(p));
        hash.add(state.path.size());
        for (auto p : state.path) hash.add(cell(p));
    }
    return hash.value;
}

} // namespace pathlab
