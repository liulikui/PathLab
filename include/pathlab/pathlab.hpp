#pragma once
#include "pathlab/memory.hpp"
#include "pathlab/version.h"

#include <array>
#include <cstdint>
#include <functional>
#include <list>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

namespace pathlab {
// Version and source revision of the linked library. Both have static lifetime.
const char* version() noexcept;
const char* commit_sha() noexcept;
namespace detail { class JumpSearch; class TerrainGraph; }

using Cell = std::int32_t;
using Cost = std::uint32_t;
inline constexpr Cell no_cell = -1;
inline constexpr Cost infinite_cost = UINT32_MAX;

struct Point {
    int x = 0, y = 0, z = 0;
};

struct Edge {
    Cell cell;
    Cost cost;
};

struct Edges {
    std::array<Edge, 26> values{};
    int count = 0;
    void add(Cell cell, Cost cost) { values[count++] = {cell, cost}; }
    const Edge* begin() const { return values.data(); }
    const Edge* end() const { return values.data() + count; }
};

class Graph {
public:
    virtual ~Graph() = default;
    virtual Cell size() const noexcept = 0;
    virtual Cell id(Point point) const noexcept = 0;
    virtual Point point(Cell cell) const noexcept = 0;
    virtual bool open(Cell cell) const noexcept = 0;
    virtual Edges neighbors(Cell cell) const noexcept = 0;
    Cost estimate(Cell from, Cell to) const noexcept;
};

class Grid final : public Graph {
public:
    Grid(int width, int height, int depth = 1);
    int width() const noexcept { return width_; }
    int height() const noexcept { return height_; }
    int depth() const noexcept { return depth_; }
    Cell size() const noexcept override { return blocked_.empty() ? 0 : cell_count_; }
    Cell id(Point point) const noexcept override;
    Point point(Cell cell) const noexcept override;
    bool open(Cell cell) const noexcept override;
    void set_blocked(Point point, bool blocked = true);
    Grid with_clearance(int radius) const;
    Grid with_footprint(int side) const;
    Cell neighbor(Cell cell, int dx, int dy, int dz = 0) const noexcept;
    Edges neighbors(Cell cell) const noexcept override;

private:
    friend class detail::JumpSearch;
    std::pair<Cell, std::uint32_t> jump_ray(Cell from, int dx, int dy, Cell goal) const noexcept;
    int width_, height_, depth_;
    Cell cell_count_ = 0;
    bool blocked(Cell cell) const noexcept { return (blocked_[cell >> 6] >> (cell & 63)) & 1u; }
    detail::Buffer<std::uint64_t, MemoryKind::grid> blocked_;
    detail::Buffer<std::uint64_t, MemoryKind::grid> rows_, columns_;
};

enum class Algorithm { astar, dijkstra, jps, flow, theta, jps_plus, lpa, dstar_lite, cpd, contraction, subgoal };
enum class SearchStatus { unreachable, found, budget_exhausted };
enum class EventType { discover, expand, scan, jump, abstract_discover, abstract_expand, refine };

struct Event {
    EventType type;
    Cell cell;
    Cell parent = no_cell;
    Cost cost = infinite_cost;
};

struct SearchOptions {
    Algorithm algorithm = Algorithm::astar;
    std::uint64_t max_expanded = 0;
    std::function<void(const Event&)> on_event;
    bool trace_scans = true;
};

struct SearchStats {
    std::uint64_t expanded = 0, scanned = 0, jumps = 0;
    std::uint64_t abstract_expanded = 0, refined = 0;
};

struct SearchResult {
    SearchStatus status = SearchStatus::unreachable;
    Cost cost = infinite_cost;
    std::vector<Point> path;
    SearchStats stats;
    // Populated for completed flow queries. Entries index the graph by cell ID.
    detail::Buffer<Cost, MemoryKind::flow> distances;
    detail::Buffer<Cell, MemoryKind::flow> next;
};

SearchResult search(const Graph& graph, Point start, Point goal, const SearchOptions& options = {});

// Owns a static 2D snapshot. Reuse for multiple queries on the same footprint grid.
class JpsPlus {
public:
    explicit JpsPlus(const Grid& grid);
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    friend class detail::JumpSearch;
    Grid grid_;
    std::array<detail::Buffer<std::int16_t, MemoryKind::hierarchy>, 9> rays_;
};

// Retains search state across cell edits. LPA* has a fixed source. D* Lite
// has a fixed destination and moves its current source with move_start().
class IncrementalGridSearch {
public:
    IncrementalGridSearch(const Grid& grid, Point start, Point goal, Algorithm algorithm);
    ~IncrementalGridSearch();
    IncrementalGridSearch(IncrementalGridSearch&&) noexcept;
    IncrementalGridSearch& operator=(IncrementalGridSearch&&) noexcept;
    void set_blocked(Point point, bool blocked);
    void move_start(Point point);
    SearchResult find(const SearchOptions& options = {});
private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// Compressed first-move rows for a static grid. Rows are built on demand
// with a bounded cache. prepare(goal) moves that work outside find().
class CompressedPathDatabase {
public:
    explicit CompressedPathDatabase(const Grid& grid, std::size_t cached_goals = 4);
    ~CompressedPathDatabase();
    CompressedPathDatabase(CompressedPathDatabase&&) noexcept;
    CompressedPathDatabase& operator=(CompressedPathDatabase&&) noexcept;
    void prepare(Point goal);
    SearchResult find(Point start, Point goal, const SearchOptions& options = {});
private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// Exact bidirectional upward queries on a preprocessed, uniform 2D grid.
class ContractionHierarchy {
public:
    explicit ContractionHierarchy(const Grid& grid, std::size_t max_shortcuts = 1000000);
    ~ContractionHierarchy();
    ContractionHierarchy(ContractionHierarchy&&) noexcept;
    ContractionHierarchy& operator=(ContractionHierarchy&&) noexcept;
    std::size_t shortcut_count() const noexcept;
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;
private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// Exact corner subgoal graph. Its preprocessing visit budget bounds dense maps.
class SubgoalGraph {
public:
    explicit SubgoalGraph(const Grid& grid, std::uint64_t build_budget = 30000000);
    ~SubgoalGraph();
    SubgoalGraph(SubgoalGraph&&) noexcept;
    SubgoalGraph& operator=(SubgoalGraph&&) noexcept;
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;
private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

enum class MultiAgentAlgorithm { pibt, lacam, reservation };
struct MultiAgentRequest {
    Point start, goal;
    int footprint_side = 1;
};
struct MultiAgentOptions {
    MultiAgentAlgorithm algorithm = MultiAgentAlgorithm::pibt;
    std::uint64_t max_iterations = 4096, max_assignments = 262144;
};
struct MultiAgentResult {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<std::vector<Point>> frames; // One position per agent per tick, including the initial frame.
    std::uint64_t iterations = 0, assignments = 0;
};

// Bounded MAPF on a static 2D grid, with simultaneous one-cell movement.
MultiAgentResult plan_agents(const Grid& grid, const std::vector<MultiAgentRequest>& requests,
                             const MultiAgentOptions& options = {});

struct NavigationPoint { double x, y; };
struct ContinuousRoute {
    SearchStatus status = SearchStatus::unreachable;
    double length = 0;
    std::vector<NavigationPoint> path;
    std::uint64_t expanded = 0;
};

// Interval search through a conforming mesh of convex polygons in the plane.
// Polygon boundaries and portals may be touched. Apply static clearance
// before constructing the mesh if the path is for a non-point agent.
class NavigationMesh {
public:
    NavigationMesh(const std::vector<NavigationPoint>& vertices,
                   const std::vector<std::vector<std::size_t>>& polygons);
    // With merge_rows=false, traversable runs form horizontal strips.
    static NavigationMesh from_grid(const Grid& clearance, bool merge_rows = true);
    ~NavigationMesh();
    NavigationMesh(NavigationMesh&&) noexcept;
    NavigationMesh& operator=(NavigationMesh&&) noexcept;
    std::size_t polygon_count() const noexcept;
    ContinuousRoute find(NavigationPoint start, NavigationPoint goal, std::uint64_t budget = 0,
                         const std::function<void(NavigationPoint)>& on_expand = {}) const;
private:
    struct Implementation;
    explicit NavigationMesh(std::unique_ptr<Implementation> impl);
    std::unique_ptr<Implementation> impl_;
};

enum class Abstraction { hpa, mma };
enum class HpaPortals { adaptive, midpoint, interval };
enum class MmaRepresentative { sector_center, centroid };
enum class MmaCrossing { nearest, median };

struct HierarchyOptions {
    int sector_size = 32;
    HpaPortals hpa_portals = HpaPortals::adaptive;
    int hpa_wide_entrance = 6;
    int hpa_portal_stride = 8;
    MmaRepresentative mma_representative = MmaRepresentative::sector_center;
    MmaCrossing mma_crossing = MmaCrossing::nearest;
};
struct HierarchyPlan {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<Point> waypoints;
    SearchStats stats;
};

class Hierarchy {
public:
    // Owns a snapshot. Rebuild after editing static obstacles.
    Hierarchy(const Grid& grid, Abstraction method, int sector_size = 32);
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options);
    // An optional movement graph with the same cell IDs adds terrain edge restrictions.
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options,
              std::shared_ptr<const Graph> movement);
    ~Hierarchy();
    Hierarchy(Hierarchy&&) noexcept;
    Hierarchy& operator=(Hierarchy&&) noexcept;
    std::size_t node_count() const noexcept;
    std::size_t edge_count() const noexcept;
    SearchResult find(Point start, Point goal, std::uint64_t max_abstract_expansions = 0,
                      const std::function<void(const Event&)>& on_event = {}) const;
    HierarchyPlan plan(Point start, Point goal, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;
    HierarchyPlan plan_avoiding(Point start, Point goal, std::uint64_t budget,
                               const std::function<bool(Point, Point)>& crossing_allowed) const;
    SearchResult refine(Point from, Point to) const;

private:
    friend class Squad;
    friend class AnnotatedHierarchy;
    void prepare_mma_landmarks();
    bool connected(Point from, Point to) const;
    std::optional<Point> project_reachable(Point from, Point target) const;
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// HAA*-style shared HPA portal topology annotated with per-footprint edge costs.
class AnnotatedHierarchy {
public:
    AnnotatedHierarchy(const Grid& grid, const std::vector<int>& footprints,
                       const HierarchyOptions& options = {});
    ~AnnotatedHierarchy();
    AnnotatedHierarchy(AnnotatedHierarchy&&) noexcept;
    AnnotatedHierarchy& operator=(AnnotatedHierarchy&&) noexcept;
    std::size_t node_count() const noexcept;
    std::size_t edge_count() const noexcept;
    SearchResult find(Point start, Point goal, int footprint, const SearchOptions& options = {}) const;
    HierarchyPlan plan(Point start, Point goal, int footprint, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;
private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

enum class Layer { ground, air };
struct Tile {
    std::uint8_t height = 0;
    bool ramp = false, ground = false, air = false;
};
enum class RtsAlgorithm {
    astar, dijkstra, jps, flow, hpa, mma, sc2, // sc2 is a legacy preset.
    theta, jps_plus, lpa, dstar_lite, cpd, contraction, subgoal, haa, anya, polyanya
};
enum class RtsMovement { avoid, sc2_push, pibt, lacam, reservation };
enum class RtsAvoidance { adaptive, wait, reserve, local, abstract, cooperative };
enum class RtsSpace { automatic, hpa, mma, haa };
struct RtsOptions {
    RtsAlgorithm algorithm = RtsAlgorithm::astar;
    HierarchyOptions hierarchy{};
    std::uint64_t max_expanded = 0;
    bool incremental_hierarchy = false;
    bool shared_unit_occupancy = false;
    bool profile_timeline = false;
    RtsMovement movement = RtsMovement::avoid;
    RtsAvoidance avoidance = RtsAvoidance::adaptive;
    RtsSpace space = RtsSpace::automatic;
};

class RtsMap {
public:
    RtsMap(int width, int height);
    const Grid& grid() const noexcept { return grid_; }
    std::uint64_t revision() const noexcept { return revision_; }
    std::uint64_t state_hash() const noexcept;
    Tile tile(Point point) const;
    void set_tile(Point point, Tile tile);
    void set_footprint(std::int32_t key, const std::vector<Point>& cells,
                       bool ground = true, bool air = false);
    void remove_footprint(std::int32_t key);
    std::vector<Cell> footprint_cells(Point point, int radius) const;
    std::vector<Cell> footprint_cells_side(Point point, int side) const;
    std::unique_ptr<Graph> graph(Layer layer = Layer::ground, int radius = 0,
                                 const std::vector<Cell>& occupied = {}, int footprint_side = 0) const;
    SearchResult route(Point start, Point goal, Layer layer = Layer::ground, int radius = 0,
                       const RtsOptions& options = {}) const;

private:
    struct Footprint {
        std::vector<Cell> cells;
        bool ground, air;
    };
    Grid grid_;
    std::shared_ptr<detail::Buffer<Tile, MemoryKind::terrain>> tiles_;
    std::size_t elevated_cells_ = 0;
    std::map<std::int32_t, Footprint> footprints_;
    std::uint64_t revision_ = 0;
    std::uint64_t tile_hash_ = 0;
};

struct Unit {
    std::int32_t id;
    Point position;
    Layer layer = Layer::ground;
    int radius = 0;
    int footprint_side = 0;
    int move_interval = 1; // Simulation ticks per self-propelled grid step (1-4).
    int move_speed = 1; // Self-propelled grid steps per eligible tick (1-4).
};

struct UnitState {
    Unit unit;
    std::optional<Point> goal;
    std::vector<Point> path;
    std::optional<Point> target;
    std::vector<Point> waypoints;
    std::size_t next_waypoint = 0;
    struct Profile { std::uint64_t calls = 0, elapsed_ns = 0; };
    std::map<std::string, Profile> performance;
    struct ProfileCall { std::size_t api; Profile total; };
    struct ProfileSample { std::uint64_t tick; Profile total; std::vector<ProfileCall> calls; };
    std::vector<std::string> profile_apis;
    std::vector<ProfileSample> profile_timeline;
    std::optional<std::int32_t> pushed_by;
    bool segment_blocked = false;
    bool direct_segments = false;
    bool target_redirected = false;
    std::uint64_t next_move_tick = 0;
};

class Squad {
public:
    // Row-major cells for one clearance profile. Nodes are portals (HPA/HAA)
    // or region representatives (MMA). Crossings are MMA boundary endpoints.
    struct NavigationMarkers { std::vector<Cell> nodes, crossings; };
    NavigationMarkers navigation_markers(Layer layer, int side) const;
    // The map must outlive the squad. Change it only between calls.
    Squad(const RtsMap& map, std::vector<Unit> units, const RtsOptions& options = {});
    void command(Point target);
    void command(Point target, const std::vector<std::int32_t>& selected_ids);
    // Places the anchor at target and translates the rest of the selection with it.
    // An empty result leaves the squad unchanged. Returns original or copied IDs.
    std::vector<std::int32_t> place_units(Point target, std::int32_t anchor,
                                          const std::vector<std::int32_t>& selected_ids, bool duplicate = false);
    void step();
    // Reports intermediate positions for multi-step ticks. Times are in twelfths.
    void step(const std::function<void(unsigned)>& on_substep);
    bool set_unit_footprint(std::int32_t id, int side);
    bool set_unit_move_interval(std::int32_t id, int ticks);
    bool set_unit_move_speed(std::int32_t id, int steps);
    void set_movement_rule(RtsMovement movement);
    void set_avoidance(RtsAvoidance avoidance);
    std::uint64_t tick() const noexcept { return tick_; }
    // Hashes deterministic simulation state, excluding profiling and derived indexes.
    std::uint64_t state_hash() const noexcept;
    const std::vector<UnitState>& units() const noexcept { return units_; }
    void clear_profile_timeline() noexcept;
    bool has_pending_repairs() const noexcept;
    bool has_pending_work() const noexcept;
    // Refreshes the static indexes after a batch of map edits.
    void prepare_navigation();

private:
    const RtsMap& map_;
    std::vector<UnitState> units_;
    RtsOptions options_;
    std::size_t occupancy_group(Layer layer) const noexcept;
    const detail::TerrainGraph& static_graph(const Unit& unit) const;
    detail::TerrainGraph movement_graph(const UnitState& state) const;
    bool occupied_cell(Layer layer, Cell cell) const noexcept;
    void mark_occupancy(const Unit& unit, bool occupied);
    bool try_push(std::size_t index, const std::vector<Point>& previous);
    bool coordinated_step(unsigned phase, bool& prefetched);
    bool sequential_step(unsigned phase, bool& prefetched);
    void schedule_plan(const std::vector<std::int32_t>& selected_ids);
    void reset_route(UnitState& state);
    bool staged_planning() const noexcept;
    void plan(const std::vector<std::int32_t>& selected_ids);
    bool hierarchical() const noexcept;
    void refine(UnitState& state, const Graph& clearance);
    void repair_segment(UnitState& state, const Graph& live, const Graph& terrain);
    void repair_grid_path(UnitState& state, const Graph& live);
    std::uint32_t next_repair_stamp();
    bool cooperative_step(UnitState& state, const Graph& live, const Graph& terrain);
    bool reserve_passage(UnitState& state, const Graph& terrain);
    SearchResult segment_route(UnitState& state, Point from, Point goal, const Graph& clearance, bool prefetch = false);
    SearchResult next_segment(UnitState& state, Point from, const Graph& clearance, bool prefetch = false);
    SearchResult experimental_segment(const Unit& unit, Point from, Point goal);
    void prefetch_segment(UnitState& state, const Graph& terrain);
    void recover_formation();
    std::map<std::pair<Layer, int>, std::unique_ptr<Hierarchy>> indexes_;
    std::map<Layer, std::unique_ptr<AnnotatedHierarchy>> annotated_indexes_;
    struct SectorTools {
        Grid grid;
        std::optional<JpsPlus> jumps;
        std::optional<CompressedPathDatabase> database;
        std::optional<ContractionHierarchy> contraction;
        std::optional<SubgoalGraph> subgoals;
        std::optional<NavigationMesh> mesh;
    };
    using SectorKey = std::tuple<Layer, int, int, int>;
    std::list<std::pair<SectorKey, SectorTools>> sector_tools_;
    struct IncrementalStage {
        SectorKey key;
        Cell from, goal;
        std::uint64_t revision;
        Grid grid;
        IncrementalGridSearch search;
    };
    std::map<std::int32_t, IncrementalStage> incremental_stages_;
    std::map<std::pair<Layer, int>, std::shared_ptr<const detail::TerrainGraph>> static_graphs_;
    std::array<detail::Buffer<std::uint64_t, MemoryKind::occupancy>, 2> occupied_;
    std::vector<std::int32_t> pending_plans_;
    struct Repair {
        std::uint64_t blocked_since = 0, next_attempt = 0, nearby_occupancy = 0;
        std::size_t next_candidate = 0;
    };
    std::map<std::int32_t, Repair> repairs_;
    struct Reservation { std::int32_t owner; std::uint64_t expires; Point entrance, exit; };
    using Passage = std::tuple<std::size_t, int, int>;
    struct PassageWait { std::uint64_t since, last_seen; };
    std::map<Passage, Reservation> reservations_;
    std::map<Passage, std::map<std::int32_t, PassageWait>> passage_waiters_;
    std::uint64_t repair_work_ = 0;
    std::uint64_t shortcut_expansions_ = 0;
    unsigned shortcut_checks_ = 0, shortcut_searches_ = 0;
    detail::Buffer<std::uint32_t, MemoryKind::workspace> repair_collision_cache_;
    std::uint32_t repair_collision_stamp_ = 0;
    static constexpr int cooperative_horizon_ = 4;
    struct MotionPrediction { Unit unit; std::array<Point, cooperative_horizon_ + 1> positions; };
    detail::Buffer<MotionPrediction, MemoryKind::workspace> predicted_motion_;
    bool abstract_repair_used_ = false;
    std::uint64_t index_revision_ = 0;
    std::uint64_t tick_ = 0, command_revision_ = 0;
    unsigned idle_steps_ = 0;
};

} // namespace pathlab
