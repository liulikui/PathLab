// Copyright (c) 2026 liulikui. All rights reserved.
// Author: liulikui (original author and maintainer of PathLab)
//
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pathlab.hpp
 * @brief PathLab C++17 interface: discrete grids, preprocessing indexes,
 *        multi-agent planning, navigation meshes and the RTS simulation.
 *
 * Two-dimensional grid points use Point{x, y, 0}. After a query returns,
 * check its status first: an exhausted budget and a confirmed unreachable
 * region are distinct outcomes. Constructors and entry points may throw
 * standard library exceptions (std::invalid_argument, std::length_error,
 * std::bad_alloc, etc.) when arguments are invalid or a preprocessing
 * resource limit is exceeded.
 *
 * Handles and index objects follow RAII: copying is disabled where noted;
 * ownership is moved through move construction/assignment. Pointers and
 * references passed to methods must remain valid for the call duration
 * unless the class explicitly shares ownership (for example RtsMap passed
 * to a Squad).
 */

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

/**
 * @brief Version string of the linked library, with static lifetime.
 *
 * The compile-time version is PATHLAB_VERSION_STRING.
 *
 * @return NUL-terminated version string; never NULL.
 */
const char* version() noexcept;

/**
 * @brief Git SHA of the linked build, or "unknown" when unavailable.
 *
 * The returned string has static lifetime.
 *
 * @return NUL-terminated commit SHA, or "unknown"; never NULL.
 */
const char* commit_sha() noexcept;

namespace detail {
class JumpSearch;
class TerrainGraph;
}

// ── Graphs and discrete coordinates ──

/**
 * @brief Cell index type used across the discrete graph interfaces.
 */
using Cell = std::int32_t;

/**
 * @brief Non-negative edge / path cost type.
 */
using Cost = std::uint32_t;

/**
 * @brief Sentinel meaning "no valid cell index".
 */
inline constexpr Cell no_cell = -1;

/**
 * @brief Sentinel meaning "no finite cost available".
 */
inline constexpr Cost infinite_cost = UINT32_MAX;

/**
 * @brief A discrete cell coordinate. For two-dimensional maps z stays 0.
 *
 * Fields: x = zero-based column; y = zero-based row; z = zero-based layer
 * (0 on two-dimensional maps). All three default to 0.
 */
struct Point {
    int x = 0, y = 0, z = 0;
};

/**
 * @brief One directed edge from a cell to a neighboring cell.
 *
 * Fields: cell = neighbor cell index; cost = non-negative edge cost.
 */
struct Edge {
    Cell cell;
    Cost cost;
};

/**
 * @brief Small fixed-capacity adjacency list.
 *
 * A cell has at most 26 neighbors. @p add must not be called once count
 * reaches values.size(). The structure can be used directly in a
 * range-for loop.
 *
 * Fields: values = fixed array of neighbors; count = number of valid
 * entries in values.
 */
struct Edges {
    std::array<Edge, 26> values{};
    int count = 0;
    /**
     * @brief Append one neighbor edge.
     * @param cell Neighbor cell index.
     * @param cost Non-negative edge cost.
     */
    void add(Cell cell, Cost cost) { values[count++] = {cell, cost}; }
    const Edge* begin() const { return values.data(); }
    const Edge* end() const { return values.data() + count; }
};

/**
 * @brief Abstract discrete graph interface.
 *
 * Valid cell indices are in [0, size()). neighbors() returns the directed
 * edges reachable from a cell together with their non-negative costs.
 */
class Graph {
public:
    virtual ~Graph() = default;

    /** @return Total number of cells in the graph. */
    virtual Cell size() const noexcept = 0;

    /**
     * @return Row-major index of a coordinate, or no_cell if out of range.
     */
    virtual Cell id(Point point) const noexcept = 0;

    /** @return Coordinate of a valid cell index. */
    virtual Point point(Cell cell) const noexcept = 0;

    /** @return Whether the cell is passable. */
    virtual bool open(Cell cell) const noexcept = 0;

    /** @return Directed outgoing edges of the cell. */
    virtual Edges neighbors(Cell cell) const noexcept = 0;

    /**
     * @brief Heuristic estimate of the obstacle-free distance between two
     *        cells.
     *
     * Cell-step costs are 10 for an axial move, 14 for a two-axis diagonal
     * and 17 for a three-axis diagonal.
     *
     * @param from Source cell.
     * @param to   Goal cell.
     * @return Admissible integer heuristic cost.
     */
    Cost estimate(Cell from, Cell to) const noexcept;
};

/**
 * @brief Regular Cartesian grid.
 *
 * Every dimension is positive and the total cell count is at most
 * 67,108,864. A two-dimensional grid has at most 8 neighbors per cell; a
 * three-dimensional grid at most 26.
 */
class Grid final : public Graph {
public:
    /**
     * @brief Construct an initially fully passable grid.
     * @param width  Number of columns; positive.
     * @param height Number of rows; positive.
     * @param depth  Number of layers; use 1 for a two-dimensional grid.
     */
    Grid(int width, int height, int depth = 1);

    /** @return Number of columns. */
    int width() const noexcept { return width_; }
    /** @return Number of rows. */
    int height() const noexcept { return height_; }
    /** @return Number of layers. */
    int depth() const noexcept { return depth_; }
    Cell size() const noexcept override { return blocked_.empty() ? 0 : cell_count_; }

    /**
     * @brief Row-major index: x + width * (y + height * z).
     * @return no_cell when the coordinate is out of range; the inverse
     *         point() returns {-1, -1, -1} for an invalid index.
     */
    Cell id(Point point) const noexcept override;
    Point point(Cell cell) const noexcept override;
    bool open(Cell cell) const noexcept override;

    /**
     * @brief Mark a cell blocked (default) or passable.
     * @param point   Coordinate to edit.
     * @param blocked True to mark blocked; false to restore passable.
     */
    void set_blocked(Point point, bool blocked = true);

    /**
     * @brief Return a copy of the two-dimensional passability map eroded by
     *        a clearance radius.
     * @param radius Range 0-8; the square footprint side is 2 * radius + 1.
     * @return Independent clearance-grid copy.
     */
    Grid with_clearance(int radius) const;

    /**
     * @brief Return a map for a square footprint of fixed side.
     * @param side Range 1-17 cells; only anchors that can hold the whole
     *             square are kept passable. For an even side length one
     *             extra cell toward positive coordinates is occupied.
     * @return Independent footprint-grid copy.
     */
    Grid with_footprint(int side) const;

    /**
     * @brief Neighbor reached by an axis offset of -1, 0 or 1 per axis.
     * @return no_cell for out-of-range, blocked, corner-cutting or
     *         same-position offsets.
     */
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

// ── Queries, events and results ──

/**
 * @brief Search algorithm selected for a query.
 */
enum class Algorithm {
    astar,         /**< A* best-first heuristic search. */
    dijkstra,      /**< Dijkstra uniform-cost search. */
    jps,           /**< Jump Point Search. */
    flow,          /**< Backward Dijkstra flow field. */
    theta,         /**< Theta* any-angle search. */
    jps_plus,      /**< JPS+ precomputed jump-distance tables. */
    lpa,           /**< Lifelong Planning A*. */
    dstar_lite,    /**< D* Lite incremental replanning. */
    cpd,           /**< Compressed Path Database. */
    contraction,   /**< Contraction Hierarchy. */
    subgoal        /**< Obstacle-corner subgoal graph. */
};

/**
 * @brief Outcome of a path query.
 */
enum class SearchStatus {
    unreachable,      /**< Goal confirmed unreachable from the start. */
    found,            /**< A valid path was found. */
    budget_exhausted  /**< Search stopped before a decision could be made. */
};

/**
 * @brief Kind of search lifecycle event reported through the callback.
 */
enum class EventType {
    discover,             /**< A cell was first reached. */
    expand,               /**< A cell was expanded from the open list. */
    scan,                 /**< A JPS ray step scanned a cell. */
    jump,                 /**< A JPS jump point was found. */
    abstract_discover,    /**< An abstract hierarchy node was reached. */
    abstract_expand,      /**< An abstract hierarchy node was expanded. */
    refine                /**< A coarse segment was refined to cell level. */
};

/**
 * @brief One search lifecycle event.
 *
 * Fields: type = event kind; cell = affected cell index; parent = parent
 * cell index or no_cell; cost = associated g-cost or event cost.
 */
struct Event {
    EventType type;
    Cell cell;
    Cell parent = no_cell;
    Cost cost = infinite_cost;
};

/**
 * @brief Options for a single search call.
 */
struct SearchOptions {
    Algorithm algorithm = Algorithm::astar; /**< Algorithm to run. */
    std::uint64_t max_expanded = 0;          /**< Cap on expanded nodes; 0 = unlimited. */
    std::function<void(const Event&)> on_event; /**< Optional synchronous event callback. */
    bool trace_scans = true; /**< Whether JPS per-cell scan events are reported. */
};

/**
 * @brief Aggregated counters recorded by a query.
 *
 * Fields: expanded = cells expanded; scanned = cells scanned along rays;
 * jumps = jump points discovered; abstract_expanded = abstract nodes
 * expanded; refined = coarse segments refined to cells.
 */
struct SearchStats {
    std::uint64_t expanded = 0, scanned = 0, jumps = 0;
    std::uint64_t abstract_expanded = 0, refined = 0;
};

/**
 * @brief Result of one discrete query.
 *
 * The flow field is indexed by cell id: @p distances holds the cost to the
 * goal and @p next holds the next cell toward the goal. When no value is
 * available they are respectively infinite_cost and no_cell.
 *
 * Fields: status = query outcome; cost = found path cost; path = cell
 * sequence; stats = aggregated counters; distances/next = optional flow
 * field buffers.
 */
struct SearchResult {
    SearchStatus status = SearchStatus::unreachable;
    Cost cost = infinite_cost;
    std::vector<Point> path;
    SearchStats stats;
    detail::Buffer<Cost, MemoryKind::flow> distances;
    detail::Buffer<Cell, MemoryKind::flow> next;
};

/**
 * @brief Run a one-shot query.
 *
 * A*, Dijkstra and flow-field search work on any Graph; the remaining
 * algorithms require a regular two-dimensional Grid. Reuse a static
 * preprocessing index, or keep an incremental search alive, when the
 * terrain is edited between queries.
 *
 * @param graph Source graph.
 * @param start Start coordinate.
 * @param goal  Goal coordinate.
 * @param options Search options; default-constructed uses uncapped A*.
 * @return Result carrying status, cost, path and counters.
 */
SearchResult search(const Graph& graph, Point start, Point goal, const SearchOptions& options = {});

// ── Static indexes and incremental search ──

/**
 * @brief JPS+ preprocessing index.
 *
 * Holds a snapshot of the two-dimensional passability map and precomputes
 * jump distances. Each dimension has at most 32,767 cells.
 */
class JpsPlus {
public:
    /**
     * @brief Build the JPS+ index from a two-dimensional grid snapshot.
     * @param grid Source grid; copied into the index.
     */
    explicit JpsPlus(const Grid& grid);
    /**
     * @brief Query the index.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param options Search options; defaults apply when omitted.
     */
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    friend class detail::JumpSearch;
    Grid grid_;
    std::array<detail::Buffer<std::int16_t, MemoryKind::hierarchy>, 9> rays_;
};

/**
 * @brief Grid search that retains its state across terrain edits.
 *
 * The grid is copied once; calling find() after set_blocked() reuses the
 * previous search state. Both algorithms fix their goal; additionally LPA*
 * fixes its start, while only D* Lite allows the start to be changed through
 * move_start().
 */
class IncrementalGridSearch {
public:
    /**
     * @brief Copy the grid and initialize incremental search state.
     * @param grid      Source grid; copied into the object.
     * @param start     Initial start coordinate.
     * @param goal      Fixed goal coordinate.
     * @param algorithm LPA* or D* Lite.
     */
    IncrementalGridSearch(const Grid& grid, Point start, Point goal, Algorithm algorithm);
    ~IncrementalGridSearch();
    IncrementalGridSearch(IncrementalGridSearch&&) noexcept;
    IncrementalGridSearch& operator=(IncrementalGridSearch&&) noexcept;
    /**
     * @brief Toggle a blocked cell in the retained search state.
     * @param point   Coordinate to edit.
     * @param blocked True blocked; false passable.
     */
    void set_blocked(Point point, bool blocked);
    /**
     * @brief Change the start cell (D* Lite only).
     * @param point New start coordinate.
     */
    void move_start(Point point);
    /**
     * @brief Re-query, reusing the previous search work.
     * @param options Search options; defaults apply when omitted.
     */
    SearchResult find(const SearchOptions& options = {});

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Compressed Path Database.
 *
 * Caches the first-step direction per goal on a shared snapshot of the
 * two-dimensional grid and answers repeated queries from it.
 */
class CompressedPathDatabase {
public:
    /**
     * @brief Build the CPD over a grid snapshot.
     * @param grid         Source grid; copied into the index.
     * @param cached_goals Number of goal cache slots; must be greater than
     *        0. The cache is built lazily by find(); prepare() can finish
     *        that work ahead of time for a given goal.
     */
    explicit CompressedPathDatabase(const Grid& grid, std::size_t cached_goals = 4);
    ~CompressedPathDatabase();
    CompressedPathDatabase(CompressedPathDatabase&&) noexcept;
    CompressedPathDatabase& operator=(CompressedPathDatabase&&) noexcept;
    /**
     * @brief Pre-build the first-step cache for one goal.
     * @param goal Goal coordinate to pre-cache.
     */
    void prepare(Point goal);
    /**
     * @brief Query the database.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param options Search options; defaults apply when omitted.
     */
    SearchResult find(Point start, Point goal, const SearchOptions& options = {});

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Contraction hierarchy index.
 *
 * Answers exact queries on a uniform two-dimensional grid of at most
 * 262,144 cells.
 */
class ContractionHierarchy {
public:
    /**
     * @brief Build the contraction hierarchy.
     * @param grid          Source grid; copied into the index.
     * @param max_shortcuts Limits the number of shortcuts added during
     *        construction; exceeding the cap throws std::length_error.
     */
    explicit ContractionHierarchy(const Grid& grid, std::size_t max_shortcuts = 1000000);
    ~ContractionHierarchy();
    ContractionHierarchy(ContractionHierarchy&&) noexcept;
    ContractionHierarchy& operator=(ContractionHierarchy&&) noexcept;
    /** @return Number of shortcuts stored in the hierarchy. */
    std::size_t shortcut_count() const noexcept;
    /**
     * @brief Query the hierarchy.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param options Search options; defaults apply when omitted.
     */
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

/**
 * @brief Exact subgoal graph built from obstacle corners.
 *
 * Supports two-dimensional grids of at most 262,144 cells.
 */
class SubgoalGraph {
public:
    /**
     * @brief Build the subgoal graph.
     * @param grid         Source grid; copied into the index.
     * @param build_budget Limits preprocessing visitation; an insufficient
     *        budget makes the constructor throw std::length_error.
     */
    explicit SubgoalGraph(const Grid& grid, std::uint64_t build_budget = 30000000);
    ~SubgoalGraph();
    SubgoalGraph(SubgoalGraph&&) noexcept;
    SubgoalGraph& operator=(SubgoalGraph&&) noexcept;
    /**
     * @brief Query the subgoal graph.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param options Search options; defaults apply when omitted.
     */
    SearchResult find(Point start, Point goal, const SearchOptions& options = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// ── Multi-agent coordination planning ──

/**
 * @brief Cooperative planner algorithm.
 */
enum class MultiAgentAlgorithm {
    pibt,       /**< PIBT priority-inheritance based coordination. */
    lacam,      /**< LaCAM*-style search over collision constraints. */
    reservation /**< Time-space reservation based coordination. */
};

/**
 * @brief Start/goal request for one coordinated agent.
 *
 * Fields: start = start coordinate; goal = goal coordinate;
 * footprint_side = square side in cells, range 1-7.
 */
struct MultiAgentRequest {
    Point start, goal;
    int footprint_side = 1;
};

/**
 * @brief Options for the multi-agent planner.
 *
 * Fields: algorithm = planner; max_iterations = round/iteration budget;
 * max_assignments = assignment budget. Both budgets must be positive.
 */
struct MultiAgentOptions {
    MultiAgentAlgorithm algorithm = MultiAgentAlgorithm::pibt;
    std::uint64_t max_iterations = 4096, max_assignments = 262144;
};

/**
 * @brief Outcome of the coordinated plan.
 *
 * @p frames[tick][agent] runs from the initial frame onward; agent order
 * matches the input request order. Fields: status = plan outcome; frames =
 * synchronized positions per tick and agent; iterations/assignments =
 * planner work counters.
 */
struct MultiAgentResult {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<std::vector<Point>> frames;
    std::uint64_t iterations = 0, assignments = 0;
};

/**
 * @brief Plan synchronized movement for 1-16 agents on a static
 *        two-dimensional grid, at most one step per agent per frame.
 *
 * @param grid     Source static grid.
 * @param requests Start/goal requests; footprint_side each ranges 1-7.
 * @param options  Planner options; both budgets must be positive when set.
 * @return Coordinated plan with per-frame positions and counters.
 */
MultiAgentResult plan_agents(const Grid& grid, const std::vector<MultiAgentRequest>& requests,
                             const MultiAgentOptions& options = {});

// ── Continuous coordinates and navigation meshes ──

/**
 * @brief A point in the continuous two-dimensional plane.
 *
 * Fields: x = horizontal coordinate; y = vertical coordinate, in mesh
 * distance units.
 */
struct NavigationPoint {
    double x, y;
};

/**
 * @brief Outcome of a continuous navigation query.
 *
 * Fields: status = query outcome; length = Euclidean polyline length;
 * path = polyline vertices; expanded = number of mesh nodes expanded.
 */
struct ContinuousRoute {
    SearchStatus status = SearchStatus::unreachable;
    double length = 0;
    std::vector<NavigationPoint> path;
    std::uint64_t expanded = 0;
};

/**
 * @brief Navigation mesh over shared-edge convex polygons.
 *
 * Each polygon entry lists its vertex indices in boundary order. The route
 * may touch boundaries; agents with volume should first compute a clearance
 * map by footprint before building the mesh.
 */
class NavigationMesh {
public:
    /**
     * @brief Build the mesh from raw polygons.
     * @param vertices  Mesh vertices in continuous coordinates.
     * @param polygons  Per-polygon vertex index lists in boundary order.
     */
    NavigationMesh(const std::vector<NavigationPoint>& vertices,
                   const std::vector<std::vector<std::size_t>>& polygons);

    /**
     * @brief Convert a two-dimensional passability map into horizontal
     *        strips.
     * @param clearance Source clearance grid.
     * @param merge_rows When true, identical passable segments of adjacent
     *        rows are merged.
     */
    static NavigationMesh from_grid(const Grid& clearance, bool merge_rows = true);
    ~NavigationMesh();
    NavigationMesh(NavigationMesh&&) noexcept;
    NavigationMesh& operator=(NavigationMesh&&) noexcept;
    /** @return Number of polygons in the mesh. */
    std::size_t polygon_count() const noexcept;

    /**
     * @brief Find a route on the mesh.
     * @param start   Start continuous coordinate.
     * @param goal    Goal continuous coordinate.
     * @param budget  Limits expansions; 0 means unlimited.
     * @param on_expand Optional callback receiving each expanded position.
     * @return Continuous route; length uses the Euclidean distance unit of
     *         the input coordinates.
     */
    ContinuousRoute find(NavigationPoint start, NavigationPoint goal, std::uint64_t budget = 0,
                         const std::function<void(NavigationPoint)>& on_expand = {}) const;

private:
    struct Implementation;
    explicit NavigationMesh(std::unique_ptr<Implementation> impl);
    std::unique_ptr<Implementation> impl_;
};

// ── Hierarchical routing ──

/**
 * @brief Abstraction method used to build the hierarchy.
 */
enum class Abstraction {
    hpa, /**< HPA*: portals between sectors become abstract nodes. */
    mma  /**< MMA: connected-region representatives become abstract nodes. */
};

/** @brief Portal extraction strategy for HPA*. */
enum class HpaPortals { adaptive, midpoint, interval };

/** @brief Representative point chosen for an MMA connected region. */
enum class MmaRepresentative { sector_center, centroid };

/** @brief Crossing point chosen for an MMA sector boundary. */
enum class MmaCrossing { nearest, median };

/**
 * @brief Tunable parameters for hierarchical index construction.
 *
 * The square sector side is an even number in range 4-64. The HPA* wide
 * entrance threshold and interval sampling stride are each in range 2-64
 * cells.
 *
 * Fields: sector_size = even sector side; hpa_portals = HPA* portal
 * strategy; hpa_wide_entrance = wide-entrance threshold;
 * hpa_portal_stride = sampling stride; mma_representative = MMA region
 * representative; mma_crossing = MMA boundary crossing.
 */
struct HierarchyOptions {
    int sector_size = 32;
    HpaPortals hpa_portals = HpaPortals::adaptive;
    int hpa_wide_entrance = 6;
    int hpa_portal_stride = 8;
    MmaRepresentative mma_representative = MmaRepresentative::sector_center;
    MmaCrossing mma_crossing = MmaCrossing::nearest;
};

/**
 * @brief Coarse plan composed of waypoints; adjacent waypoints may span
 *        several cells and must be refined into an executable local path.
 *
 * Fields: status = plan outcome; waypoints = coarse stage points; stats =
 * abstract search counters.
 */
struct HierarchyPlan {
    SearchStatus status = SearchStatus::unreachable;
    std::vector<Point> waypoints;
    SearchStats stats;
};

/**
 * @brief Hierarchical index (HPA* / MMA).
 *
 * HPA* nodes are portals; MMA nodes are connected-region representatives.
 * The index owns a grid snapshot and must be rebuilt after editing static
 * obstacles.
 */
class Hierarchy {
public:
    /**
     * @brief Build the hierarchy with the default sector size.
     * @param grid   Source grid; copied into the index.
     * @param method Abstraction method.
     * @param sector_size Even sector side in cells, default 32.
     */
    Hierarchy(const Grid& grid, Abstraction method, int sector_size = 32);
    /**
     * @brief Build the hierarchy with explicit options.
     * @param grid    Source grid.
     * @param method  Abstraction method.
     * @param options Hierarchy construction parameters.
     */
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options);

    /**
     * @brief Build the hierarchy with an optional movement graph.
     * @param grid    Source grid.
     * @param method  Abstraction method.
     * @param options Hierarchy construction parameters.
     * @param movement If non-null, it must use the same indexing as @p grid
     *        and restrict which edges are passable on top of the grid.
     */
    Hierarchy(const Grid& grid, Abstraction method, const HierarchyOptions& options,
              std::shared_ptr<const Graph> movement);
    ~Hierarchy();
    Hierarchy(Hierarchy&&) noexcept;
    Hierarchy& operator=(Hierarchy&&) noexcept;
    /** @return Number of abstract nodes in the index. */
    std::size_t node_count() const noexcept;
    /** @return Number of directed abstract edges. */
    std::size_t edge_count() const noexcept;

    /**
     * @brief Complete query: the coarse route is refined into a cell-level
     *        path.
     * @param start                    Start coordinate.
     * @param goal                     Goal coordinate.
     * @param max_abstract_expansions Bounds abstract expansions only;
     *        0 means unlimited.
     * @param on_event Optional abstract-search event callback.
     */
    SearchResult find(Point start, Point goal, std::uint64_t max_abstract_expansions = 0,
                      const std::function<void(const Event&)>& on_event = {}) const;

    /**
     * @brief Produce waypoints only; refine them one segment at a time with
     *        refine(), starting from @p start.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param budget  Abstract expansion budget; 0 means unlimited.
     * @param on_event Optional event callback.
     */
    HierarchyPlan plan(Point start, Point goal, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;

    /**
     * @brief Plan while filtering cross-region moves one by one.
     * @param start            Start coordinate.
     * @param goal             Goal coordinate.
     * @param budget           Abstract expansion budget; 0 unlimited.
     * @param crossing_allowed(exit, entry) Returning false skips that
     *        direction.
     */
    HierarchyPlan plan_avoiding(Point start, Point goal, std::uint64_t budget,
                                const std::function<bool(Point, Point)>& crossing_allowed) const;

    /**
     * @brief Refine two points in the same sector, or connect one legal
     *        cross-sector cell step.
     * @param from Sector-relative start.
     * @param to   Sector-relative goal.
     */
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

/**
 * @brief Annotated hierarchy (HAA*): edge costs per footprint size are
 *        annotated on a shared portal graph.
 */
class AnnotatedHierarchy {
public:
    /**
     * @brief Build the annotated hierarchy.
     * @param grid       Source grid.
     * @param footprints Registers square sides in range 1-7 cells; find()
     *        and plan() can only query registered sizes.
     * @param options    Hierarchy construction parameters; defaults apply.
     */
    AnnotatedHierarchy(const Grid& grid, const std::vector<int>& footprints,
                       const HierarchyOptions& options = {});
    ~AnnotatedHierarchy();
    AnnotatedHierarchy(AnnotatedHierarchy&&) noexcept;
    AnnotatedHierarchy& operator=(AnnotatedHierarchy&&) noexcept;
    /** @return Number of abstract nodes. */
    std::size_t node_count() const noexcept;
    /** @return Number of directed abstract edges. */
    std::size_t edge_count() const noexcept;
    /**
     * @brief Query for one registered footprint side.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param footprint Registered footprint side in cells.
     * @param options Search options; defaults apply.
     */
    SearchResult find(Point start, Point goal, int footprint, const SearchOptions& options = {}) const;
    /**
     * @brief Produce a coarse waypoint plan for one footprint side.
     * @param start     Start coordinate.
     * @param goal      Goal coordinate.
     * @param footprint Registered footprint side in cells.
     * @param budget   Abstract expansion budget; 0 unlimited.
     * @param on_event  Optional event callback.
     */
    HierarchyPlan plan(Point start, Point goal, int footprint, std::uint64_t budget = 0,
                       const std::function<void(const Event&)>& on_event = {}) const;

private:
    struct Implementation;
    std::unique_ptr<Implementation> impl_;
};

// ── RTS terrain and units ──

/**
 * @brief Movement layer an agent belongs to.
 */
enum class Layer {
    ground, /**< Ground layer, affected by height and ground blockers. */
    air     /**< Air layer, flying above ground blockers. */
};

/**
 * @brief One RTS terrain tile.
 *
 * Fields: height = elevation level; ramp = whether the tile is a ramp;
 * ground/air = whether the corresponding layer is blocked. When the ground
 * crosses a one-level height difference, at least one end must be a ramp.
 */
struct Tile {
    std::uint8_t height = 0;
    bool ramp = false, ground = false, air = false;
};

/**
 * @brief Algorithm preset available for RTS routing.
 */
enum class RtsAlgorithm {
    astar,        /**< A* on the terrain graph. */
    dijkstra,     /**< Dijkstra on the terrain graph. */
    jps,          /**< Jump Point Search. */
    flow,         /**< Flow-field search. */
    hpa,          /**< HPA* hierarchical routing. */
    mma,          /**< MMA hierarchical routing. */
    sc2,          /**< StarCraft II style crowd preset (compatibility). */
    theta,        /**< Theta* any-angle search. */
    jps_plus,     /**< JPS+ precomputed index. */
    lpa,          /**< Lifelong Planning A*. */
    dstar_lite,   /**< D* Lite incremental replanning. */
    cpd,          /**< Compressed Path Database. */
    contraction,  /**< Contraction Hierarchy. */
    subgoal,      /**< Obstacle-corner subgoal graph. */
    haa,          /**< HAA* multi-size annotated hierarchy. */
    anya,         /**< Anya row-based any-angle search. */
    polyanya      /**< Polyanya triangulated any-angle search. */
};

/** @brief Movement rule applied when units meet. */
enum class RtsMovement { avoid, sc2_push, pibt, lacam, reservation };

/** @brief Local avoidance / repair strategy for a blocked route. */
enum class RtsAvoidance { adaptive, wait, reserve, local, abstract, cooperative };

/** @brief Spatial organization chosen for routing. */
enum class RtsSpace { automatic, hpa, mma, haa };

/**
 * @brief Options carried by an RTS route or squad.
 *
 * @param algorithm Chooses the pathfinding algorithm; @p space chooses the
 *        spatial organization; @p movement decides how units move when
 *        they meet; @p avoidance decides which local avoidance or repair
 *        strategy is used when a hierarchical route is blocked.
 *
 * Fields: algorithm, hierarchy, max_expanded, incremental_hierarchy,
 * shared_unit_occupancy, profile_timeline, movement, avoidance, space.
 */
struct RtsOptions {
    RtsAlgorithm algorithm = RtsAlgorithm::astar;
    HierarchyOptions hierarchy{};
    std::uint64_t max_expanded = 0;
    bool incremental_hierarchy = false; /**< Plan in batches and refine the hierarchical route segment by segment. */
    bool shared_unit_occupancy = false;  /**< Ground and flying units share the dynamic occupancy set. */
    bool profile_timeline = false;       /**< Record per-tick call counts and elapsed time per unit. */
    RtsMovement movement = RtsMovement::avoid;
    RtsAvoidance avoidance = RtsAvoidance::adaptive;
    RtsSpace space = RtsSpace::automatic;
};

/**
 * @brief Two-dimensional terrain with building footprints.
 *
 * grid() exposes base-map coordinates and indexing; use graph() to check
 * passability for a given layer and footprint.
 */
class RtsMap {
public:
    /**
     * @brief Construct an empty terrain map.
     * @param width  Number of columns; positive.
     * @param height Number of rows; positive.
     */
    RtsMap(int width, int height);
    /** @return Read-only reference to the underlying base grid. */
    const Grid& grid() const noexcept { return grid_; }
    /** @brief Monotonic revision incremented on terrain edits. */
    std::uint64_t revision() const noexcept { return revision_; }
    /** @return Deterministic hash of the current terrain and footprints. */
    std::uint64_t state_hash() const noexcept;
    /** @return Tile value at the given coordinate. */
    Tile tile(Point point) const;
    /**
     * @brief Write the tile value at a coordinate.
     * @param point Coordinate.
     * @param tile  Terrain value to store.
     */
    void set_tile(Point point, Tile tile);

    /**
     * @brief Define a building footprint using absolute cell coordinates.
     *
     * Reusing @p key replaces the previous footprint; ground and air
     * blocking can be set independently.
     * @param key    Identifier used to replace/remove this footprint.
     * @param cells  Absolute cells in the footprint.
     * @param ground Block the ground layer when true.
     * @param air    Block the air layer when true.
     */
    void set_footprint(std::int32_t key, const std::vector<Point>& cells, bool ground = true,
                       bool air = false);
    /** @brief Remove the footprint registered under @p key. */
    void remove_footprint(std::int32_t key);

    /**
     * @brief Enumerate the cell indices inside a radius footprint.
     *
     * An out-of-range center throws; when the center is valid, cells beyond
     * the boundary are recorded as no_cell.
     * @param point  Center coordinate.
     * @param radius Clearance radius in cells.
     */
    std::vector<Cell> footprint_cells(Point point, int radius) const;
    /**
     * @brief Enumerate the cell indices inside a square footprint.
     * @param point Center coordinate.
     * @param side  Square side in cells.
     */
    std::vector<Cell> footprint_cells_side(Point point, int side) const;

    /**
     * @brief Build a passability snapshot for one layer.
     * @param layer         Movement layer to snapshot.
     * @param radius        Clearance radius, range 0-8.
     * @param occupied      Additional blocked cell indices.
     * @param footprint_side 0 uses the radius-based size; otherwise the
     *        given side (1-17) applies.
     */
    std::unique_ptr<Graph> graph(Layer layer = Layer::ground, int radius = 0,
                                 const std::vector<Cell>& occupied = {}, int footprint_side = 0) const;

    /**
     * @brief Query one route on the current terrain snapshot.
     *
     * Returns a cell path and statistics without advancing the simulation.
     * @param start   Start coordinate.
     * @param goal    Goal coordinate.
     * @param layer   Movement layer.
     * @param radius  Clearance radius, range 0-8.
     * @param options RTS options; defaults apply.
     */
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

/**
 * @brief A unit registered in an RTS squad.
 *
 * Fields: id = unique squad identifier; position = current cell; layer =
 * movement layer; radius = clearance radius; footprint_side = 0 uses
 * 2*radius+1, otherwise the explicit square side; move_interval = ticks
 * between voluntary moves (1-4); move_speed = active steps per movable tick
 * (1-4).
 */
struct Unit {
    std::int32_t id;
    Point position;
    Layer layer = Layer::ground;
    int radius = 0;
    int footprint_side = 0; /**< 0 uses 2 * radius + 1; an explicit value is the square footprint side. */
    int move_interval = 1;  /**< Ticks between two voluntary moves (1-4). */
    int move_speed = 1;      /**< Active cell steps per movable tick (1-4). */
};

/**
 * @brief Snapshot of one squad unit during the simulation.
 *
 * @param target The rally command it received; @p goal is the landing spot
 *        assigned to this unit. @p path is the currently refined, not yet
 *        traversed cell path.
 *
 * Fields: unit = definition and current state; goal = assigned landing spot
 * (empty when none); path = remaining refined path; target = received
 * rally point; waypoints = coarse route stages; next_waypoint = index of the
 * current stage; performance = cumulative per-API profiles; profile_apis /
 * profile_timeline = recorded per-tick samples; pushed_by = initiator of the
 * last push; segment_blocked / direct_segments / target_redirected = route
 * flags; next_move_tick = tick of the next voluntary move.
 */
struct UnitState {
    Unit unit;
    std::optional<Point> goal;
    std::vector<Point> path;
    std::optional<Point> target;
    std::vector<Point> waypoints;
    std::size_t next_waypoint = 0;
    struct Profile {
        std::uint64_t calls = 0, elapsed_ns = 0;
    };
    std::map<std::string, Profile> performance;

    /**
     * @brief One API call recorded in a profile sample.
     * @param api Index into profile_apis; elapsed_ns accumulates nanoseconds.
     */
    struct ProfileCall {
        std::size_t api;
        Profile total;
    };
    struct ProfileSample {
        std::uint64_t tick;
        Profile total;
        std::vector<ProfileCall> calls;
    };
    std::vector<std::string> profile_apis;
    std::vector<ProfileSample> profile_timeline;
    std::optional<std::int32_t> pushed_by; /**< ID of the unit that initiated this push. */
    bool segment_blocked = false;
    bool direct_segments = false;
    bool target_redirected = false; /**< Original target unreachable; redirected to a reachable area. */
    std::uint64_t next_move_tick = 0;
};

// ── RTS squad and per-frame state ──

class Squad {
public:
    /**
     * @brief Auxiliary markers sorted by row-major index for a given movement
     *        layer and footprint side.
     *
     * @param nodes Portals (HPA*, HAA*) or region representatives (MMA);
     *        @param crossings are MMA boundary crossing endpoints. Both are
     *        empty when no corresponding index exists.
     */
    struct NavigationMarkers {
        std::vector<Cell> nodes, crossings;
    };
    /**
     * @brief Collect route markers for a layer and footprint side.
     * @param layer Movement layer.
     * @param side  Footprint side in cells.
     */
    NavigationMarkers navigation_markers(Layer layer, int side) const;

    /**
     * @brief Create a squad that borrows @p map.
     *
     * The map must outlive the entire squad and may be edited only between
     * calls. Unit IDs must be unique and starting footprints must be legal.
     * @param map     Borrowed terrain map.
     * @param units   Initial unit list.
     * @param options RTS options; defaults apply.
     */
    Squad(const RtsMap& map, std::vector<Unit> units, const RtsOptions& options = {});

    /**
     * @brief Issue a rally command to the whole squad.
     * @param target Rally target coordinate.
     */
    void command(Point target);
    /**
     * @brief Issue a rally command to the units in selected_ids.
     * @param target      Rally target coordinate.
     * @param selected_ids Unit identifiers; not zero-based indices.
     */
    void command(Point target, const std::vector<std::int32_t>& selected_ids);

    /**
     * @brief Place the anchor unit at @p target; other selected units are
     *        translated by the same offset. When @p duplicate is true the
     *        formation is copied.
     *
     * @param target      Placement coordinate.
     * @param anchor      Anchor unit ID.
     * @param selected_ids Selected unit IDs.
     * @param duplicate   Copy the formation when true.
     * @return IDs of the moved or newly created units; an empty list means
     *         the placement did not take effect.
     */
    std::vector<std::int32_t> place_units(Point target, std::int32_t anchor,
                                          const std::vector<std::int32_t>& selected_ids,
                                          bool duplicate = false);

    /** @brief Advance one simulation tick. */
    void step();

    /**
     * @brief Callback at intermediate phases during a multi-step move.
     * Positions can be read through units(); the time unit is 1/12 tick.
     * @param on_substep Receives the sub-step index.
     */
    void step(const std::function<void(unsigned)>& on_substep);

    /**
     * @brief Resize the unit at its current position to a side in 1-7
     *        cells.
     * @param id   Unit ID.
     * @param side New square side in cells.
     * @return false when the unit is unknown, the size is invalid, or the
     *         footprint does not fit.
     */
    bool set_unit_footprint(std::int32_t id, int side);

    /**
     * @brief Set the move interval, in ticks (1-4).
     * @return false for an unknown unit ID or out-of-range parameter.
     */
    bool set_unit_move_interval(std::int32_t id, int ticks);
    /**
     * @brief Set the move speed, in steps per movable tick (1-4).
     * @return false for an unknown unit ID or out-of-range parameter.
     */
    bool set_unit_move_speed(std::int32_t id, int steps);
    /** @brief Set the movement rule used when units meet. */
    void set_movement_rule(RtsMovement movement);
    /** @brief Set the avoidance/repair strategy for blocked routes. */
    void set_avoidance(RtsAvoidance avoidance);
    /** @return Current simulation tick number. */
    std::uint64_t tick() const noexcept { return tick_; }

    /**
     * @brief Deterministic state hash used for lockstep validation.
     *
     * Performance samples and indexes that can be rebuilt are excluded from
     * the computation.
     */
    std::uint64_t state_hash() const noexcept;

    /**
     * @brief Borrow the current unit list.
     *
     * Copy it when saving state across simulation steps; operations such as
     * duplicating units may invalidate element references.
     */
    const std::vector<UnitState>& units() const noexcept { return units_; }

    /** @brief Clear the per-frame samples, keeping cumulative performance statistics. */
    void clear_profile_timeline() noexcept;
    /** @return Whether any route repair is still in progress. */
    bool has_pending_repairs() const noexcept;

    /**
     * @brief Whether any planned task or recent route repair is still
     *        pending. To decide whether the squad has fully arrived, also
     *        check each unit's position and goal.
     */
    bool has_pending_work() const noexcept;

    /**
     * @brief After a batch of terrain or building edits, refresh the static
     *        indexes for each movement layer and footprint size.
     */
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
