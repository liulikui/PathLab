// Copyright (c) 2026 liulikui. All rights reserved.
// Author: liulikui (original author and maintainer of PathLab)
//
// SPDX-License-Identifier: BSD-3-Clause

/**
 * @file pathlab.h
 * @brief PathLab C API: discrete-grid search, preprocessing indexes,
 *        multi-agent coordination planning, navigation meshes and RTS
 *        simulation.
 *
 * Conventions
 * -----------
 * - Two-dimensional points carry z = 0. Arrays, frames and path indices are
 *   zero-based.
 * - Handles returned by a successful creation or query call are owned by the
 *   caller and must be released exactly once with the matching destroy
 *   function. Every destroy function accepts NULL, so releasing a NULL
 *   handle is safe.
 * - A query returning NULL indicates failure (an exception was caught or the
 *   arguments were invalid). When a result handle is returned, still inspect
 *   the status to distinguish a found path, a confirmed unreachable region,
 *   and exhausted search budget.
 * - The `*_at` accessors copy the requested value into the caller-provided
 *   output parameter and return 1 on success; they return 0 on a NULL output
 *   pointer or an out-of-range index.
 * - Mutating and stepping entry points that return int return 1 on success
 *   and 0 on failure.
 * - All search costs are integer cell-step costs: 10 for an axial move, 14
 *   for a two-axis diagonal and 17 for a three-axis diagonal.
 *
 * Threading model
 * ---------------
 * A handle is not shared between threads without external synchronization.
 * The allocator set by pl_set_allocator is thread-local. Memory usage
 * counters are process-wide and updated atomically.
 */

#ifndef PATHLAB_PATHLAB_H
#define PATHLAB_PATHLAB_H

#include "pathlab/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── Opaque handle types ── */

/** @brief Opaque discrete grid handle. Created by pl_grid_create. */
typedef struct pl_grid pl_grid;
/** @brief Opaque discrete query result handle. */
typedef struct pl_result pl_result;
/** @brief Opaque hierarchical index (HPA* / MMA) handle. */
typedef struct pl_hierarchy pl_hierarchy;
/** @brief Opaque RTS terrain map handle. */
typedef struct pl_rts_map pl_rts_map;
/** @brief Opaque RTS squad handle. */
typedef struct pl_squad pl_squad;
/** @brief Opaque static preprocessing index handle. */
typedef struct pl_static_index pl_static_index;
/** @brief Opaque incremental search (LPA* / D* Lite) handle. */
typedef struct pl_incremental pl_incremental;
/** @brief Opaque multi-size annotated hierarchy (HAA*) handle. */
typedef struct pl_annotated pl_annotated;
/** @brief Opaque coordinated multi-agent plan result handle. */
typedef struct pl_multi_result pl_multi_result;
/** @brief Opaque navigation mesh handle. */
typedef struct pl_navigation_mesh pl_navigation_mesh;
/** @brief Opaque continuous navigation query result handle. */
typedef struct pl_continuous_result pl_continuous_result;

/* ── Version and diagnostics ── */

/**
 * @brief Version string of the linked library, for example "1.0.29".
 *
 * The compile-time version is available as PATHLAB_VERSION_STRING. The
 * returned string has static lifetime and must not be freed.
 *
 * @return NUL-terminated version string; never NULL.
 */
const char* pl_version(void);

/**
 * @brief Git commit SHA the build was produced from.
 *
 * Returns "unknown" when the SHA cannot be obtained (for example a source
 * snapshot without Git metadata). Like pl_version(), the returned string
 * has static lifetime and must not be freed.
 *
 * @return NUL-terminated 40-commit SHA, or "unknown"; never NULL.
 */
const char* pl_commit_sha(void);

/**
 * @brief Most recent exceptional message on the calling thread.
 *
 * Read this immediately after a failed call: later calls may overwrite the
 * internal thread-local buffer. Entry points that return a sentinel value
 * directly (such as the index queries) do not set this message.
 *
 * @return NUL-terminated message owned by the library; never NULL, possibly
 *         an empty string when no failure has been recorded on this thread.
 */
const char* pl_last_error(void);

/* ── Memory allocation and statistics ── */

/**
 * @brief Custom allocator callbacks installed for the current thread.
 *
 * The library calls @p allocate for every subsequent allocation on this
 * thread and @p deallocate for the matching release. Both callbacks must be
 * set together, or both NULL to restore the default allocator.
 */
typedef struct {
    /**
     * @brief Allocate a block of @p bytes with alignment @p alignment.
     * @param bytes   Requested byte count, never zero on a valid call.
     * @param alignment Required alignment in bytes (a power of two).
     * @param user    The opaque @ref user pointer forwarded when the
     *                allocator was installed.
     * @return Pointer to the start of the block, or NULL on failure. The
     *         callback must honor @p alignment and must not throw.
     */
    void* (*allocate)(size_t bytes, size_t alignment, void* user);
    /**
     * @brief Release a block previously returned by allocate.
     * @param ptr       Block pointer previously returned by allocate; never
     *                  NULL on a valid call.
     * @param bytes     Original requested byte count.
     * @param alignment Original requested alignment.
     * @param user      The opaque @ref user pointer forwarded when the
     *                  allocator was installed.
     */
    void (*deallocate)(void* ptr, size_t bytes, size_t alignment, void* user);
    /** @brief Opaque context passed verbatim to both callbacks. */
    void* user;
} pl_allocator;

/**
 * @brief Memory accounting categories tracked separately by the library.
 */
typedef enum {
    PL_MEMORY_GRID,       /**< Discrete grid and clearance bitmaps. */
    PL_MEMORY_TERRAIN,   /**< RTS terrain tile storage. */
    PL_MEMORY_OCCUPANCY, /**< Dynamic agent occupancy bitmaps. */
    PL_MEMORY_HIERARCHY,  /**< Hierarchical, static and annotated indexes. */
    PL_MEMORY_WORKSPACE,  /**< Temporary search and repair workspace. */
    PL_MEMORY_FLOW,       /**< Flow-field distance and next-cell buffers. */
    PL_MEMORY_COUNT       /**< Sentinel: number of real categories. */
} pl_memory_kind;

/**
 * @brief Usage counters for one memory category.
 */
typedef struct {
    uint64_t bytes;        /**< Bytes currently live in this category. */
    uint64_t peak_bytes;   /**< Historical peak live byte count. */
    uint64_t blocks;       /**< Number of blocks currently live. */
    uint64_t allocations;  /**< Cumulative number of allocation calls. */
} pl_memory_usage;

/**
 * @brief Install allocation callbacks for subsequent allocations on the
 *        current thread.
 *
 * Passing NULL restores the default allocator. Blocks that already exist
 * are still released with their original callback and user context, so that
 * context must remain alive until the last of those blocks is freed.
 *
 * @param allocator Pointer to the callback pair; NULL restores the default
 *                  allocator. The structure is copied, so the caller may
 *                  release it after the call.
 * @return 1 on success; 0 if only one of allocate/deallocate was supplied.
 */
int pl_set_allocator(const pl_allocator* allocator);

/**
 * @brief Read buffer statistics for one category across the whole process.
 *
 * Byte counts exclude allocator overhead (internal headers and alignment
 * padding).
 *
 * @param kind   Category to query.
 * @param output Receives the counters; must point to a writable
 *               pl_memory_usage.
 * @return 1 on success; 0 on an unknown category or NULL output pointer.
 */
int pl_get_memory_usage(pl_memory_kind kind, pl_memory_usage* output);

/* ── Grids and single queries ── */

/**
 * @brief A discrete cell coordinate. For two-dimensional maps z is 0.
 *
 * Fields: x = zero-based column; y = zero-based row; z = zero-based layer
 * (0 on two-dimensional maps).
 */
typedef struct {
    int32_t x, y, z;
} pl_point;

/**
 * @brief Search algorithm selected for a single-query or static index call.
 */
typedef enum {
    PL_ASTAR,        /**< A* best-first heuristic search. */
    PL_DIJKSTRA,     /**< Dijkstra uniform-cost search. */
    PL_JPS,          /**< Jump Point Search on a regular grid. */
    PL_FLOW,         /**< Backward Dijkstra flow field with a next-cell gradient. */
    PL_THETA,        /**< Theta* any-angle search producing visible segments. */
    PL_JPS_PLUS,     /**< JPS+ precomputed jump-distance tables. */
    PL_LPA,          /**< Lifelong Planning A* incremental search. */
    PL_DSTAR_LITE,   /**< D* Lite incremental replanning. */
    PL_CPD,          /**< Compressed Path Database cached first-step directions. */
    PL_CONTRACTION,  /**< Contraction Hierarchy index. */
    PL_SUBGOAL       /**< Subgoal graph built from obstacle corners. */
} pl_algorithm;

/**
 * @brief Outcome of a path query.
 */
typedef enum {
    PL_UNREACHABLE,     /**< Goal confirmed unreachable from the start. */
    PL_FOUND,           /**< A valid path to the goal was found. */
    PL_BUDGET_EXHAUSTED /**< Search stopped before a decision could be made. */
} pl_search_status;

/**
 * @brief Kind of search lifecycle event reported through the event callback.
 */
typedef enum {
    PL_DISCOVER,             /**< A cell was first reached by the search. */
    PL_EXPAND,               /**< A cell was expanded from the open list. */
    PL_SCAN,                 /**< A JPS ray step scanned a cell. */
    PL_JUMP,                 /**< A JPS jump point was found. */
    PL_ABSTRACT_DISCOVER,   /**< An abstract hierarchy node was reached. */
    PL_ABSTRACT_EXPAND,      /**< An abstract hierarchy node was expanded. */
    PL_REFINE                /**< A coarse segment was refined to cell level. */
} pl_event_type;

/**
 * @brief One search lifecycle event handed to the callback.
 *
 * @p cell is the cell index affected by the event; @p parent is its parent
 * cell index, or -1 when there is none; @p cost carries the associated
 * g-cost or event cost.
 */
typedef struct {
    pl_event_type type;
    int32_t cell, parent;
    uint32_t cost;
} pl_event;

/**
 * @brief Aggregated counters recorded by a query.
 *
 * Fields: expanded = cells expanded from the open list; scanned = cells
 * scanned along JPS rays; jumps = JPS jump points discovered;
 * abstract_expanded = abstract hierarchy nodes expanded; refined = coarse
 * segments refined to cells.
 */
typedef struct {
    uint64_t expanded, scanned, jumps, abstract_expanded, refined;
} pl_stats;

/**
 * @brief Event callback invoked synchronously on the query thread.
 *
 * The callback must not throw and must not free the handle it inspects.
 *
 * @param event Describes the discovered/expanded/scanned cell; @p parent is
 *              the parent cell index, or -1 when there is no parent.
 * @param user  The opaque pointer forwarded from pl_options.user.
 */
typedef void (*pl_event_fn)(pl_event event, void* user);

/**
 * @brief Tunable options for a single search call.
 */
typedef struct {
    pl_algorithm algorithm; /**< Algorithm to run; defaults vary by entry point. */
    uint64_t max_expanded;  /**< Upper bound on expanded nodes; 0 means unlimited. */
    pl_event_fn event;      /**< May be NULL; @p user is passed through to it. */
    void* user;             /**< Opaque context forwarded verbatim to @p event. */
} pl_options;

/**
 * @brief Create a grid that is initially fully passable.
 *
 * @param width  Number of columns; must be positive.
 * @param height Number of rows; must be positive.
 * @param depth  Number of layers; must be positive. Pass 1 for a
 *               two-dimensional grid.
 * @return Newly owned grid handle, or NULL on failure (invalid dimensions
 *         or the 67,108,864-cell total cap exceeded).
 */
pl_grid* pl_grid_create(int32_t width, int32_t height, int32_t depth);

/**
 * @brief Return an independent two-dimensional passability map eroded by a
 *        clearance radius.
 *
 * @param grid   Source grid; must not be NULL.
 * @param radius Clearance radius in cells, range 0-8. The resulting square
 *               footprint has side 2 * radius + 1.
 * @return Newly owned clearance-grid handle, or NULL on failure.
 */
pl_grid* pl_grid_with_clearance(const pl_grid* grid, int32_t radius);

/**
 * @brief Return an independent map for a square footprint of fixed side.
 *
 * @param grid Source grid; must not be NULL.
 * @param side Footprint side in cells, range 1-17. An anchor stays passable
 *             only when its entire footprint is passable. For an even side
 *             length the footprint occupies one extra cell toward increasing
 *             coordinates.
 * @return Newly owned footprint-grid handle, or NULL on failure.
 */
pl_grid* pl_grid_with_footprint(const pl_grid* grid, int32_t side);

/**
 * @brief Release a grid handle.
 * @param grid Handle to release; NULL is accepted and ignored.
 */
void pl_grid_destroy(pl_grid* grid);

/**
 * @brief Row-major cell index: x + width * (y + height * z).
 *
 * @param grid   Source grid; may be NULL.
 * @param point  Coordinate to index.
 * @return Cell index, or -1 when the coordinate is out of range or @p grid
 *         is NULL.
 */
int32_t pl_grid_id(const pl_grid* grid, pl_point point);

/**
 * @brief Mark a cell blocked or passable.
 *
 * @param grid     Target grid; must not be NULL.
 * @param point    Coordinate to edit.
 * @param blocked  Non-zero sets the cell as an obstacle; 0 restores it to
 *                 passable.
 * @return 1 on success; 0 on an out-of-range coordinate or NULL grid.
 */
int pl_grid_set_blocked(pl_grid* grid, pl_point point, int blocked);

/**
 * @brief Run a single pathfinding query on the grid.
 *
 * Passing NULL for @p options selects an uncapped A*. Three-dimensional
 * grids support A*, Dijkstra and flow-field search.
 *
 * @param grid   Source grid; must not be NULL.
 * @param start  Start cell coordinate.
 * @param goal   Goal cell coordinate.
 * @param options Optional search options; NULL uses uncapped A*.
 * @return Result handle owned by the caller, or NULL on failure. Inspect the
 *         result status even when non-NULL.
 */
pl_result* pl_grid_search(const pl_grid* grid, pl_point start, pl_point goal, const pl_options* options);

/* ── Discrete query results ── */

/**
 * @brief Release a query result handle.
 * @param result Handle to release; NULL is accepted and ignored.
 */
void pl_result_destroy(pl_result* result);

/**
 * @brief Outcome recorded by the query.
 * @param result Result handle; NULL is treated as PL_UNREACHABLE.
 */
pl_search_status pl_result_status(const pl_result* result);

/**
 * @brief Integer cost of the found cell path.
 *
 * Check the query status before reading the cost. Cell-step costs are 10
 * axial, 14 two-axis diagonal and 17 three-axis diagonal.
 *
 * @param result Result handle; NULL returns UINT32_MAX.
 * @return Path cost, or UINT32_MAX when no path cost is available.
 */
uint32_t pl_result_cost(const pl_result* result);

/**
 * @brief Aggregated search counters recorded by the query.
 * @param result Result handle; NULL returns a zero-initialized pl_stats.
 */
pl_stats pl_result_stats(const pl_result* result);

/**
 * @brief Number of points in the found path, including the located start
 *        and goal cells.
 *
 * The path point count and the path cost are different quantities.
 *
 * @param result Result handle; NULL returns 0.
 */
size_t pl_result_path_size(const pl_result* result);

/**
 * @brief Copy one path point into the caller-provided output.
 *
 * @param result Result handle.
 * @param index  Zero-based path point index, in [0, path_size).
 * @param point  Receives the coordinate; must not be NULL.
 * @return 1 on success; 0 on NULL output or out-of-range index.
 */
int pl_result_path_at(const pl_result* result, size_t index, pl_point* point);

/**
 * @brief Cost-to-goal of the full flow field, indexed by cell id.
 *
 * @param result Result handle carrying a flow field.
 * @param cell   Cell index in [0, grid size).
 * @return Cost of the next-cell gradient toward the goal, or UINT32_MAX
 *         when no value is available for that cell.
 */
uint32_t pl_result_distance(const pl_result* result, int32_t cell);

/**
 * @brief Next cell toward the goal in the full flow field, indexed by cell
 *        id.
 *
 * @param result Result handle carrying a flow field.
 * @param cell   Cell index in [0, grid size).
 * @return Next cell index, or -1 when no value is available.
 */
int32_t pl_result_next(const pl_result* result, int32_t cell);

/* ── Hierarchical indexes (HPA* / MMA) ── */

/**
 * @brief Abstraction method used to build the hierarchy.
 */
typedef enum {
    PL_HPA, /**< HPA*: portals between sectors become abstract nodes. */
    PL_MMA  /**< MMA: connected-region representatives become abstract nodes. */
} pl_abstraction;

/**
 * @brief Portal extraction strategy for HPA*.
 */
typedef enum {
    PL_PORTALS_ADAPTIVE,  /**< Choose portal placement adaptively around entrances. */
    PL_PORTALS_MIDPOINT,  /**< Use the midpoint of each sector boundary. */
    PL_PORTALS_INTERVAL   /**< Sample boundary crossings at a fixed stride. */
} pl_hpa_portals;

/**
 * @brief Representative point chosen for an MMA connected region.
 */
typedef enum {
    PL_REGION_SECTOR_CENTER, /**< Use the sector center as the representative. */
    PL_REGION_CENTROID       /**< Use the region's centroid. */
} pl_mma_representative;

/**
 * @brief Crossing point chosen for an MMA sector boundary.
 */
typedef enum {
    PL_CROSSING_NEAREST, /**< Pick the crossing nearest the representative. */
    PL_CROSSING_MEDIAN  /**< Pick the median crossing on the boundary. */
} pl_mma_crossing;

/**
 * @brief Tunable parameters for hierarchical index construction.
 *
 * Fields: sector_size = even sector side in cells (4-64); hpa_portals =
 * portal strategy used by HPA*; hpa_wide_entrance = wide-entrance threshold
 * (2-64 cells); hpa_portal_stride = portal sampling stride (2-64 cells);
 * mma_representative = region representative strategy for MMA;
 * mma_crossing = boundary crossing strategy for MMA.
 */
typedef struct {
    int32_t sector_size;
    pl_hpa_portals hpa_portals;
    int32_t hpa_wide_entrance, hpa_portal_stride;
    pl_mma_representative mma_representative;
    pl_mma_crossing mma_crossing;
} pl_hierarchy_options;

/**
 * @brief Build a hierarchical index over a two-dimensional grid.
 *
 * The index owns a snapshot of the grid; it must be rebuilt after the
 * original grid is edited.
 *
 * @param grid        Source grid; must not be NULL.
 * @param method      Abstraction method (HPA* or MMA).
 * @param sector_size Even sector side in cells, range 4-64.
 * @return Newly owned hierarchy handle, or NULL on failure.
 */
pl_hierarchy* pl_hierarchy_create(const pl_grid* grid, pl_abstraction method, int32_t sector_size);

/**
 * @brief Return mutable default parameters.
 *
 * Defaults: 32-cell sectors, adaptive portals, wide-entrance threshold 6
 * and sampling stride 8.
 *
 * @return Default pl_hierarchy_options value; modify it before building an
 *         index with pl_hierarchy_create_with_options.
 */
pl_hierarchy_options pl_hierarchy_default_options(void);

/**
 * @brief Build a hierarchical index with explicit options.
 *
 * @param grid    Source grid; must not be NULL.
 * @param method  Abstraction method (HPA* or MMA).
 * @param options Options pointer; NULL uses the default configuration. Both
 *                the wide-entrance threshold and the portal sampling stride
 *                range over 2-64 cells.
 * @return Newly owned hierarchy handle, or NULL on failure.
 */
pl_hierarchy* pl_hierarchy_create_with_options(const pl_grid* grid, pl_abstraction method,
                                               const pl_hierarchy_options* options);

/**
 * @brief Release a hierarchy handle.
 * @param hierarchy Handle to release; NULL is accepted and ignored.
 */
void pl_hierarchy_destroy(pl_hierarchy* hierarchy);

/**
 * @brief Number of abstract nodes in the index.
 * @param hierarchy Hierarchy handle; NULL returns 0.
 */
size_t pl_hierarchy_node_count(const pl_hierarchy* hierarchy);

/**
 * @brief Number of directed edges in the abstract graph.
 *
 * A bidirectional connection is counted once for each direction.
 *
 * @param hierarchy Hierarchy handle; NULL returns 0.
 */
size_t pl_hierarchy_edge_count(const pl_hierarchy* hierarchy);

/**
 * @brief Plan a cross-sector route first, then refine it into a cell-level
 *        path.
 *
 * @param hierarchy               Source hierarchy; must not be NULL.
 * @param start                   Start cell coordinate.
 * @param goal                    Goal cell coordinate.
 * @param max_abstract_expansions Budget on abstract node expansions;
 *                                0 means unlimited.
 * @param event                   Optional callback invoked during the
 *                                abstract search; may be NULL.
 * @param user                    Opaque pointer forwarded to @p event.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_hierarchy_search(const pl_hierarchy* hierarchy, pl_point start, pl_point goal,
                               uint64_t max_abstract_expansions, pl_event_fn event, void* user);

/* ── Static preprocessing indexes ── */

/**
 * @brief Build a static preprocessing index over a two-dimensional grid.
 *
 * Supported algorithms are PL_JPS_PLUS, PL_CPD, PL_CONTRACTION and
 * PL_SUBGOAL. The index reuses a snapshot of the same two-dimensional
 * grid.
 *
 * @param grid      Source grid; must not be NULL.
 * @param algorithm One of the four supported static algorithms.
 * @return Newly owned static index handle, or NULL on failure.
 */
pl_static_index* pl_static_index_create(const pl_grid* grid, pl_algorithm algorithm);

/**
 * @brief Warm up the cache for a specific goal in the CPD index.
 *
 * Other static indexes need no warmup and return success directly.
 *
 * @param index Static index handle; must not be NULL.
 * @param goal  Goal coordinate to pre-cache.
 * @return 1 on success; 0 on NULL handle or invalid coordinate.
 */
int pl_static_index_prepare(pl_static_index* index, pl_point goal);

/**
 * @brief Run a query against a static index.
 *
 * @param index   Static index handle; must not be NULL.
 * @param start   Start cell coordinate.
 * @param goal    Goal cell coordinate.
 * @param options Optional search options; NULL uses defaults.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_static_index_search(pl_static_index* index, pl_point start, pl_point goal,
                                  const pl_options* options);

/**
 * @brief Release a static index handle.
 * @param index Handle to release; NULL is accepted and ignored.
 */
void pl_static_index_destroy(pl_static_index* index);

/* ── Incremental pathfinding ── */

/**
 * @brief Copy a two-dimensional grid and retain search state for reuse.
 *
 * @param grid      Source grid; must not be NULL.
 * @param start     Initial start cell coordinate.
 * @param goal      Goal cell coordinate; fixed for both algorithms.
 * @param algorithm Either PL_LPA or PL_DSTAR_LITE.
 * @return Newly owned incremental search handle, or NULL on failure.
 */
pl_incremental* pl_incremental_create(const pl_grid* grid, pl_point start, pl_point goal,
                                      pl_algorithm algorithm);

/**
 * @brief Toggle a blocked cell inside the incremental search state.
 *
 * @param search  Incremental search handle; must not be NULL.
 * @param point   Coordinate to edit.
 * @param blocked Non-zero marks blocked; 0 restores passable.
 * @return 1 on success; 0 on NULL handle or out-of-range coordinate.
 */
int pl_incremental_set_blocked(pl_incremental* search, pl_point point, int blocked);

/**
 * @brief Update the start cell of a D* Lite search.
 *
 * @param search Incremental search handle; must not be NULL.
 * @param point  New start coordinate.
 * @return 1 on success; 0 when called for an LPA* search or with an
 *         out-of-range coordinate.
 */
int pl_incremental_move_start(pl_incremental* search, pl_point point);

/**
 * @brief Re-query after editing obstacles on this object, reusing the work
 *        of the previous search.
 *
 * @param search  Incremental search handle; must not be NULL.
 * @param options Optional search options; NULL uses defaults.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_incremental_search(pl_incremental* search, const pl_options* options);

/**
 * @brief Release an incremental search handle.
 * @param search Handle to release; NULL is accepted and ignored.
 */
void pl_incremental_destroy(pl_incremental* search);

/* ── Multi-size annotated hierarchy (HAA*) ── */

/**
 * @brief Build an annotated hierarchy that supports several footprint
 *        sizes on one shared portal graph.
 *
 * @param grid       Source grid; must not be NULL.
 * @param footprints Array of 1-7 square footprint sides, each in range 1-7
 *                   cells. The side queried in a search must have been
 *                   registered here.
 * @param count      Number of entries in @p footprints, range 1-7.
 * @param options    Optional hierarchy options; NULL uses defaults.
 * @return Newly owned annotated index handle, or NULL on failure.
 */
pl_annotated* pl_annotated_create(const pl_grid* grid, const int32_t* footprints, size_t count,
                                  const pl_hierarchy_options* options);

/**
 * @brief Search the annotated hierarchy for one registered footprint side.
 *
 * @param index   Annotated index handle; must not be NULL.
 * @param start   Start cell coordinate.
 * @param goal    Goal cell coordinate.
 * @param side    Registered footprint side in cells, range 1-7.
 * @param options Optional search options; NULL uses defaults.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_annotated_search(const pl_annotated* index, pl_point start, pl_point goal, int32_t side,
                               const pl_options* options);

/**
 * @brief Release an annotated index handle.
 * @param index Handle to release; NULL is accepted and ignored.
 */
void pl_annotated_destroy(pl_annotated* index);

/* ── Multi-agent coordination planning ── */

/**
 * @brief Cooperative multi-agent planner algorithm.
 */
typedef enum {
    PL_MULTI_PIBT,        /**< PIBT priority-inheritance based coordination. */
    PL_MULTI_LACAM,       /**< LaCAM*-style search over collision constraints. */
    PL_MULTI_RESERVATION  /**< Time-space reservation based coordination. */
} pl_multi_algorithm;

/**
 * @brief Start/goal request for one coordinated agent.
 *
 * Fields: start = start cell coordinate; goal = goal cell coordinate;
 * footprint_side = square footprint side in cells, range 1-7.
 */
typedef struct {
    pl_point start, goal;
    int32_t footprint_side;
} pl_multi_agent;

/**
 * @brief Options for the multi-agent planner.
 *
 * Fields: algorithm = planner algorithm; max_iterations = round/iteration
 * budget; max_assignments = assignment budget. The two budgets must be
 * positive when set explicitly.
 */
typedef struct {
    pl_multi_algorithm algorithm;
    uint64_t max_iterations, max_assignments;
} pl_multi_options;

/**
 * @brief Plan simultaneous movement for 1-16 agents on a static
 *        two-dimensional grid.
 *
 * Every agent footprint side is in range 1-7 cells. Passing NULL for
 * @p options selects PIBT with at most 4096 rounds and 262,144
 * assignments; explicit budgets must be positive.
 *
 * @param grid    Source static grid; must not be NULL.
 * @param agents  Array of agent start/goal requests; must not be NULL.
 * @param count   Number of agents, range 1-16.
 * @param options Optional planner options; NULL uses PIBT defaults.
 * @return Multi-agent result handle owned by the caller, or NULL on
 *         failure.
 */
pl_multi_result* pl_plan_agents(const pl_grid* grid, const pl_multi_agent* agents, size_t count,
                                const pl_multi_options* options);

/**
 * @brief Outcome of the coordinated plan.
 * @param result Multi-agent result handle; NULL is treated as
 *                PL_UNREACHABLE.
 */
pl_search_status pl_multi_status(const pl_multi_result* result);

/**
 * @brief Number of simulated frames in the resulting plan.
 *
 * Frame 0 is the initial frame; subsequent frames hold one synchronized
 * step each.
 *
 * @param result Multi-agent result handle; NULL returns 0.
 */
size_t pl_multi_frame_count(const pl_multi_result* result);

/**
 * @brief Copy the position of one agent in one frame.
 *
 * @param result Multi-agent result handle.
 * @param frame  Frame index; frame 0 is the initial frame.
 * @param agent  Index into the input @p agents array.
 * @param output Receives the coordinate; must not be NULL.
 * @return 1 on success; 0 on NULL output or out-of-range arguments.
 */
int pl_multi_position_at(const pl_multi_result* result, size_t frame, size_t agent, pl_point* output);

/**
 * @brief Release a multi-agent result handle.
 * @param result Handle to release; NULL is accepted and ignored.
 */
void pl_multi_result_destroy(pl_multi_result* result);

/* ── Continuous coordinates and navigation meshes ── */

/**
 * @brief A point in the continuous two-dimensional plane.
 *
 * Fields: x = horizontal coordinate in mesh units; y = vertical coordinate
 * in mesh units.
 */
typedef struct {
    double x, y;
} pl_navigation_point;

/**
 * @brief Build a navigation mesh from a two-dimensional passability map.
 *
 * @param clearance Source clearance grid; must not be NULL.
 * @param merge_rows Non-zero merges identical passable segments of adjacent
 *                   rows. Large units should first produce a clearance map
 *                   according to their footprint.
 * @return Newly owned navigation mesh handle, or NULL on failure.
 */
pl_navigation_mesh* pl_navigation_mesh_from_grid(const pl_grid* clearance, int merge_rows);

/**
 * @brief Build a navigation mesh from shared-edge convex polygons.
 *
 * The input arrays are only required to remain valid during this call.
 * Polygon @p i uses vertex indices indices[offsets[i] .. offsets[i+1]),
 * listed in boundary order. @p offsets has polygon_count + 1 entries and
 * grows monotonically from 0 to index_count.
 *
 * @param vertices     Array of continuous mesh vertices; must not be NULL.
 * @param vertex_count Number of entries in @p vertices.
 * @param indices      Flat array of vertex indices; must not be NULL.
 * @param index_count   Number of entries in @p indices.
 * @param offsets      Polygon offset table; must not be NULL, offsets[0] = 0
 *                     and offsets[polygon_count] = index_count.
 * @param polygon_count Number of polygons; must be positive.
 * @return Newly owned navigation mesh handle, or NULL on failure.
 */
pl_navigation_mesh* pl_navigation_mesh_create(const pl_navigation_point* vertices, size_t vertex_count,
                                              const size_t* indices, size_t index_count,
                                              const size_t* offsets, size_t polygon_count);

/**
 * @brief Find a polyline route on the continuous plane.
 *
 * @param mesh  Navigation mesh; must not be NULL.
 * @param start Start continuous coordinate.
 * @param goal  Goal continuous coordinate.
 * @param budget Upper bound on expanded nodes; 0 means unlimited.
 * @return Continuous result handle owned by the caller, or NULL on
 *         failure.
 */
pl_continuous_result* pl_navigation_search(const pl_navigation_mesh* mesh, pl_navigation_point start,
                                           pl_navigation_point goal, uint64_t budget);

/**
 * @brief Release a navigation mesh handle.
 * @param mesh Handle to release; NULL is accepted and ignored.
 */
void pl_navigation_mesh_destroy(pl_navigation_mesh* mesh);

/**
 * @brief Outcome of a continuous navigation query.
 * @param result Continuous result handle; NULL is treated as
 *                PL_UNREACHABLE.
 */
pl_search_status pl_continuous_status(const pl_continuous_result* result);

/**
 * @brief Euclidean length of the found polyline, in the same units as the
 *        input coordinates.
 *
 * Check pl_continuous_status before reading the length.
 *
 * @param result Continuous result handle; NULL returns 0.
 */
double pl_continuous_length(const pl_continuous_result* result);

/**
 * @brief Number of vertices in the found continuous path.
 * @param result Continuous result handle; NULL returns 0.
 */
size_t pl_continuous_path_size(const pl_continuous_result* result);

/**
 * @brief Copy one polyline vertex into the caller-provided output.
 *
 * @param result Continuous result handle.
 * @param index  Zero-based vertex index, in [0, path_size).
 * @param output Receives the coordinate; must not be NULL.
 * @return 1 on success; 0 on NULL output or out-of-range index.
 */
int pl_continuous_path_at(const pl_continuous_result* result, size_t index, pl_navigation_point* output);

/**
 * @brief Release a continuous result handle.
 * @param result Handle to release; NULL is accepted and ignored.
 */
void pl_continuous_result_destroy(pl_continuous_result* result);

/* ── RTS terrain, footprints and routes ── */

/**
 * @brief Movement layer an agent belongs to.
 */
typedef enum {
    PL_GROUND, /**< Ground layer, affected by terrain height and ground obstacles. */
    PL_AIR     /**< Air layer, flying above ground blockers. */
} pl_layer;

/**
 * @brief One RTS terrain tile.
 *
 * @param height         Terrain elevation level.
 * @param ramp           Non-zero marks the tile as a ramp.
 * @param ground_blocked Non-zero blocks the ground layer on this tile.
 * @param air_blocked    Non-zero blocks the air layer on this tile.
 */
typedef struct {
    uint8_t height, ramp, ground_blocked, air_blocked;
} pl_tile;

/**
 * @brief A unit registered in an RTS squad.
 */
typedef struct {
    int32_t id;             /**< Unique identifier within the squad. */
    pl_point position;      /**< Current cell coordinate. */
    pl_layer layer;         /**< Movement layer (ground or air). */
    int32_t radius;         /**< Clearance radius used when footprint_side is 0. */
    int32_t footprint_side; /**< When 0 the radius-based footprint is used;
                               otherwise this explicit square side applies. */
} pl_unit;

/**
 * @brief Snapshot of one squad unit during the simulation.
 */
typedef struct {
    pl_unit unit;        /**< Unit definition and current state. */
    int has_goal;        /**< Non-zero means @p goal is valid. */
    pl_point goal;       /**< Assigned landing spot; valid only when has_goal. */
    size_t path_size;    /**< Number of points in the currently planned, not
                            yet traversed path. */
} pl_unit_state;

/**
 * @brief Algorithm preset available for RTS routing.
 */
typedef enum {
    PL_RTS_ASTAR,        /**< A* on the terrain graph. */
    PL_RTS_DIJKSTRA,     /**< Dijkstra on the terrain graph. */
    PL_RTS_JPS,          /**< Jump Point Search. */
    PL_RTS_FLOW,         /**< Flow-field search. */
    PL_RTS_HPA,          /**< HPA* hierarchical routing. */
    PL_RTS_MMA,          /**< MMA hierarchical routing. */
    PL_RTS_SC2,          /**< StarCraft II style crowd preset. */
    PL_RTS_THETA,        /**< Theta* any-angle search. */
    PL_RTS_JPS_PLUS,     /**< JPS+ precomputed index. */
    PL_RTS_LPA,          /**< Lifelong Planning A*. */
    PL_RTS_DSTAR_LITE,   /**< D* Lite incremental replanning. */
    PL_RTS_CPD,          /**< Compressed Path Database. */
    PL_RTS_CONTRACTION,  /**< Contraction Hierarchy. */
    PL_RTS_SUBGOAL,      /**< Obstacle-corner subgoal graph. */
    PL_RTS_HAA,          /**< HAA* multi-size annotated hierarchy. */
    PL_RTS_ANYA,         /**< Anya row-based any-angle search. */
    PL_RTS_POLYANYA      /**< Polyanya triangulated any-angle search. */
} pl_rts_algorithm;

/**
 * @brief Movement rule applied when squad units meet each other.
 */
typedef enum {
    PL_RTS_AVOID,            /**< Simple separation/avoidance. */
    PL_RTS_SC2_PUSH,         /**< StarCraft II style push through dense crowds. */
    PL_RTS_PIBT,             /**< PIBT priority-inheritance coordination. */
    PL_RTS_LACAM,            /**< LaCAM*-style coordination. */
    PL_RTS_TIME_RESERVATION  /**< Time-space passage reservation. */
} pl_rts_movement;

/**
 * @brief Local avoidance or repair strategy for a blocked hierarchical
 *        route.
 */
typedef enum {
    PL_RTS_ADAPTIVE,         /**< Pick a repair strategy adaptively. */
    PL_RTS_WAIT,             /**< Wait for the blocker to clear. */
    PL_RTS_RESERVE,          /**< Reserve the passage and wait. */
    PL_RTS_LOCAL_REPAIR,     /**< Repair the blocked segment locally. */
    PL_RTS_ABSTRACT_REPLAN,  /**< Re-plan at the abstract level. */
    PL_RTS_COOPERATIVE       /**< Coordinate cooperatively with nearby units. */
} pl_rts_avoidance;

/**
 * @brief Options carried by an RTS route or squad.
 */
typedef struct {
    pl_rts_algorithm algorithm;   /**< Pathfinding preset. */
    pl_hierarchy_options hierarchy; /**< Parameters for hierarchical presets. */
    uint64_t max_expanded;        /**< Node expansion cap; 0 means unlimited. */
    int incremental_hierarchy;     /**< Non-zero enables batched staged hierarchy planning. */
} pl_rts_options;

/**
 * @brief Create an empty RTS terrain map.
 * @param width  Number of columns; must be positive.
 * @param height Number of rows; must be positive.
 * @return Newly owned RTS map handle, or NULL on failure.
 */
pl_rts_map* pl_rts_create(int32_t width, int32_t height);

/**
 * @brief Release an RTS map handle.
 * @param map Handle to release; NULL is accepted and ignored.
 */
void pl_rts_destroy(pl_rts_map* map);

/**
 * @brief Write the terrain value of one tile.
 *
 * @param map   RTS map; must not be NULL.
 * @param point Tile coordinate.
 * @param value Terrain value to store.
 * @return 1 on success; 0 on NULL map or out-of-range coordinate.
 */
int pl_rts_set_tile(pl_rts_map* map, pl_point point, pl_tile value);

/**
 * @brief Define a building footprint using absolute cell coordinates.
 *
 * Reusing the same @p key replaces the previous footprint. @p ground and
 * @p air independently control blocking on the two layers.
 *
 * @param map    RTS map; must not be NULL.
 * @param key    Identifier used to replace/remove this footprint later.
 * @param cells  Array of absolute cells in the footprint; must not be NULL
 *               when @p count is positive.
 * @param count  Number of entries in @p cells.
 * @param ground Non-zero blocks the ground layer for this footprint.
 * @param air    Non-zero blocks the air layer for this footprint.
 * @return 1 on success; 0 on NULL map or arguments.
 */
int pl_rts_set_footprint(pl_rts_map* map, int32_t key, const pl_point* cells, size_t count, int ground,
                         int air);

/**
 * @brief Remove the footprint registered under @p key.
 * @param map RTS map; must not be NULL.
 * @param key Footprint identifier previously passed to pl_rts_set_footprint.
 * @return 1 on success; 0 on NULL map or unknown key.
 */
int pl_rts_remove_footprint(pl_rts_map* map, int32_t key);

/**
 * @brief Query the terrain map of one layer directly.
 *
 * @param map    RTS map; must not be NULL.
 * @param layer  Movement layer to query.
 * @param radius Clearance radius in cells, range 0-8. Optional algorithms
 *               are A*, Dijkstra and flow-field search.
 * @param start  Start cell coordinate.
 * @param goal   Goal cell coordinate.
 * @param options Optional search options; NULL uses defaults.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_rts_search(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                         pl_point goal, const pl_options* options);

/**
 * @brief Default RTS options: A*, no node-expansion cap, incremental
 *        hierarchy disabled.
 *
 * Prefer modifying the returned value rather than constructing options
 * from scratch.
 *
 * @return Default pl_rts_options value.
 */
pl_rts_options pl_rts_default_options(void);

/**
 * @brief Route using an RTS algorithm preset.
 *
 * Passing NULL for @p options uses pl_rts_default_options().
 *
 * @param map    RTS map; must not be NULL.
 * @param layer  Movement layer to route on.
 * @param radius Clearance radius in cells, range 0-8.
 * @param start  Start cell coordinate.
 * @param goal   Goal cell coordinate.
 * @param options Optional RTS options; NULL uses defaults.
 * @return Result handle owned by the caller, or NULL on failure.
 */
pl_result* pl_rts_route(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                        pl_point goal, const pl_rts_options* options);

/* ── RTS squads, commands and per-frame state ── */

/**
 * @brief Create a squad that copies its unit list and shares ownership of
 *        the underlying map. Default RTS options are used.
 *
 * @param map    RTS map; must not be NULL. The squad holds a shared
 *               reference to it for its whole lifetime.
 * @param units  Array of unit specs; must not be NULL when @p count is
 *               positive.
 * @param count  Number of units.
 * @return Newly owned squad handle, or NULL on failure.
 */
pl_squad* pl_squad_create(pl_rts_map* map, const pl_unit* units, size_t count);

/**
 * @brief Create a squad with explicit options.
 *
 * Unit starting footprints must be passable and conflict-free. Passing NULL
 * for @p options uses the defaults.
 *
 * @param map     RTS map; must not be NULL.
 * @param units   Array of unit specs; must not be NULL when @p count is
 *                positive.
 * @param count   Number of units.
 * @param options Optional RTS options; NULL uses defaults.
 * @return Newly owned squad handle, or NULL on failure.
 */
pl_squad* pl_squad_create_with_options(pl_rts_map* map, const pl_unit* units, size_t count,
                                       const pl_rts_options* options);

/**
 * @brief Release a squad handle.
 * @param squad Handle to release; NULL is accepted and ignored.
 */
void pl_squad_destroy(pl_squad* squad);

/**
 * @brief Issue a rally command to the whole squad.
 *
 * Individual agents may be assigned different landing spots.
 *
 * @param squad Squad handle; must not be NULL.
 * @param point Rally target coordinate.
 * @return 1 when the command invocation succeeded; 0 otherwise.
 */
int pl_squad_command(pl_squad* squad, pl_point point);

/**
 * @brief Issue a rally command to the selected units only.
 *
 * @param squad     Squad handle; must not be NULL.
 * @param point     Rally target coordinate.
 * @param unit_ids  Array of unit identifiers; these differ from the
 *                  zero-based indices used when reading squad state.
 * @param count     Number of entries in @p unit_ids.
 * @return 1 when the command invocation succeeded; 0 otherwise.
 */
int pl_squad_command_selected(pl_squad* squad, pl_point point, const int32_t* unit_ids, size_t count);

/**
 * @brief Adjust the footprint side of a unit at its current position.
 *
 * @param squad   Squad handle; must not be NULL.
 * @param unit_id Unit identifier registered in the squad.
 * @param side    New square side in cells, range 1-7.
 * @return 1 on success; 0 when there is not enough space, the size is
 *         invalid, or the unit ID does not exist.
 */
int pl_squad_set_unit_footprint(pl_squad* squad, int32_t unit_id, int32_t side);

/**
 * @brief Set the gap between two voluntary moves of a unit.
 *
 * @param squad   Squad handle; must not be NULL.
 * @param unit_id Unit identifier registered in the squad.
 * @param ticks   Number of simulated ticks, range 1-4.
 * @return 1 on success; 0 for an unknown unit ID or out-of-range value.
 */
int pl_squad_set_unit_move_interval(pl_squad* squad, int32_t unit_id, int32_t ticks);

/**
 * @brief Read the move interval by zero-based unit index.
 *
 * @param squad Squad handle.
 * @param index Zero-based unit index in the squad.
 * @return Move interval in ticks; 0 for an invalid squad or index.
 */
int pl_squad_unit_move_interval(const pl_squad* squad, size_t index);

/**
 * @brief Set the number of active cell steps taken per movable tick.
 *
 * @param squad   Squad handle; must not be NULL.
 * @param unit_id Unit identifier registered in the squad.
 * @param steps   Steps per movable tick, range 1-4.
 * @return 1 on success; 0 for an unknown unit ID or out-of-range value.
 */
int pl_squad_set_unit_move_speed(pl_squad* squad, int32_t unit_id, int32_t steps);

/**
 * @brief Read the move speed by zero-based unit index.
 *
 * @param squad Squad handle.
 * @param index Zero-based unit index in the squad.
 * @return Active steps per movable tick; 0 for an invalid squad or index.
 */
int pl_squad_unit_move_speed(const pl_squad* squad, size_t index);

/**
 * @brief Advance the simulation by one tick.
 *
 * The return value reports whether the call succeeded; even when every
 * agent stays still during this tick, 1 may still be returned.
 *
 * @param squad Squad handle; must not be NULL.
 * @return 1 on success; 0 on NULL squad or internal failure.
 */
int pl_squad_step(pl_squad* squad);

/**
 * @brief Set the movement rule used when units meet.
 * @param squad     Squad handle; must not be NULL.
 * @param movement  Movement rule to apply.
 * @return 1 on success; 0 on NULL squad.
 */
int pl_squad_set_movement_rule(pl_squad* squad, pl_rts_movement movement);

/**
 * @brief Set the repair strategy applied when a hierarchical route is
 *        blocked.
 *
 * The unit movement rule is configured separately through
 * pl_squad_set_movement_rule.
 *
 * @param squad     Squad handle; must not be NULL.
 * @param avoidance Avoidance/repair strategy to apply.
 * @return 1 on success; 0 on NULL squad.
 */
int pl_squad_set_avoidance(pl_squad* squad, pl_rts_avoidance avoidance);

/**
 * @brief Current simulation tick number.
 * @param squad Squad handle; NULL returns 0.
 */
uint64_t pl_squad_tick(const pl_squad* squad);

/**
 * @brief Number of units in the squad.
 * @param squad Squad handle; NULL returns 0.
 */
size_t pl_squad_size(const pl_squad* squad);

/**
 * @brief Copy the state snapshot of one unit by zero-based index.
 *
 * @param squad Squad handle.
 * @param index Zero-based unit index in the squad.
 * @param state Receives the snapshot; must not be NULL.
 * @return 1 on success; 0 on invalid squad, index or NULL output.
 */
int pl_squad_unit_at(const pl_squad* squad, size_t index, pl_unit_state* state);

/**
 * @brief Copy one point from a unit's remaining path.
 *
 * @param squad Squad handle.
 * @param unit  Zero-based squad index of the unit.
 * @param index Index into that unit's remaining path.
 * @param point Receives the coordinate; must not be NULL.
 * @return 1 on success; 0 on NULL output, invalid unit or index.
 */
int pl_squad_path_at(const pl_squad* squad, size_t unit, size_t index, pl_point* point);

#ifdef __cplusplus
}
#endif
#endif
