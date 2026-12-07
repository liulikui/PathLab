#ifndef PATHLAB_PATHLAB_H
#define PATHLAB_PATHLAB_H

#include "pathlab/version.h"

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct pl_grid pl_grid;
/* Version and source revision of the linked library. Static strings, do not free. */
const char* pl_version(void);
const char* pl_commit_sha(void);
typedef struct pl_result pl_result;
typedef struct pl_hierarchy pl_hierarchy;
typedef struct pl_rts_map pl_rts_map;
typedef struct pl_squad pl_squad;
typedef struct pl_static_index pl_static_index;
typedef struct pl_incremental pl_incremental;
typedef struct pl_annotated pl_annotated;
typedef struct pl_multi_result pl_multi_result;
typedef struct pl_navigation_mesh pl_navigation_mesh;
typedef struct pl_continuous_result pl_continuous_result;

typedef struct {
    void* (*allocate)(size_t bytes, size_t alignment, void* user);
    void (*deallocate)(void* ptr, size_t bytes, size_t alignment, void* user);
    void* user;
} pl_allocator;
typedef enum { PL_MEMORY_GRID, PL_MEMORY_TERRAIN, PL_MEMORY_OCCUPANCY, PL_MEMORY_HIERARCHY,
               PL_MEMORY_WORKSPACE, PL_MEMORY_FLOW, PL_MEMORY_COUNT } pl_memory_kind;
typedef struct { uint64_t bytes, peak_bytes, blocks, allocations; } pl_memory_usage;
/* Current thread only. NULL restores defaults. Blocks retain their original callbacks.
   Return alignment-aligned pointers or NULL on failure. Callbacks must not throw. */
int pl_set_allocator(const pl_allocator* allocator);
/* Process-wide tracked buffer payload, excluding allocator overhead. */
int pl_get_memory_usage(pl_memory_kind kind, pl_memory_usage* output);

typedef struct { int32_t x, y, z; } pl_point;
typedef enum {
    PL_ASTAR, PL_DIJKSTRA, PL_JPS, PL_FLOW, PL_THETA, PL_JPS_PLUS, PL_LPA, PL_DSTAR_LITE, PL_CPD,
    PL_CONTRACTION, PL_SUBGOAL
} pl_algorithm;
typedef enum { PL_UNREACHABLE, PL_FOUND, PL_BUDGET_EXHAUSTED } pl_search_status;
typedef enum { PL_DISCOVER, PL_EXPAND, PL_SCAN, PL_JUMP, PL_ABSTRACT_DISCOVER, PL_ABSTRACT_EXPAND, PL_REFINE } pl_event_type;
typedef enum { PL_HPA, PL_MMA } pl_abstraction;
typedef enum { PL_PORTALS_ADAPTIVE, PL_PORTALS_MIDPOINT, PL_PORTALS_INTERVAL } pl_hpa_portals;
typedef enum { PL_REGION_SECTOR_CENTER, PL_REGION_CENTROID } pl_mma_representative;
typedef enum { PL_CROSSING_NEAREST, PL_CROSSING_MEDIAN } pl_mma_crossing;
typedef struct {
    int32_t sector_size;
    pl_hpa_portals hpa_portals;
    int32_t hpa_wide_entrance, hpa_portal_stride;
    pl_mma_representative mma_representative;
    pl_mma_crossing mma_crossing;
} pl_hierarchy_options;
typedef enum { PL_GROUND, PL_AIR } pl_layer;
typedef struct { pl_event_type type; int32_t cell, parent; uint32_t cost; } pl_event;
typedef struct { uint64_t expanded, scanned, jumps, abstract_expanded, refined; } pl_stats;
typedef void (*pl_event_fn)(pl_event event, void* user);
typedef struct { pl_algorithm algorithm; uint64_t max_expanded; pl_event_fn event; void* user; } pl_options;

/* Failed create/search calls return NULL. Mutations return 1 on success and 0 on error. */
const char* pl_last_error(void);
pl_grid* pl_grid_create(int32_t width, int32_t height, int32_t depth);
pl_grid* pl_grid_with_clearance(const pl_grid* grid, int32_t radius);
pl_grid* pl_grid_with_footprint(const pl_grid* grid, int32_t side);
void pl_grid_destroy(pl_grid* grid);
int32_t pl_grid_id(const pl_grid* grid, pl_point point);
int pl_grid_set_blocked(pl_grid* grid, pl_point point, int blocked);
pl_result* pl_grid_search(const pl_grid* grid, pl_point start, pl_point goal, const pl_options* options);
void pl_result_destroy(pl_result* result);
pl_search_status pl_result_status(const pl_result* result);
uint32_t pl_result_cost(const pl_result* result);
pl_stats pl_result_stats(const pl_result* result);
size_t pl_result_path_size(const pl_result* result);
int pl_result_path_at(const pl_result* result, size_t index, pl_point* point);
/* UINT32_MAX and -1 indicate unavailable or unreachable entries. */
uint32_t pl_result_distance(const pl_result* result, int32_t cell);
int32_t pl_result_next(const pl_result* result, int32_t cell);

/* The index owns a snapshot of the grid as it was when created. */
pl_hierarchy* pl_hierarchy_create(const pl_grid* grid, pl_abstraction method, int32_t sector_size);
pl_hierarchy_options pl_hierarchy_default_options(void);
pl_hierarchy* pl_hierarchy_create_with_options(const pl_grid* grid, pl_abstraction method,
                                              const pl_hierarchy_options* options);
void pl_hierarchy_destroy(pl_hierarchy* hierarchy);
size_t pl_hierarchy_node_count(const pl_hierarchy* hierarchy);
size_t pl_hierarchy_edge_count(const pl_hierarchy* hierarchy);
pl_result* pl_hierarchy_search(const pl_hierarchy* hierarchy, pl_point start, pl_point goal,
                               uint64_t max_abstract_expansions, pl_event_fn event, void* user);

/* Reusable snapshot for PL_JPS_PLUS, PL_CPD, PL_CONTRACTION or PL_SUBGOAL. */
pl_static_index* pl_static_index_create(const pl_grid* grid, pl_algorithm algorithm);
int pl_static_index_prepare(pl_static_index* index, pl_point goal);
pl_result* pl_static_index_search(pl_static_index* index, pl_point start, pl_point goal, const pl_options* options);
void pl_static_index_destroy(pl_static_index* index);

pl_incremental* pl_incremental_create(const pl_grid* grid, pl_point start, pl_point goal, pl_algorithm algorithm);
int pl_incremental_set_blocked(pl_incremental* search, pl_point point, int blocked);
int pl_incremental_move_start(pl_incremental* search, pl_point point);
pl_result* pl_incremental_search(pl_incremental* search, const pl_options* options);
void pl_incremental_destroy(pl_incremental* search);

pl_annotated* pl_annotated_create(const pl_grid* grid, const int32_t* footprints, size_t count,
                                  const pl_hierarchy_options* options);
pl_result* pl_annotated_search(const pl_annotated* index, pl_point start, pl_point goal, int32_t side,
                               const pl_options* options);
void pl_annotated_destroy(pl_annotated* index);

typedef enum { PL_MULTI_PIBT, PL_MULTI_LACAM, PL_MULTI_RESERVATION } pl_multi_algorithm;
typedef struct { pl_point start, goal; int32_t footprint_side; } pl_multi_agent;
typedef struct { pl_multi_algorithm algorithm; uint64_t max_iterations, max_assignments; } pl_multi_options;
pl_multi_result* pl_plan_agents(const pl_grid* grid, const pl_multi_agent* agents, size_t count,
                                 const pl_multi_options* options);
pl_search_status pl_multi_status(const pl_multi_result* result);
size_t pl_multi_frame_count(const pl_multi_result* result);
int pl_multi_position_at(const pl_multi_result* result, size_t frame, size_t agent, pl_point* output);
void pl_multi_result_destroy(pl_multi_result* result);

typedef struct { double x, y; } pl_navigation_point;
pl_navigation_mesh* pl_navigation_mesh_from_grid(const pl_grid* clearance, int merge_rows);
/* offsets has polygon_count + 1 entries, starting at 0 and ending at index_count. */
pl_navigation_mesh* pl_navigation_mesh_create(const pl_navigation_point* vertices, size_t vertex_count,
  const size_t* indices, size_t index_count, const size_t* offsets, size_t polygon_count);
pl_continuous_result* pl_navigation_search(const pl_navigation_mesh* mesh, pl_navigation_point start,
                                           pl_navigation_point goal, uint64_t budget);
void pl_navigation_mesh_destroy(pl_navigation_mesh* mesh);
pl_search_status pl_continuous_status(const pl_continuous_result* result);
double pl_continuous_length(const pl_continuous_result* result);
size_t pl_continuous_path_size(const pl_continuous_result* result);
int pl_continuous_path_at(const pl_continuous_result* result, size_t index, pl_navigation_point* output);
void pl_continuous_result_destroy(pl_continuous_result* result);

typedef struct { uint8_t height, ramp, ground_blocked, air_blocked; } pl_tile;
typedef struct { int32_t id; pl_point position; pl_layer layer; int32_t radius; int32_t footprint_side; } pl_unit;
typedef struct { pl_unit unit; int has_goal; pl_point goal; size_t path_size; } pl_unit_state;
typedef enum {
    PL_RTS_ASTAR, PL_RTS_DIJKSTRA, PL_RTS_JPS, PL_RTS_FLOW, PL_RTS_HPA, PL_RTS_MMA, PL_RTS_SC2,
    PL_RTS_THETA, PL_RTS_JPS_PLUS, PL_RTS_LPA, PL_RTS_DSTAR_LITE, PL_RTS_CPD,
    PL_RTS_CONTRACTION, PL_RTS_SUBGOAL, PL_RTS_HAA, PL_RTS_ANYA, PL_RTS_POLYANYA
} pl_rts_algorithm;
typedef enum { PL_RTS_AVOID, PL_RTS_SC2_PUSH, PL_RTS_PIBT, PL_RTS_LACAM, PL_RTS_TIME_RESERVATION } pl_rts_movement;
typedef enum { PL_RTS_ADAPTIVE, PL_RTS_WAIT, PL_RTS_RESERVE, PL_RTS_LOCAL_REPAIR, PL_RTS_ABSTRACT_REPLAN,
               PL_RTS_COOPERATIVE } pl_rts_avoidance;
typedef struct {
    pl_rts_algorithm algorithm;
    pl_hierarchy_options hierarchy;
    uint64_t max_expanded;
    int incremental_hierarchy;
} pl_rts_options;

pl_rts_map* pl_rts_create(int32_t width, int32_t height);
void pl_rts_destroy(pl_rts_map* map);
int pl_rts_set_tile(pl_rts_map* map, pl_point point, pl_tile value);
int pl_rts_set_footprint(pl_rts_map* map, int32_t key, const pl_point* cells, size_t count, int ground, int air);
int pl_rts_remove_footprint(pl_rts_map* map, int32_t key);
pl_result* pl_rts_search(const pl_rts_map* map, pl_layer layer, int32_t radius,
                         pl_point start, pl_point goal, const pl_options* options);
pl_squad* pl_squad_create(pl_rts_map* map, const pl_unit* units, size_t count);
pl_rts_options pl_rts_default_options(void);
pl_result* pl_rts_route(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                        pl_point goal, const pl_rts_options* options);
pl_squad* pl_squad_create_with_options(pl_rts_map* map, const pl_unit* units, size_t count, const pl_rts_options* options);
void pl_squad_destroy(pl_squad* squad);
int pl_squad_command(pl_squad* squad, pl_point point);
int pl_squad_command_selected(pl_squad* squad, pl_point point, const int32_t* unit_ids, size_t count);
int pl_squad_set_unit_footprint(pl_squad* squad, int32_t unit_id, int32_t side);
/* Sets simulation ticks per self-propelled grid step (1-4). */
int pl_squad_set_unit_move_interval(pl_squad* squad, int32_t unit_id, int32_t ticks);
/* Returns 0 for an invalid squad or unit index. */
int pl_squad_unit_move_interval(const pl_squad* squad, size_t index);
/* Sets self-propelled grid steps per eligible tick (1-4). */
int pl_squad_set_unit_move_speed(pl_squad* squad, int32_t unit_id, int32_t steps);
/* Returns 0 for an invalid squad or unit index. */
int pl_squad_unit_move_speed(const pl_squad* squad, size_t index);
int pl_squad_step(pl_squad* squad);
int pl_squad_set_movement_rule(pl_squad* squad, pl_rts_movement movement);
int pl_squad_set_avoidance(pl_squad* squad, pl_rts_avoidance avoidance);
uint64_t pl_squad_tick(const pl_squad* squad);
size_t pl_squad_size(const pl_squad* squad);
int pl_squad_unit_at(const pl_squad* squad, size_t index, pl_unit_state* state);
int pl_squad_path_at(const pl_squad* squad, size_t unit, size_t index, pl_point* point);

#ifdef __cplusplus
}
#endif
#endif
