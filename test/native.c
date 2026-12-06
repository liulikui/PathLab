#include "pathlab/pathlab.h"
#include "lab_tasks.h"

static void count_event(pl_event event, void* context) {
    if (event.type == PL_EXPAND) ++*(int*)context;
}

int pathlab_test_c(pathlab_lab_write write, void* user) {
    pl_memory_usage before, during, after;
    if (!pl_set_allocator(NULL) || !pl_get_memory_usage(PL_MEMORY_GRID, &before)) return 1;
    pl_grid* grid = pl_grid_create(10, 10, 1);
    pl_point start = {0, 0, 0}, goal = {9, 9, 0};
    int expanded = 0;
    pl_options options = {PL_JPS, 0, count_event, &expanded};
    pl_result* result = pl_grid_search(grid, start, goal, &options);
    pl_point last = {0, 0, 0};
    int ok = pl_result_status(result) == PL_FOUND && pl_result_cost(result) == 126 &&
        expanded == 2 && pl_result_path_size(result) == 10 &&
        pl_result_path_at(result, 9, &last) && last.x == 9 && last.y == 9;
    ok = ok && pl_get_memory_usage(PL_MEMORY_GRID, &during) && during.bytes == before.bytes + 16;
    pl_result_destroy(result);
    pl_hierarchy_options hierarchy_options = pl_hierarchy_default_options();
    hierarchy_options.sector_size = 4;
    hierarchy_options.mma_crossing = PL_CROSSING_MEDIAN;
    pl_hierarchy* hierarchy = pl_hierarchy_create_with_options(grid, PL_MMA, &hierarchy_options);
    pl_grid_destroy(grid);
    result = pl_hierarchy_search(hierarchy, start, goal, 0, 0, 0);
    ok = ok && pl_hierarchy_node_count(hierarchy) == 9 &&
        pl_result_status(result) == PL_FOUND && pl_result_stats(result).abstract_expanded > 0;
    pl_result_destroy(result);
    pl_hierarchy_destroy(hierarchy);
    ok = ok && pl_get_memory_usage(PL_MEMORY_GRID, &after) && after.bytes == before.bytes;

    grid = pl_grid_create(10, 10, 1);
    pl_static_index* static_index = pl_static_index_create(grid, PL_CPD);
    ok = ok && pl_static_index_prepare(static_index, goal);
    result = pl_static_index_search(static_index, start, goal, NULL);
    ok = ok && pl_result_status(result) == PL_FOUND && pl_result_cost(result) == 126;
    pl_result_destroy(result);
    pl_static_index_destroy(static_index);

    pl_incremental* incremental = pl_incremental_create(grid, start, goal, PL_DSTAR_LITE);
    pl_point moved = {1, 1, 0};
    ok = ok && pl_incremental_move_start(incremental, moved) && pl_incremental_set_blocked(incremental, start, 1);
    result = pl_incremental_search(incremental, NULL);
    ok = ok && pl_result_status(result) == PL_FOUND && pl_result_cost(result) == 112;
    pl_result_destroy(result);
    pl_incremental_destroy(incremental);

    const int32_t footprints[] = {1, 2};
    pl_annotated* annotated = pl_annotated_create(grid, footprints, 2, NULL);
    result = pl_annotated_search(annotated, start, goal, 1, NULL);
    ok = ok && pl_result_status(result) == PL_FOUND;
    pl_result_destroy(result);
    pl_annotated_destroy(annotated);
    const pl_multi_agent agents[] = {{start, goal, 1}};
    pl_multi_result* multi = pl_plan_agents(grid, agents, 1, NULL);
    ok = ok && pl_multi_status(multi) == PL_FOUND && pl_multi_position_at(multi, 9, 0, &last) && last.x == 9;
    pl_multi_result_destroy(multi);

    pl_navigation_mesh* mesh = pl_navigation_mesh_from_grid(grid, 1);
    const pl_navigation_point a = {.5, .5}, b = {9.5, 9.5};
    pl_navigation_point endpoint;
    pl_continuous_result* continuous = pl_navigation_search(mesh, a, b, 0);
    ok = ok && pl_continuous_status(continuous) == PL_FOUND &&
        pl_continuous_path_size(continuous) == 2 && pl_continuous_path_at(continuous, 1, &endpoint) && endpoint.x == 9.5;
    pl_continuous_result_destroy(continuous);
    pl_navigation_mesh_destroy(mesh);
    pl_grid_destroy(grid);

    pl_rts_map* map = pl_rts_create(10, 10);
    pl_unit unit = {1, start, PL_GROUND, 0};
    pl_rts_options rts_options = pl_rts_default_options();
    rts_options.algorithm = PL_RTS_THETA;
    result = pl_rts_route(map, PL_GROUND, 0, start, goal, &rts_options);
    ok = ok && pl_result_status(result) == PL_FOUND && pl_result_cost(result) == 126;
    pl_result_destroy(result);
    pl_squad* squad = pl_squad_create_with_options(map, &unit, 1, &rts_options);
    pl_rts_destroy(map);
    ok = ok && pl_squad_set_avoidance(squad, PL_RTS_LOCAL_REPAIR) &&
        pl_squad_set_movement_rule(squad, PL_RTS_PIBT) && pl_squad_command(squad, goal) &&
        pl_squad_unit_move_interval(squad, 0) == 1 && pl_squad_set_unit_move_interval(squad, 1, 3) &&
        pl_squad_unit_move_interval(squad, 0) == 3 && !pl_squad_set_unit_move_interval(squad, 1, 5) &&
        pl_squad_unit_move_interval(squad, 1) == 0 &&
        pl_squad_unit_move_speed(squad, 0) == 1 && pl_squad_set_unit_move_speed(squad, 1, 4) &&
        pl_squad_unit_move_speed(squad, 0) == 4 && !pl_squad_set_unit_move_speed(squad, 1, 5) &&
        pl_squad_step(squad) && pl_squad_tick(squad) == 1;
    pl_squad_destroy(squad);
    if (!ok) {
        write("PathLab C API tests failed\n", user);
        return 1;
    }
    write("PathLab C API tests passed: grid, hierarchy, incremental, MAPF, navigation mesh and RTS\n", user);
    return 0;
}
