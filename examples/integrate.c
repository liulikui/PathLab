#include <pathlab/pathlab.h>
#include "lab_tasks.h"
#include <stdio.h>

int pathlab_example_c(pathlab_lab_write write, void* user) {
    const pl_point start = {1, 2, 0}, goal = {10, 6, 0}, obstacle = {5, 4, 0};
    const pl_options options = {PL_JPS, 0, NULL, NULL};
    pl_grid* grid = pl_grid_create(12, 8, 1);
    pl_result* route = NULL;
    int status = 1;
    char line[320];

    if (!grid || !pl_grid_set_blocked(grid, obstacle, 1)) {
        snprintf(line, sizeof line, "Grid setup failed: %s\n", pl_last_error());
        write(line, user);
        goto cleanup;
    }
    route = pl_grid_search(grid, start, goal, &options);
    if (!route) {
        snprintf(line, sizeof line, "Search failed: %s\n", pl_last_error());
        write(line, user);
        goto cleanup;
    }
    if (pl_result_status(route) != PL_FOUND) {
        write("No route to goal\n", user);
        goto cleanup;
    }

    snprintf(line, sizeof line, "JPS via the C API: cost=%lu\n", (unsigned long)pl_result_cost(route));
    write(line, user);
    for (size_t i = 0; i < pl_result_path_size(route); ++i) {
        pl_point p;
        if (!pl_result_path_at(route, i, &p)) goto cleanup;
        snprintf(line, sizeof line, " (%ld,%ld)", (long)p.x, (long)p.y);
        write(line, user);
    }
    write("\n", user);
    status = 0;

cleanup:
    pl_result_destroy(route);
    pl_grid_destroy(grid);
    return status;
}
