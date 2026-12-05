#include "pathlab/pathlab.h"
#include "pathlab/pathlab.hpp"

#include <cstdio>
#include <stdexcept>

namespace pl = pathlab;

struct pl_grid { pl::Grid value; };
struct pl_result { pl::SearchResult value; };
struct pl_hierarchy { pl::Hierarchy value; };
struct pl_rts_map { std::shared_ptr<pl::RtsMap> value; };
struct pl_squad {
    std::shared_ptr<pl::RtsMap> map;
    pl::Squad value;
};

namespace {
thread_local char error[256]{};

template<class T, class F>
T guarded(T fallback, F operation) noexcept {
    error[0] = 0;
    try {
        return operation();
    } catch (const std::exception& failure) {
        std::snprintf(error, sizeof error, "%s", failure.what());
    } catch (...) {
        std::snprintf(error, sizeof error, "%s", "Unknown PathLab failure");
    }
    return fallback;
}

template<class T> T& checked(T* handle) {
    if (!handle) throw std::invalid_argument("Null PathLab argument");
    return *handle;
}

pl::Point convert(pl_point p) { return {p.x, p.y, p.z}; }
pl_point convert(pl::Point p) { return {p.x, p.y, p.z}; }

std::function<void(const pl::Event&)> event_hook(pl_event_fn callback, void* user) {
    if (!callback) return {};
    return [callback, user](const pl::Event& event) {
        callback({static_cast<pl_event_type>(event.type), event.cell, event.parent, event.cost}, user);
    };
}

pl::SearchOptions options_from(const pl_options* source) {
    pl::SearchOptions options;
    if (!source) return options;
    options.algorithm = static_cast<pl::Algorithm>(source->algorithm);
    options.max_expanded = source->max_expanded;
    options.on_event = event_hook(source->event, source->user);
    return options;
}

pl::HierarchyOptions convert(pl_hierarchy_options options) {
    return {options.sector_size, static_cast<pl::HpaPortals>(options.hpa_portals),
            options.hpa_wide_entrance, options.hpa_portal_stride,
            static_cast<pl::MmaRepresentative>(options.mma_representative), static_cast<pl::MmaCrossing>(options.mma_crossing)};
}

pl::RtsOptions options_from(const pl_rts_options* options) {
    return options ? pl::RtsOptions{static_cast<pl::RtsAlgorithm>(options->algorithm), convert(options->hierarchy),
                                    options->max_expanded, options->incremental_hierarchy != 0} :
                     pl::RtsOptions{};
}
} // namespace

const char* pl_last_error(void) { return error; }

pl_grid* pl_grid_create(int32_t width, int32_t height, int32_t depth) {
    return guarded<pl_grid*>(nullptr, [&] { return new pl_grid{pl::Grid(width, height, depth)}; });
}
pl_grid* pl_grid_with_clearance(const pl_grid* grid, int32_t radius) {
    return guarded<pl_grid*>(nullptr, [&] { return new pl_grid{checked(grid).value.with_clearance(radius)}; });
}
pl_grid* pl_grid_with_footprint(const pl_grid* grid, int32_t side) {
    return guarded<pl_grid*>(nullptr, [&] { return new pl_grid{checked(grid).value.with_footprint(side)}; });
}
void pl_grid_destroy(pl_grid* grid) { delete grid; }
int32_t pl_grid_id(const pl_grid* grid, pl_point point) { return grid ? grid->value.id(convert(point)) : -1; }
int pl_grid_set_blocked(pl_grid* grid, pl_point point, int blocked) {
    return guarded(0, [&] { checked(grid).value.set_blocked(convert(point), blocked != 0); return 1; });
}
pl_result* pl_grid_search(const pl_grid* grid, pl_point start, pl_point goal, const pl_options* options) {
    return guarded<pl_result*>(nullptr, [&] {
        return new pl_result{pl::search(checked(grid).value, convert(start), convert(goal), options_from(options))};
    });
}
void pl_result_destroy(pl_result* result) { delete result; }
pl_search_status pl_result_status(const pl_result* result) {
    return result ? static_cast<pl_search_status>(result->value.status) : PL_UNREACHABLE;
}
uint32_t pl_result_cost(const pl_result* result) { return result ? result->value.cost : UINT32_MAX; }
pl_stats pl_result_stats(const pl_result* result) {
    if (!result) return {};
    const auto& stats = result->value.stats;
    return {stats.expanded, stats.scanned, stats.jumps, stats.abstract_expanded, stats.refined};
}
size_t pl_result_path_size(const pl_result* result) { return result ? result->value.path.size() : 0; }
int pl_result_path_at(const pl_result* result, size_t index, pl_point* point) {
    if (!point || index >= pl_result_path_size(result)) return 0;
    *point = convert(result->value.path[index]);
    return 1;
}
uint32_t pl_result_distance(const pl_result* result, int32_t cell) {
    return result && cell >= 0 && size_t(cell) < result->value.distances.size() ? result->value.distances[cell] : UINT32_MAX;
}
int32_t pl_result_next(const pl_result* result, int32_t cell) {
    return result && cell >= 0 && size_t(cell) < result->value.next.size() ? result->value.next[cell] : -1;
}
pl_hierarchy* pl_hierarchy_create(const pl_grid* grid, pl_abstraction method, int32_t sector_size) {
    return guarded<pl_hierarchy*>(nullptr, [&] {
        return new pl_hierarchy{pl::Hierarchy(checked(grid).value, static_cast<pl::Abstraction>(method), sector_size)};
    });
}
pl_hierarchy_options pl_hierarchy_default_options(void) {
    const pl::HierarchyOptions options;
    return {options.sector_size, static_cast<pl_hpa_portals>(options.hpa_portals), options.hpa_wide_entrance,
            options.hpa_portal_stride, static_cast<pl_mma_representative>(options.mma_representative),
            static_cast<pl_mma_crossing>(options.mma_crossing)};
}
pl_hierarchy* pl_hierarchy_create_with_options(const pl_grid* grid, pl_abstraction method,
                                              const pl_hierarchy_options* source) {
    return guarded<pl_hierarchy*>(nullptr, [&] {
        const auto options = source ? *source : pl_hierarchy_default_options();
        return new pl_hierarchy{pl::Hierarchy(checked(grid).value, static_cast<pl::Abstraction>(method), convert(options))};
    });
}
void pl_hierarchy_destroy(pl_hierarchy* hierarchy) { delete hierarchy; }
size_t pl_hierarchy_node_count(const pl_hierarchy* hierarchy) { return hierarchy ? hierarchy->value.node_count() : 0; }
size_t pl_hierarchy_edge_count(const pl_hierarchy* hierarchy) { return hierarchy ? hierarchy->value.edge_count() : 0; }
pl_result* pl_hierarchy_search(const pl_hierarchy* hierarchy, pl_point start, pl_point goal,
                               uint64_t budget, pl_event_fn event, void* user) {
    return guarded<pl_result*>(nullptr, [&] {
        return new pl_result{checked(hierarchy).value.find(convert(start), convert(goal), budget, event_hook(event, user))};
    });
}
pl_rts_map* pl_rts_create(int32_t width, int32_t height) {
    return guarded<pl_rts_map*>(nullptr, [&] { return new pl_rts_map{std::make_shared<pl::RtsMap>(width, height)}; });
}
void pl_rts_destroy(pl_rts_map* map) { delete map; }
int pl_rts_set_tile(pl_rts_map* map, pl_point point, pl_tile tile) {
    return guarded(0, [&] {
        checked(map).value->set_tile(convert(point), {tile.height, tile.ramp != 0, tile.ground_blocked != 0, tile.air_blocked != 0});
        return 1;
    });
}
int pl_rts_set_footprint(pl_rts_map* map, int32_t key, const pl_point* cells, size_t count, int ground, int air) {
    return guarded(0, [&] {
        std::vector<pl::Point> points;
        for (size_t i = 0; i < count; ++i) points.push_back(convert(checked(cells ? cells + i : nullptr)));
        checked(map).value->set_footprint(key, points, ground != 0, air != 0);
        return 1;
    });
}
int pl_rts_remove_footprint(pl_rts_map* map, int32_t key) {
    return guarded(0, [&] { checked(map).value->remove_footprint(key); return 1; });
}
pl_result* pl_rts_search(const pl_rts_map* map, pl_layer layer, int32_t radius,
                         pl_point start, pl_point goal, const pl_options* options) {
    return guarded<pl_result*>(nullptr, [&] {
        const auto graph = checked(map).value->graph(static_cast<pl::Layer>(layer), radius);
        return new pl_result{pl::search(*graph, convert(start), convert(goal), options_from(options))};
    });
}
pl_squad* pl_squad_create(pl_rts_map* map, const pl_unit* units, size_t count) {
    return pl_squad_create_with_options(map, units, count, nullptr);
}
pl_rts_options pl_rts_default_options(void) { return {PL_RTS_ASTAR, pl_hierarchy_default_options(), 0, 0}; }
pl_result* pl_rts_route(const pl_rts_map* map, pl_layer layer, int32_t radius, pl_point start,
                       pl_point goal, const pl_rts_options* options) {
    return guarded<pl_result*>(nullptr, [&] {
        return new pl_result{checked(map).value->route(convert(start), convert(goal), static_cast<pl::Layer>(layer),
                                                       radius, options_from(options))};
    });
}
pl_squad* pl_squad_create_with_options(pl_rts_map* map, const pl_unit* units, size_t count, const pl_rts_options* options) {
    return guarded<pl_squad*>(nullptr, [&] {
        std::vector<pl::Unit> specs;
        for (size_t i = 0; i < count; ++i) {
            const auto unit = checked(units ? units + i : nullptr);
            specs.push_back({unit.id, convert(unit.position), static_cast<pl::Layer>(unit.layer), unit.radius, unit.footprint_side});
        }
        const auto owner = checked(map).value;
        return new pl_squad{owner, pl::Squad(*owner, std::move(specs), options_from(options))};
    });
}
void pl_squad_destroy(pl_squad* squad) { delete squad; }
int pl_squad_command(pl_squad* squad, pl_point point) {
    return guarded(0, [&] { checked(squad).value.command(convert(point)); return 1; });
}
int pl_squad_command_selected(pl_squad* squad, pl_point point, const int32_t* unit_ids, size_t count) {
    return guarded(0, [&] {
        if (!unit_ids && count) throw std::invalid_argument("Null selected units");
        std::vector<int32_t> selected;
        if (count) selected.assign(unit_ids, unit_ids + count);
        checked(squad).value.command(convert(point), selected);
        return 1;
    });
}
int pl_squad_step(pl_squad* squad) {
    return guarded(0, [&] { checked(squad).value.step(); return 1; });
}
int pl_squad_set_movement_rule(pl_squad* squad, pl_rts_movement movement) {
    return guarded(0, [&] {
        checked(squad).value.set_movement_rule(static_cast<pl::RtsMovement>(movement));
        return 1;
    });
}
int pl_squad_set_avoidance(pl_squad* squad, pl_rts_avoidance avoidance) {
    return guarded(0, [&] {
        checked(squad).value.set_avoidance(static_cast<pl::RtsAvoidance>(avoidance));
        return 1;
    });
}
int pl_squad_set_unit_footprint(pl_squad* squad, int32_t unit_id, int32_t side) {
    return guarded(0, [&] {
        if (!checked(squad).value.set_unit_footprint(unit_id, side)) {
            throw std::invalid_argument("Unit footprint does not fit or unit is unknown");
        }
        return 1;
    });
}
uint64_t pl_squad_tick(const pl_squad* squad) { return squad ? squad->value.tick() : 0; }
size_t pl_squad_size(const pl_squad* squad) { return squad ? squad->value.units().size() : 0; }
int pl_squad_unit_at(const pl_squad* squad, size_t index, pl_unit_state* state) {
    if (!state || index >= pl_squad_size(squad)) return 0;
    const auto& source = squad->value.units()[index];
    const auto& unit = source.unit;
    *state = {{unit.id, convert(unit.position), static_cast<pl_layer>(unit.layer), unit.radius, unit.footprint_side},
              source.goal.has_value(), convert(source.goal.value_or(pl::Point{})), source.path.size()};
    return 1;
}
int pl_squad_path_at(const pl_squad* squad, size_t unit, size_t index, pl_point* point) {
    if (!point || unit >= pl_squad_size(squad)) return 0;
    const auto& path = squad->value.units()[unit].path;
    if (index >= path.size()) return 0;
    *point = convert(path[index]);
    return 1;
}
