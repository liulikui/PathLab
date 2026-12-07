#include "pathlab/pathlab.h"
#include "pathlab/pathlab.hpp"

#include <cstdio>
#include <stdexcept>
#include <variant>

namespace pl = pathlab;

const char* pathlab::version() noexcept { return PATHLAB_VERSION_STRING; }
const char* pathlab::commit_sha() noexcept { return PATHLAB_COMMIT_SHA; }
const char* pl_version(void) { return pathlab::version(); }
const char* pl_commit_sha(void) { return pathlab::commit_sha(); }

struct pl_grid { pl::Grid value; };
struct pl_result { pl::SearchResult value; };
struct pl_hierarchy { pl::Hierarchy value; };
struct pl_static_index { std::variant<pl::JpsPlus, pl::CompressedPathDatabase, pl::ContractionHierarchy, pl::SubgoalGraph> value; };
struct pl_incremental { pl::IncrementalGridSearch value; };
struct pl_annotated { pl::AnnotatedHierarchy value; };
struct pl_multi_result { pl::MultiAgentResult value; };
struct pl_navigation_mesh { pl::NavigationMesh value; };
struct pl_continuous_result { pl::ContinuousRoute value; };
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
pl_static_index* pl_static_index_create(const pl_grid* grid, pl_algorithm algorithm) {
    return guarded<pl_static_index*>(nullptr, [&] {
        const auto& map = checked(grid).value;
        switch (algorithm) {
            case PL_JPS_PLUS: return new pl_static_index{pl::JpsPlus(map)};
            case PL_CPD: return new pl_static_index{pl::CompressedPathDatabase(map)};
            case PL_CONTRACTION: return new pl_static_index{pl::ContractionHierarchy(map)};
            case PL_SUBGOAL: return new pl_static_index{pl::SubgoalGraph(map)};
            default: throw std::invalid_argument("Invalid static index algorithm");
        }
    });
}
int pl_static_index_prepare(pl_static_index* index, pl_point goal) {
    return guarded(0, [&] {
        if (auto* cpd = std::get_if<pl::CompressedPathDatabase>(&checked(index).value)) cpd->prepare(convert(goal));
        return 1;
    });
}
pl_result* pl_static_index_search(pl_static_index* index, pl_point start, pl_point goal, const pl_options* options) {
    return guarded<pl_result*>(nullptr, [&] {
        return std::visit([&](auto& value) {
            return new pl_result{value.find(convert(start), convert(goal), options_from(options))};
        }, checked(index).value);
    });
}
void pl_static_index_destroy(pl_static_index* index) { delete index; }

pl_incremental* pl_incremental_create(const pl_grid* grid, pl_point start, pl_point goal, pl_algorithm algorithm) {
    return guarded<pl_incremental*>(nullptr, [&] {
        return new pl_incremental{pl::IncrementalGridSearch(checked(grid).value, convert(start), convert(goal),
                                                          static_cast<pl::Algorithm>(algorithm))};
    });
}
int pl_incremental_set_blocked(pl_incremental* search, pl_point point, int blocked) {
    return guarded(0, [&] { checked(search).value.set_blocked(convert(point), blocked != 0); return 1; });
}
int pl_incremental_move_start(pl_incremental* search, pl_point point) {
    return guarded(0, [&] { checked(search).value.move_start(convert(point)); return 1; });
}
pl_result* pl_incremental_search(pl_incremental* search, const pl_options* options) {
    return guarded<pl_result*>(nullptr, [&] { return new pl_result{checked(search).value.find(options_from(options))}; });
}
void pl_incremental_destroy(pl_incremental* search) { delete search; }

pl_annotated* pl_annotated_create(const pl_grid* grid, const int32_t* footprints, size_t count,
                                  const pl_hierarchy_options* options) {
    return guarded<pl_annotated*>(nullptr, [&] {
        if (!footprints || !count || count > 7) throw std::invalid_argument("Invalid footprint profiles");
        return new pl_annotated{pl::AnnotatedHierarchy(checked(grid).value, {footprints, footprints + count},
                                  convert(options ? *options : pl_hierarchy_default_options()))};
    });
}
pl_result* pl_annotated_search(const pl_annotated* index, pl_point start, pl_point goal, int32_t side,
                               const pl_options* options) {
    return guarded<pl_result*>(nullptr, [&] {
        return new pl_result{checked(index).value.find(convert(start), convert(goal), side, options_from(options))};
    });
}
void pl_annotated_destroy(pl_annotated* index) { delete index; }

pl_multi_result* pl_plan_agents(const pl_grid* grid, const pl_multi_agent* agents, size_t count,
                                 const pl_multi_options* options) {
    return guarded<pl_multi_result*>(nullptr, [&] {
        if (!agents || !count || count > 16) throw std::invalid_argument("Invalid MAPF agents");
        std::vector<pl::MultiAgentRequest> requests;
        for (size_t i = 0; i < count; ++i)
            requests.push_back({convert(agents[i].start), convert(agents[i].goal), agents[i].footprint_side});
        const auto config = options ? pl::MultiAgentOptions{static_cast<pl::MultiAgentAlgorithm>(options->algorithm),
                                         options->max_iterations, options->max_assignments} : pl::MultiAgentOptions{};
        return new pl_multi_result{pl::plan_agents(checked(grid).value, requests, config)};
    });
}
pl_search_status pl_multi_status(const pl_multi_result* result) {
    return result ? static_cast<pl_search_status>(result->value.status) : PL_UNREACHABLE;
}
size_t pl_multi_frame_count(const pl_multi_result* result) { return result ? result->value.frames.size() : 0; }
int pl_multi_position_at(const pl_multi_result* result, size_t frame, size_t agent, pl_point* output) {
    if (!output || frame >= pl_multi_frame_count(result) || agent >= result->value.frames[frame].size()) return 0;
    *output = convert(result->value.frames[frame][agent]);
    return 1;
}
void pl_multi_result_destroy(pl_multi_result* result) { delete result; }

pl_navigation_mesh* pl_navigation_mesh_from_grid(const pl_grid* clearance, int merge_rows) {
    return guarded<pl_navigation_mesh*>(nullptr, [&] {
        return new pl_navigation_mesh{pl::NavigationMesh::from_grid(checked(clearance).value, merge_rows != 0)};
    });
}
pl_navigation_mesh* pl_navigation_mesh_create(const pl_navigation_point* vertices, size_t vertex_count,
  const size_t* indices, size_t index_count, const size_t* offsets, size_t polygon_count) {
    return guarded<pl_navigation_mesh*>(nullptr, [&] {
        if (!vertices || !indices || !offsets || !polygon_count || offsets[0] != 0 || offsets[polygon_count] != index_count)
            throw std::invalid_argument("Invalid navigation mesh buffers");
        std::vector<pl::NavigationPoint> points;
        std::vector<std::vector<size_t>> polygons;
        points.reserve(vertex_count);
        polygons.reserve(polygon_count);
        for (size_t i = 0; i < vertex_count; ++i) points.push_back({vertices[i].x, vertices[i].y});
        for (size_t i = 0; i < polygon_count; ++i) {
            if (offsets[i] > offsets[i + 1] || offsets[i + 1] > index_count)
                throw std::invalid_argument("Invalid polygon offset");
            polygons.emplace_back(indices + offsets[i], indices + offsets[i + 1]);
        }
        return new pl_navigation_mesh{pl::NavigationMesh(points, polygons)};
    });
}
pl_continuous_result* pl_navigation_search(const pl_navigation_mesh* mesh, pl_navigation_point start,
                                          pl_navigation_point goal, uint64_t budget) {
    return guarded<pl_continuous_result*>(nullptr, [&] {
        return new pl_continuous_result{checked(mesh).value.find({start.x, start.y}, {goal.x, goal.y}, budget)};
    });
}
void pl_navigation_mesh_destroy(pl_navigation_mesh* mesh) { delete mesh; }
pl_search_status pl_continuous_status(const pl_continuous_result* result) {
    return result ? static_cast<pl_search_status>(result->value.status) : PL_UNREACHABLE;
}
double pl_continuous_length(const pl_continuous_result* result) { return result ? result->value.length : 0; }
size_t pl_continuous_path_size(const pl_continuous_result* result) { return result ? result->value.path.size() : 0; }
int pl_continuous_path_at(const pl_continuous_result* result, size_t index, pl_navigation_point* output) {
    if (!output || index >= pl_continuous_path_size(result)) return 0;
    const auto point = result->value.path[index];
    *output = {point.x, point.y};
    return 1;
}
void pl_continuous_result_destroy(pl_continuous_result* result) { delete result; }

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
int pl_squad_set_unit_move_interval(pl_squad* squad, int32_t unit_id, int32_t ticks) {
    return guarded(0, [&] {
        if (!checked(squad).value.set_unit_move_interval(unit_id, ticks)) {
            throw std::invalid_argument("Move interval must be 1-4 ticks for a known unit");
        }
        return 1;
    });
}
uint64_t pl_squad_tick(const pl_squad* squad) { return squad ? squad->value.tick() : 0; }
size_t pl_squad_size(const pl_squad* squad) { return squad ? squad->value.units().size() : 0; }
int pl_squad_unit_move_interval(const pl_squad* squad, size_t index) {
    return index < pl_squad_size(squad) ? squad->value.units()[index].unit.move_interval : 0;
}
int pl_squad_set_unit_move_speed(pl_squad* squad, int32_t unit_id, int32_t steps) {
    return guarded(0, [&] {
        if (!checked(squad).value.set_unit_move_speed(unit_id, steps)) {
            throw std::invalid_argument("Move speed must be 1-4 steps for a known unit");
        }
        return 1;
    });
}
int pl_squad_unit_move_speed(const pl_squad* squad, size_t index) {
    return index < pl_squad_size(squad) ? squad->value.units()[index].unit.move_speed : 0;
}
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
