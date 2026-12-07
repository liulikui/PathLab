#include "pathlab/pathlab.hpp"
#include "lab_tasks.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>

using namespace pathlab;

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void allocator_test() {
    struct Traffic { std::size_t allocated = 0, freed = 0; } traffic;
    const auto grid_kind = static_cast<std::size_t>(MemoryKind::grid);
    const auto before = memory_usage()[grid_kind];
    require(set_allocator({
        [](std::size_t bytes, std::size_t alignment, void* state) -> void* {
            auto* ptr = ::operator new(bytes, std::align_val_t(alignment), std::nothrow);
            if (ptr) ++static_cast<Traffic*>(state)->allocated;
            return ptr;
        },
        [](void* ptr, std::size_t, std::size_t alignment, void* state) {
            ++static_cast<Traffic*>(state)->freed;
            ::operator delete(ptr, std::align_val_t(alignment));
        },
        &traffic
    }), "Allocator registration failed");
    {
        const Grid grid(128, 128);
        const auto live = memory_usage()[grid_kind];
        set_allocator();
        require(traffic.allocated == 3 && live.bytes - before.bytes == 6144,
                "Packed grid allocations were not reported");
    }
    require(traffic.freed == traffic.allocated && memory_usage()[grid_kind].bytes == before.bytes,
            "An allocation did not retain its original deallocator");
}

void check_path(const Graph& grid, const SearchResult& result) {
    Cost cost = 0;
    for (std::size_t i = 1; i < result.path.size(); ++i) {
        const auto edges = grid.neighbors(grid.id(result.path[i - 1]));
        const auto next = grid.id(result.path[i]);
        const auto edge = std::find_if(edges.begin(), edges.end(), [&](Edge edge) { return edge.cell == next; });
        require(edge != edges.end(), "Illegal path edge");
        cost += edge->cost;
    }
    require(cost == result.cost, "Path does not match reported cost");
}

void grid_tests() {
    std::uint32_t seed = 32;
    auto rng = [&] { return seed = seed * 1664525u + 1013904223u; };
    for (int i = 0; i < 2500; ++i) {
        Grid grid(19, 14);
        const auto start = grid.point(rng() % grid.size()), goal = grid.point(rng() % grid.size());
        for (auto cell = 0; cell < grid.size(); ++cell) {
            if (cell != grid.id(start) && cell != grid.id(goal) && rng() % 100 < unsigned(i % 49)) {
                grid.set_blocked(grid.point(cell));
            }
        }
        const auto expected = search(grid, start, goal, {Algorithm::dijkstra});
        for (auto algorithm : {Algorithm::astar, Algorithm::jps, Algorithm::flow}) {
            const auto result = search(grid, start, goal, {algorithm});
            require(result.status == expected.status && result.cost == expected.cost, "Grid searches disagree");
            if (result.status == SearchStatus::found) check_path(grid, result);
        }
        if (i < 400) {
            for (auto method : {Abstraction::hpa, Abstraction::mma}) {
                const Hierarchy hierarchy(grid, method, 4 + 2 * (i % 5));
                const auto route = hierarchy.find(start, goal);
                require(route.status == expected.status, "Hierarchy lost a connected component");
                if (route.status == SearchStatus::found) {
                    require(route.cost >= expected.cost, "Hierarchy underreported path cost");
                    check_path(grid, route);
                }
            }
        }
    }
    Grid voxel(4, 4, 4);
    voxel.set_blocked({1, 0, 0});
    require(voxel.neighbor(0, 1, 1, 1) == no_cell, "Voxel corner was cut");
    require(search(voxel, {}, {3, 3, 3}).cost == search(voxel, {}, {3, 3, 3}, {Algorithm::flow}).cost,
            "Voxel searches disagree");
    const auto stopped = search(voxel, {}, {3, 3, 3}, {Algorithm::astar, 1});
    require(stopped.status == SearchStatus::budget_exhausted && stopped.stats.expanded == 1, "Budget ignored");

    Grid indexed(141, 135);
    for (int i = 1; i < 128; ++i) {
        indexed.set_blocked({64, i}, i < 50 || i > 61);
        indexed.set_blocked({i, 65}, i < 70 || i > 85);
    }
    for (int i = 0; i < 48; ++i) {
        const auto start = indexed.point(rng() % indexed.size()), goal = indexed.point(rng() % indexed.size());
        if (!indexed.open(indexed.id(start)) || !indexed.open(indexed.id(goal))) continue;
        const auto fast = search(indexed, start, goal, {Algorithm::jps});
        const auto scalar = search(indexed, start, goal, {Algorithm::jps, 0, [](const Event&) {}});
        require(fast.cost == scalar.cost && fast.stats.scanned == scalar.stats.scanned &&
            fast.stats.expanded == scalar.stats.expanded, "Bitset scans differ from scalar JPS");
        if (fast.status == SearchStatus::found) check_path(indexed, fast);
    }
}

void rts_tests() {
    RtsMap map(14, 8);
    for (int y = 0; y < 8; ++y) {
        for (int x = 7; x < 14; ++x) map.set_tile({x, y}, {1, y >= 2 && y <= 5});
    }
    const Point start{2, 3}, goal{11, 3};
    auto play = [&](bool reverse) {
        std::vector<Unit> units{{6, start}, {2, {2, 4}}, {3, start, Layer::air}};
        if (reverse) std::reverse(units.begin(), units.end());
        Squad squad(map, units);
        squad.command(goal);
        std::vector<Cell> positions;
        for (int tick = 0; tick < 24; ++tick) {
            if (tick == 2) map.set_footprint(1, {{5, 2}, {5, 3}, {5, 4}});
            squad.step();
            for (const auto& unit : squad.units()) positions.push_back(map.grid().id(unit.unit.position));
            require(positions[positions.size() - 1] != positions[positions.size() - 3], "Ground units overlap");
        }
        for (const auto& unit : squad.units()) {
            require(unit.goal && map.grid().id(*unit.goal) == map.grid().id(unit.unit.position), "Squad did not arrive");
        }
        map.remove_footprint(1);
        return positions;
    };
    const auto first = play(false);
    require(first == play(true), "Squad replay differs");
}

void hierarchy_options_test() {
    Grid grid(32, 16);
    const Point start{1, 2}, goal{30, 14};
    HierarchyOptions settings{8};
    const Hierarchy baseline(grid, Abstraction::hpa, settings);
    settings.hpa_portals = HpaPortals::midpoint;
    const Hierarchy midpoint(grid, Abstraction::hpa, settings);
    settings.hpa_portals = HpaPortals::interval;
    settings.hpa_portal_stride = 2;
    const Hierarchy interval(grid, Abstraction::hpa, settings);
    require(midpoint.node_count() < baseline.node_count() && baseline.node_count() < interval.node_count(),
            "Portal policy did not affect abstraction");
    for (const auto* index : {&baseline, &midpoint, &interval}) check_path(grid, index->find(start, goal));
    require(interval.find(start, goal, 1).status == SearchStatus::budget_exhausted, "Abstract budget ignored");

    Cell sector_center = no_cell, centroid = no_cell;
    const auto trace_origin = [](Cell& origin) {
        return [&origin](const Event& event) { if (origin == no_cell) origin = event.cell; };
    };
    const Hierarchy sectors(grid, Abstraction::mma, settings);
    check_path(grid, sectors.find(start, goal, 0, trace_origin(sector_center)));
    settings.mma_representative = MmaRepresentative::centroid;
    settings.mma_crossing = MmaCrossing::median;
    const Hierarchy regions(grid, Abstraction::mma, settings);
    check_path(grid, regions.find(start, goal, 0, trace_origin(centroid)));
    require(centroid != sector_center, "MMA representative option did not affect the abstract origin");
}

void grid_algorithm_extensions() {
    const Point source{1, 1}, target{27, 19};
    Grid grid(30, 22);
    const auto theta = search(grid, source, target, {Algorithm::theta});
    require(theta.status == SearchStatus::found && theta.path.size() == 2 && theta.cost == 317,
            "Theta* did not return the visible segment");

    IncrementalGridSearch lpa(grid, source, target, Algorithm::lpa);
    IncrementalGridSearch dstar(grid, source, target, Algorithm::dstar_lite);
    require(lpa.find({Algorithm::lpa, 2}).status == SearchStatus::budget_exhausted,
            "LPA* ignored the expansion budget");
    std::uint32_t seed = 2330439047;
    auto rng = [&] { return seed = seed * 1664525u + 1013904223u; };
    for (int i = 0; i < 120; ++i) {
        const auto id = static_cast<Cell>((rng() >> 10) % grid.size());
        if (id != grid.id(source) && id != grid.id(target)) {
            const auto point = grid.point(id);
            const auto block = grid.open(id);
            grid.set_blocked(point, block);
            lpa.set_blocked(point, block);
            dstar.set_blocked(point, block);
        }
        const auto alternate = grid.point((rng() >> 10) % grid.size());
        const auto start = grid.open(grid.id(alternate)) ? alternate : source;
        dstar.move_start(start);
        const auto exact = search(grid, start, target);
        const JpsPlus jump(grid);
        CompressedPathDatabase database(grid, 2);
        database.prepare(target);
        const auto incremental = dstar.find();
        const auto cached_jump = jump.find(start, target);
        const auto compressed = database.find(start, target);
        const auto subgoal = SubgoalGraph(grid).find(start, target);
        const auto contraction = i % 10 ? exact : ContractionHierarchy(grid).find(start, target);
        for (const auto* candidate : {&incremental, &cached_jump, &compressed, &subgoal, &contraction}) {
            require(candidate->status == exact.status && candidate->cost == exact.cost,
                    "An exact grid search disagreed with A*");
            if (candidate->status == SearchStatus::found) check_path(grid, *candidate);
        }
        const auto original = search(grid, source, target);
        const auto repaired = lpa.find();
        require(original.status == repaired.status && original.cost == repaired.cost,
                "LPA* disagreed with A* after a terrain edit");
        if (repaired.status == SearchStatus::found) check_path(grid, repaired);
    }
    require(lpa.find().stats.expanded == 0, "LPA* did not retain its completed search");
    require(dstar.find().stats.expanded == 0, "D* Lite did not retain its completed search");
}

void annotated_and_multi_agent_tests() {
    Grid partition(32, 32);
    for (int y = 0; y < 32; ++y) if (y != 15 && y != 16) partition.set_blocked({15, y});
    const AnnotatedHierarchy shared(partition, {1, 2, 3}, HierarchyOptions{8});
    for (int size = 1; size <= 3; ++size) {
        const auto route = shared.find({4, 15}, {25, 15}, size);
        require((route.status == SearchStatus::found) == (size < 3), "Annotated portal ignored agent footprint");
        if (size < 3) check_path(partition.with_footprint(size), route);
    }

    Grid open(16, 12);
    const std::vector<MultiAgentRequest> agents{{{3, 5}, {11, 5}, 2}, {{11, 5}, {3, 5}, 2}};
    for (const auto algorithm : {MultiAgentAlgorithm::pibt, MultiAgentAlgorithm::lacam, MultiAgentAlgorithm::reservation}) {
        const auto route = plan_agents(open, agents, {algorithm});
        require(route.status == SearchStatus::found, "Cooperative planner did not swap units");
        for (std::size_t tick = 1; tick < route.frames.size(); ++tick) {
            const auto& from = route.frames[tick - 1];
            const auto& to = route.frames[tick];
            for (const int fraction : {0, 1, 2, 3, 4}) {
                const auto dx = (4 - fraction) * (from[0].x - from[1].x) + fraction * (to[0].x - to[1].x);
                const auto dy = (4 - fraction) * (from[0].y - from[1].y) + fraction * (to[0].y - to[1].y);
                require(std::max(std::abs(dx), std::abs(dy)) >= 8, "Cooperative movement overlapped");
            }
        }
    }
    for (int y = 0; y < 9; ++y) open.set_blocked({7, y});
    const auto detour = plan_agents(open, {{{3, 2}, {11, 2}, 1}}, {MultiAgentAlgorithm::pibt, 64, 2048});
    require(detour.status == SearchStatus::found && detour.frames.size() > 8,
            "PIBT could not follow obstacle-aware distances around a wall");
}

void navigation_mesh_tests() {
    Grid map(10, 6);
    for (int y = 1; y <= 3; ++y) map.set_blocked({4, y});
    const auto expected = std::hypot(2.5, 1.5) + 1 + std::hypot(3.5, 1.5);
    for (bool merge_rows : {false, true}) {
        const auto mesh = NavigationMesh::from_grid(map, merge_rows);
        const auto route = mesh.find({1.5, 2.5}, {8.5, 2.5});
        require(route.status == SearchStatus::found && std::abs(route.length - expected) < 1e-8,
                "Interval search missed the shortest route around a rectangular obstacle");
    }
    Grid corner(2, 2);
    corner.set_blocked({0, 1});
    corner.set_blocked({1, 0});
    require(NavigationMesh::from_grid(corner).find({.5, .5}, {1.5, 1.5}).status == SearchStatus::unreachable,
            "Interval search crossed a diagonal-only contact");
    const NavigationMesh mesh({{0, 0}, {4, 0}, {4, 4}, {0, 4}}, {{0, 1, 2}, {0, 2, 3}});
    const auto direct = mesh.find({3, 1}, {1, 3});
    require(direct.status == SearchStatus::found && direct.path.size() == 2 && std::abs(direct.length - std::sqrt(8.0)) < 1e-8,
            "Interval search missed a visible path across a slanted portal");
}

void rts_algorithm_extensions() {
    RtsMap map(128, 128);
    for (int y = 0; y < 76; ++y) map.set_tile({57, y}, {0, false, true, false});
    const Point start{12, 16}, goal{108, 21};
    const std::vector<Unit> roster{{1, start, Layer::ground, 0, 3}};
    for (const auto algorithm : {RtsAlgorithm::theta, RtsAlgorithm::jps_plus, RtsAlgorithm::lpa,
                                  RtsAlgorithm::dstar_lite, RtsAlgorithm::cpd, RtsAlgorithm::contraction,
                                  RtsAlgorithm::subgoal, RtsAlgorithm::haa, RtsAlgorithm::anya, RtsAlgorithm::polyanya}) {
        RtsOptions options;
        options.algorithm = algorithm;
        options.incremental_hierarchy = true;
        options.hierarchy.sector_size = 16;
        Squad squad(map, roster, options);
        squad.command(goal);
        const auto& unit = squad.units().front();
        require(unit.goal && unit.waypoints.size() > 1 && unit.path.empty(), "RTS algorithm did not stage its route");
        for (int i = 0; i < 360 && map.grid().id(unit.unit.position) != map.grid().id(goal); ++i) squad.step();
        require(map.grid().id(unit.unit.position) == map.grid().id(goal), "RTS stage algorithm failed to reach its target");
        require(std::any_of(unit.performance.begin(), unit.performance.end(), [](const auto& entry) {
            return entry.first.find("segment / ") == 0 || entry.first == "Hierarchy::annotated plan";
        }), "RTS algorithm did not run the selected refiner");
        const auto route = map.route(start, goal, Layer::ground, 1, options);
        require(route.status == SearchStatus::found, "RTS route API failed for the selected algorithm");
        check_path(*map.graph(Layer::ground, 1), route);
    }
}

void rts_coordinated_movement_tests() {
    RtsMap map(64, 32);
    const std::vector<Unit> roster{{1, {17, 15}, Layer::ground, 0, 3}, {2, {47, 15}, Layer::ground, 0, 3}};
    for (const auto movement : {RtsMovement::pibt, RtsMovement::lacam, RtsMovement::reservation}) {
        RtsOptions options;
        options.algorithm = RtsAlgorithm::mma;
        options.movement = movement;
        options.hierarchy.sector_size = 16;
        options.incremental_hierarchy = true;
        options.shared_unit_occupancy = true;
        Squad a(map, roster, options);
        options.profile_timeline = true;
        Squad b(map, roster, options);
        for (auto* squad : {&a, &b}) {
            squad->command({52, 15}, {1});
            squad->command({12, 15}, {2});
        }
        for (int i = 0; i < 160; ++i) {
            const auto before = a.units()[0].unit.position, other_before = a.units()[1].unit.position;
            a.step();
            b.step();
            require(a.state_hash() == b.state_hash(), "Profiling changed movement lockstep state");
            const auto after = a.units()[0].unit.position, other_after = a.units()[1].unit.position;
            for (int t = 0; t <= 4; ++t) {
                const auto dx = (4 - t) * (before.x - other_before.x) + t * (after.x - other_after.x);
                const auto dy = (4 - t) * (before.y - other_before.y) + t * (after.y - other_after.y);
                require(std::max(std::abs(dx), std::abs(dy)) >= 12, "RTS movement rule allowed units to cross");
            }
        }
        require(a.units()[0].unit.position.x == 52 && a.units()[1].unit.position.x == 12,
                "RTS movement rule did not resolve a head-on group conflict");
    }
}

void collision_tests() {
    Grid sizes(16, 16);
    sizes.set_blocked({8, 8});
    for (int side = 1; side <= 7; ++side) {
        const auto padded = sizes.with_footprint(side);
        for (Cell id = 0; id < sizes.size(); ++id) {
            const auto p = sizes.point(id);
            bool free = true;
            for (int y = -(side - 1) / 2; y <= side / 2; ++y) {
                for (int x = -(side - 1) / 2; x <= side / 2; ++x) {
                    free &= sizes.open(sizes.id({p.x + x, p.y + y}));
                }
            }
            require(padded.open(id) == free, "Footprint expansion differs from exact occupied cells");
        }
    }
    Grid grid(16, 12);
    RtsMap map(16, 12);
    for (int y = 0; y < 12; ++y) {
        if (y == 5) continue;
        grid.set_blocked({7, y});
        map.set_tile({7, y}, {0, false, true, false});
    }
    const auto inflated = grid.with_clearance(1);
    const Point from{3, 5}, to{12, 5};
    for (auto algorithm : {Algorithm::astar, Algorithm::dijkstra, Algorithm::jps, Algorithm::flow}) {
        require(search(grid, from, to, {algorithm}).status == SearchStatus::found, "One-cell gap should admit small units");
        require(search(inflated, from, to, {algorithm}).status == SearchStatus::unreachable, "Large unit crossed gap");
    }
    for (auto method : {Abstraction::hpa, Abstraction::mma}) {
        require(Hierarchy(inflated, method, 4).find(from, to).status == SearchStatus::unreachable,
                "Hierarchy ignored footprint");
    }
    for (const auto algorithm : {RtsAlgorithm::astar, RtsAlgorithm::dijkstra, RtsAlgorithm::jps,
                                  RtsAlgorithm::flow, RtsAlgorithm::hpa, RtsAlgorithm::mma}) {
        require(map.route(from, to, Layer::ground, 0, {algorithm}).status == SearchStatus::found,
                "RTS planner missed gap");
        require(map.route(from, to, Layer::ground, 1, {algorithm}).status == SearchStatus::unreachable,
                "RTS planner ignored footprint");
    }
    Squad squad(map, {{1, from}, {2, {3, 7}}}, {RtsAlgorithm::jps});
    squad.command(to, {1});
    for (int tick = 0; tick < 20; ++tick) squad.step();
    require(map.grid().id(squad.units()[0].unit.position) == map.grid().id(to), "Selected unit did not arrive");
    require(map.grid().id(squad.units()[1].unit.position) == map.grid().id({3, 7}), "Unselected unit moved");
    const auto even = map.graph(Layer::ground, 0, {}, 2);
    require(even->open(even->id({0, 0})) && !even->open(even->id({15, 11})), "RTS even footprint anchor differs");
    require(search(*even, from, to).status == SearchStatus::unreachable, "Even footprint crossed one-cell gap");
}

void group_move_test() {
    RtsMap map(24, 14);
    for (int y = 0; y < 14; ++y) {
        for (int x = 7; x < 13; ++x) if (y != 6 && y != 7) map.set_tile({x, y}, {0, false, true, false});
    }
    Squad group(map, {{1, {2, 6}, Layer::ground, 0, 2}, {2, {4, 6}, Layer::ground, 0, 2},
                      {3, {6, 6}, Layer::ground, 0, 2}});
    group.command({19, 6}, {3, 1, 2});
    require(group.units().back().goal && group.units().back().goal->x == 19, "Front unit did not get the central slot");
    for (int tick = 0; tick < 45; ++tick) {
        group.step();
        std::set<Cell> claimed;
        for (const auto& state : group.units()) {
            for (Cell cell : map.footprint_cells_side(state.unit.position, 2)) {
                require(claimed.insert(cell).second, "Group movement overlapped footprints");
            }
        }
    }
    for (const auto& state : group.units()) {
        require(state.goal && map.grid().id(*state.goal) == map.grid().id(state.unit.position),
                "Group stalled in the two-cell corridor");
    }
}

void incremental_test() {
    RtsMap map(32, 16);
    for (auto algorithm : {RtsAlgorithm::hpa, RtsAlgorithm::mma}) {
        RtsOptions options;
        options.algorithm = algorithm;
        options.incremental_hierarchy = true;
        options.hierarchy.sector_size = 8;
        Squad units(map, {{1, {2, 5}}, {2, {2, 8}}}, options);
        units.command({28, 7});
        for (const auto& state : units.units()) {
            require(state.path.empty() && state.waypoints.size() > 1, "Command refined the complete path");
        }
        units.step();
        require(std::all_of(units.units().begin(), units.units().end(), [](const auto& state) {
            return state.next_waypoint > 0 && !state.path.empty() &&
                state.next_waypoint < state.waypoints.size();
        }), "Both units should prepare their first segment on the first tick");
        require(map.grid().id(units.units()[0].unit.position) != map.grid().id({2, 5}) &&
                map.grid().id(units.units()[1].unit.position) != map.grid().id({2, 8}),
                "Queueing serialized the first steps of an unobstructed group");
        for (int i = 0; i < 96; ++i) {
            units.step();
            require(map.grid().id(units.units()[0].unit.position) != map.grid().id(units.units()[1].unit.position),
                    "Segmented movement overlapped");
        }
        for (const auto& state : units.units()) {
            require(state.goal && map.grid().id(*state.goal) == map.grid().id(state.unit.position), "Segmented unit did not arrive");
        }
    }
}

void rts_placement_test() {
    RtsMap map(128, 128);
    for (int y = 0; y < 128; ++y) map.set_tile({64, y}, {0, false, true, false});
    RtsOptions options;
    options.algorithm = RtsAlgorithm::mma;
    options.shared_unit_occupancy = true;
    std::vector<Unit> units;
    for (int i = 0; i < 40; ++i)
        units.push_back({i + 1, {8 + 5 * (i % 10), 8 + 5 * (i / 10)}, Layer::ground, 0, 3});
    Squad first(map, units, options), second(map, units, options);
    first.command({50, 60}, {40});
    second.command({50, 60}, {40});
    const auto copies = first.place_units({95, 45}, 39, {39, 38}, true);
    require(copies == std::vector<std::int32_t>{41, 42} &&
            copies == second.place_units({95, 45}, 39, {38, 39}, true), "RTS copies did not receive stable IDs");
    require(first.units().size() == 42 && !first.units()[37].target && !first.units()[38].target &&
            first.units()[39].target && !first.units()[40].target && !first.units()[41].target &&
            map.grid().id(first.units()[40].unit.position) == map.grid().id({90, 45}) &&
            map.grid().id(first.units()[41].unit.position) == map.grid().id({95, 45}),
            "RTS copies were not instantly placed in formation");
    const auto before_wall = first.state_hash();
    require(first.place_units({64, 50}, 40, {40}).empty() && first.state_hash() == before_wall,
            "RTS placement into a wall changed the squad");
    const auto relocated = first.place_units({101, 60}, 40, {40});
    require(relocated == std::vector<std::int32_t>{40} &&
            relocated == second.place_units({101, 60}, 40, {40}) &&
            map.grid().id(first.units()[39].unit.position) == map.grid().id({101, 60}) &&
            !first.units()[39].target && !first.units()[39].goal && first.units()[39].path.empty(),
            "RTS drag did not place immediately across the wall and clear the old route");
    for (int i = 0; i < 3; ++i) {
        first.step();
        second.step();
        std::set<Cell> occupied;
        for (const auto& state : first.units()) {
            require(state.unit.footprint_side == 3, "RTS copy did not inherit footprint");
            for (const auto cell : map.footprint_cells_side(state.unit.position, state.unit.footprint_side))
                require(occupied.insert(cell).second, "RTS copied units overlapped another unit");
        }
        require(first.state_hash() == second.state_hash(), "RTS copies caused lockstep divergence");
    }
    require(map.grid().id(first.units()[39].unit.position) == map.grid().id({101, 60}),
            "RTS placement resumed the cancelled route");

    RtsMap tight(5, 5);
    std::vector<Unit> almost_full;
    for (int id = 0; id < 24; ++id) almost_full.push_back({id + 1, {id % 5, id / 5}, Layer::ground, 0, 1});
    Squad packed(tight, almost_full);
    const auto before = packed.state_hash();
    require(packed.place_units({4, 4}, 1, {1, 2}, true).empty() && packed.state_hash() == before,
            "RTS group copy partially changed a full map");
}

void rts_move_interval_test() {
    const RtsMap map(128, 128);
    const std::vector<Unit> units{{1, {10, 10}, Layer::ground, 0, 3},
                                  {2, {10, 24}, Layer::ground, 0, 3, 4}};
    for (const auto movement : {RtsMovement::avoid, RtsMovement::sc2_push, RtsMovement::pibt,
                                RtsMovement::lacam, RtsMovement::reservation}) {
        RtsOptions options;
        options.movement = movement;
        options.shared_unit_occupancy = true;
        Squad squad(map, units, options);
        options.profile_timeline = true;
        Squad replay(map, units, options);
        for (auto* current : {&squad, &replay}) {
            require(!current->set_unit_move_interval(2, 0) && !current->set_unit_move_interval(9, 2),
                    "Invalid RTS move interval was accepted");
            current->command({30, 10}, {1});
            current->command({30, 24}, {2});
        }
        for (int tick = 1; tick <= 9; ++tick) {
            squad.step();
            replay.step();
            require(squad.units()[0].unit.position.x == 10 + tick &&
                    squad.units()[1].unit.position.x == 11 + (tick - 1) / 4,
                    "RTS movement ignored unit move intervals");
            require(squad.state_hash() == replay.state_hash(), "RTS movement cadence diverged in replay");
        }
        require(squad.set_unit_move_interval(2, 1), "Could not change a moving unit's RTS interval");
        squad.step();
        require(squad.units()[1].unit.position.x == 14, "RTS move interval edit was not applied live");
        require(squad.set_unit_move_interval(2, 3) && !squad.place_units({30, 36}, 2, {2}, true).empty() &&
                squad.units().back().unit.move_interval == 3, "RTS duplicate lost its move interval");
    }
}

void rts_move_speed_test() {
    const RtsMap map(128, 128);
    const std::vector<Unit> units{{1, {10, 10}}, {2, {10, 24}}, {3, {10, 38}}, {4, {10, 52}}};
    for (const auto rule : {RtsMovement::avoid, RtsMovement::sc2_push, RtsMovement::pibt,
                            RtsMovement::lacam, RtsMovement::reservation}) {
        RtsOptions options;
        options.movement = rule;
        options.shared_unit_occupancy = true;
        Squad squad(map, units, options), replay(map, units, options);
        for (auto* current : {&squad, &replay}) {
            require(!current->set_unit_move_speed(2, 5) && !current->set_unit_move_speed(9, 2),
                    "Invalid RTS movement multiplier was accepted");
            for (const auto& unit : units) {
                require(current->set_unit_move_speed(unit.id, unit.id), "Could not set movement multiplier");
                current->command({50, unit.position.y}, {unit.id});
            }
        }
        for (int tick = 1; tick <= 4; ++tick) {
            std::array<int, 4> x;
            for (std::size_t i = 0; i < x.size(); ++i) x[i] = squad.units()[i].unit.position.x;
            auto check_substep = [&](unsigned) {
                for (std::size_t i = 0; i < x.size(); ++i) {
                    const auto next = squad.units()[i].unit.position.x;
                    require(next == x[i] || next == x[i] + 1, "A movement substep skipped a grid cell");
                    x[i] = next;
                }
            };
            squad.step(check_substep);
            check_substep(12);
            replay.step();
            for (std::size_t i = 0; i < units.size(); ++i) {
                require(x[i] == 10 + tick * units[i].id, "Unit did not move at the requested multiplier");
            }
            require(squad.state_hash() == replay.state_hash(), "Observing speed substeps changed the simulation");
        }
    }

    RtsMap corner(128, 128);
    for (int y = 0; y < 20; ++y) corner.set_tile({16, y}, {0, false, true, false});
    RtsOptions options;
    options.shared_unit_occupancy = true;
    Squad squad(corner, {{1, {11, 16}, Layer::ground, 0, 3, 1, 4},
                         {2, {17, 23}, Layer::ground, 0, 3}}, options);
    const auto terrain = corner.graph(Layer::ground, 0, {}, 3);
    squad.command({22, 16}, {1});
    auto previous = squad.units().front().unit.position;
    const auto check_corner = [&](unsigned) {
        const auto now = squad.units().front().unit.position;
        const auto from = terrain->id(previous), to = terrain->id(now);
        const auto edges = terrain->neighbors(from);
        require(from == to || std::any_of(edges.begin(), edges.end(), [to](Edge edge) { return edge.cell == to; }),
                "Fast unit skipped a corner or crossed blocked terrain");
        const auto other = squad.units().back().unit.position;
        require(std::abs(now.x - other.x) >= 3 || std::abs(now.y - other.y) >= 3,
                "Fast unit overlapped a stationary unit between simulation frames");
        previous = now;
    };
    for (int i = 0; i < 30 && (previous.x != 22 || previous.y != 16); ++i) {
        squad.step(check_corner);
        check_corner(12);
    }
    require(previous.x == 22 && previous.y == 16, "Fast unit failed to navigate the obstructed corner");
}

void large_grid_crossing_repair_test() {
    const RtsMap map(2048, 2048);
    RtsOptions options;
    options.shared_unit_occupancy = true;
    std::vector<Unit> units;
    std::array<std::vector<std::int32_t>, 2> teams;
    for (int team = 0; team < 2; ++team) {
        for (int i = 0; i < 21; ++i) {
            const int id = team * 21 + i + 1;
            teams[team].push_back(id);
            units.push_back({id, {216 + team * 76 + 4 * (i % 7), 952 + 4 * (i / 7)}, Layer::ground, 0, 3});
        }
    }
    Squad first(map, units, options);
    options.profile_timeline = true;
    Squad replay(map, units, options);
    for (auto* squad : {&first, &replay}) {
        squad->command({304, 960}, teams[0]);
        squad->command({224, 960}, teams[1]);
    }
    bool repaired = false, arrived = false;
    for (int i = 0; i < 320 && !arrived; ++i) {
        first.step();
        replay.step();
        require(first.state_hash() == replay.state_hash(), "Grid crossing repair diverged with profiling enabled");
        std::set<Cell> occupied;
        arrived = true;
        for (const auto& state : first.units()) {
            require(state.performance.at("search / A*").calls == 1,
                    "Grid crossing started another full-map A* inside a simulation step");
            repaired |= state.performance.count("search / local grid repair") != 0;
            const auto position = state.unit.position;
            arrived &= state.goal && map.grid().id(position) == map.grid().id(*state.goal);
            for (const auto cell : map.footprint_cells_side(position, state.unit.footprint_side))
                require(occupied.insert(cell).second, "Crossing formations overlapped");
        }
    }
    require(repaired && arrived, "Two large-grid formations did not cross and reach their slots");
    for (const auto& state : first.units())
        require(state.unit.id <= 21 ? state.unit.position.x > 267 : state.unit.position.x < 267,
                "A unit stopped on the wrong side of the crossing");
}

void large_rts_direct_test() {
    RtsMap map(512, 512);
    RtsOptions options;
    options.algorithm = RtsAlgorithm::mma;
    options.incremental_hierarchy = true;
    options.hierarchy.sector_size = 8;
    Squad group(map, {{1, {8, 8}, Layer::ground, 0, 3}}, options);
    group.command({492, 492});
    const auto& state = group.units().front();
    require(state.path.empty() && !state.waypoints.empty() &&
            state.performance.count("Hierarchy::build") == 0, "Large clear route built a full index");
    for (int i = 0; i < 1500 && (state.unit.position.x != 492 || state.unit.position.y != 492); ++i) {
        group.step();
    }
    require(state.unit.position.x == 492 && state.unit.position.y == 492, "Clear segmented route did not arrive");
    map.set_tile({478, 478}, {0, false, true, false});
    group.command({470, 470});
    require(state.performance.count("Hierarchy::plan") && !state.performance.count("Hierarchy::build"),
            "Blocked straight route did not use the refreshed MMA index");
}

void large_formation_projection_test() {
    const Point target{1900, 600};
    for (const auto algorithm : {RtsAlgorithm::hpa, RtsAlgorithm::mma}) {
        RtsMap map(2048, 2048);
        for (int y = 0; y < map.grid().height(); ++y) map.set_tile({1024, y}, {0, false, true, false});
        if (algorithm == RtsAlgorithm::mma) map.set_tile(target, {0, false, true, false});
        std::vector<Unit> units;
        for (int i = 0; i < 16; ++i) units.push_back({i + 1, {900 + 4 * (i % 4), 598 + 4 * (i / 4)}, Layer::ground, 0, 3});
        RtsOptions options;
        options.algorithm = algorithm;
        options.incremental_hierarchy = true;
        options.hierarchy.sector_size = 32;
        options.shared_unit_occupancy = true;
        Squad squad(map, units, options);
        options.profile_timeline = true;
        Squad replay(map, units, options);
        squad.command(target);
        replay.command(target);
        require(squad.has_pending_work() && !squad.units()[0].goal, "Group command planned before stepping");
        for (int tick = 1; tick <= 8; ++tick) {
            squad.step();
            replay.step();
            require(squad.state_hash() == replay.state_hash(), "Staged group planning changed lockstep results");
            const auto assigned = std::count_if(squad.units().begin(), squad.units().end(), [](const auto& state) { return state.goal.has_value(); });
            require(assigned == 2 * tick, "Group planning did not assign two reachable slots per tick");
        }
        std::set<Cell> claimed;
        for (const auto& state : squad.units()) {
            require(state.goal->x < 1023 && state.target_redirected && state.performance.count("Hierarchy::reachable slot"),
                    "A slot was assigned beyond the wall");
            require(!state.performance.count("search / reachable flow") && !state.performance.count("Hierarchy::build"),
                    "A move command triggered a full-map pass");
            for (const auto cell : map.footprint_cells_side(*state.goal, 3)) {
                require(claimed.insert(cell).second, "Projected formation assigned overlapping destinations");
            }
        }
        for (int tick = 0; tick < 380; ++tick) squad.step();
        for (const auto& state : squad.units()) {
            require(state.goal && map.grid().id(state.unit.position) == map.grid().id(*state.goal),
                    algorithm == RtsAlgorithm::hpa ? "HPA projected formation stalled" : "MMA projected formation stalled");
            require(!state.performance.count("search / A* fallback"), "Projected movement used whole-map A*");
        }
        for (int y = 1200; y <= 1280; ++y) map.set_tile({1024, y}, {});
        if (algorithm == RtsAlgorithm::mma) map.set_tile(target, {});
        squad.prepare_navigation();
        squad.command(target);
        for (int i = 0; i < 8; ++i) squad.step();
        for (const auto& state : squad.units()) {
            require(state.goal && state.goal->x > 1024 && !state.target_redirected,
                    "A newly opened gap did not restore routes across the wall");
        }
        for (const auto& left : squad.units()) {
            for (const auto& right : squad.units()) {
                if (left.unit.id >= right.unit.id) continue;
                require(std::max(std::abs(left.goal->x - right.goal->x), std::abs(left.goal->y - right.goal->y)) >= 6,
                        "Reachable group slots left no lane for a 3x3 unit to pass");
            }
        }
    }
}

void hierarchical_avoidance_test() {
    const Point goal{95, 24};
    for (const auto algorithm : {RtsAlgorithm::mma, RtsAlgorithm::hpa}) {
        RtsMap map(128, 64);
        for (int y = 0; y < 64; ++y) {
            if (y < 23 || y > 25) map.set_tile({32, y}, {0, false, true, false});
        }
        const std::vector<Unit> units{{1, {27, 24}, Layer::ground, 0, 3},
                                      {2, {32, 24}, Layer::ground, 0, 3}};
        RtsOptions options;
        options.algorithm = algorithm;
        options.incremental_hierarchy = true;
        options.hierarchy.sector_size = 8;
        options.shared_unit_occupancy = true;
        for (const auto strategy : {RtsAvoidance::wait, RtsAvoidance::reserve, RtsAvoidance::local,
                                    RtsAvoidance::abstract, RtsAvoidance::cooperative, RtsAvoidance::adaptive}) {
            options.avoidance = strategy;
            Squad blocked(map, units, options), replay(map, units, options);
            blocked.command(goal, {1});
            replay.command(goal, {1});
            for (int i = 0; i < 30; ++i) {
                blocked.step();
                replay.step();
                require(blocked.state_hash() == replay.state_hash(), "Avoidance changed deterministic replay");
                require(blocked.units()[0].unit.position.x < 31, "3x3 unit crossed a blocked passage");
            }
            blocked.command({44, 34}, {2});
            for (int i = 0; i < 140; ++i) blocked.step();
            require(blocked.units()[0].unit.position.x > 48, "Follower stalled after the passage cleared");
            for (const auto& unit : blocked.units()) {
                require(!unit.performance.count("search / blocked segment repair") &&
                        !unit.performance.count("search / A* fallback") &&
                        !unit.performance.count("search / reachable flow"), "Hierarchy called a full-grid search during repair");
                if (strategy == RtsAvoidance::wait || strategy == RtsAvoidance::reserve) {
                    require(!unit.performance.count("search / local stage repair") &&
                            !unit.performance.count("Hierarchy::replan around blockage"), "A search-free strategy replanned");
                }
            }
        }

        for (int y = 43; y <= 45; ++y) map.set_tile({32, y}, {});
        options.avoidance = RtsAvoidance::abstract;
        Squad detour(map, units, options);
        detour.command(goal, {1});
        for (int i = 0; i < 180; ++i) detour.step();
        const auto& mover = detour.units()[0];
        require(map.grid().id(mover.unit.position) == map.grid().id(goal), "Abstract repair did not use the alternate passage");
        require(mover.performance.count("Hierarchy::replan around blockage") &&
                !mover.performance.count("search / local stage repair"), "Abstract strategy used the wrong repair path");

        RtsMap local(64, 32);
        options.avoidance = RtsAvoidance::local;
        options.profile_timeline = true;
        Squad splice(local, {{1, {8, 12}, Layer::ground, 0, 3}, {2, {13, 12}, Layer::ground, 0, 3}}, options);
        splice.command({50, 12}, {1});
        for (int i = 0; i < 100; ++i) splice.step();
        require(splice.units()[0].unit.position.x == 50, "Local repair did not reconnect to the staged route");
        require(splice.units()[0].performance.count("search / local stage repair") &&
                !splice.units()[0].performance.count("Hierarchy::replan around blockage"), "Local strategy escaped the local planner");
        const auto& profile = splice.units()[0];
        require(profile.performance.count("RtsMap::occupancy_view") && !profile.performance.count("RtsMap::graph"),
                "Live movement rebuilt a collision graph");
        for (const auto& sample : profile.profile_timeline) for (const auto& call : sample.calls) {
            if (profile.profile_apis.at(call.api) == "search / local stage repair") {
                require(call.total.calls == 1, "Local repair ran multiple searches for one unit in a frame");
            }
        }

        RtsMap heights(24, 16);
        for (int y = 0; y < 16; ++y) {
            for (int x = 12; x <= 14; ++x) heights.set_tile({x, y}, {1, y == 12 && x != 13, false, false});
        }
        const auto across = heights.route({2, 4}, {22, 4}, Layer::ground, 0, options);
        require(across.status == SearchStatus::found, "The hierarchy ignored the ramp connections");
        check_path(*heights.graph(), across);
        Squad ramp_units(heights, {{1, {2, 4}}}, options);
        ramp_units.command({22, 4});
        for (int i = 0; i < 100; ++i) ramp_units.step();
        require(ramp_units.units()[0].unit.position.x == 22, "Cached terrain edges prevented ramp navigation");
    }
}


void segment_prefetch_test() {
    RtsMap map(128, 16);
    RtsOptions options;
    options.algorithm = RtsAlgorithm::mma;
    options.incremental_hierarchy = true;
    options.profile_timeline = true;
    Squad group(map, {{1, {3, 7}}}, options);
    group.command({123, 7});
    require(group.units().front().path.empty(), "Move eagerly refined the entire route");
    bool prefetched = false;
    for (int i = 0; i < 140; ++i) {
        group.step();
        const auto& unit = group.units().front();
        if (!unit.profile_timeline.empty() && unit.profile_timeline.back().tick == group.tick()) {
            std::uint64_t segments = 0;
            bool checked_straight = false;
            bool refined = false;
            for (const auto& call : unit.profile_timeline.back().calls) {
                const auto& name = unit.profile_apis.at(call.api);
                if (name == "Hierarchy::prefetch" || name == "Hierarchy::portal prefetch") prefetched = true;
                if (name == "Hierarchy::straight stage") checked_straight = true;
                if (name == "Hierarchy::refine") refined = true;
                if (name == "Hierarchy::prefetch" || name == "Hierarchy::refine") segments += call.total.calls;
            }
            if (checked_straight && !refined) ++segments;
            require(segments <= 1, "Prefetch exceeded the per-tick segment budget");
        }
        group.clear_profile_timeline();
    }
    require(prefetched, "MMA did not prefetch a segment");
    require(group.units().front().unit.position.x == 123, "Prefetch unit did not arrive");
}

void hierarchical_straight_stage_test() {
    const Point start{6, 8}, target{27, 17};
    for (const auto algorithm : {RtsAlgorithm::hpa, RtsAlgorithm::mma}) {
        RtsMap map(128, 128);
        map.set_tile({12, 28}, {0, false, true, false});
        RtsOptions options;
        options.algorithm = algorithm;
        options.hierarchy.sector_size = 32;
        options.incremental_hierarchy = true;
        const std::vector<Unit> units{{1, start, Layer::ground, 0, 3}};
        Squad direct(map, units, options);
        direct.command(target);
        for (int tick = 0; tick < target.x - start.x; ++tick) {
            direct.step();
            const auto p = direct.units()[0].unit.position;
            const auto cross = (p.x - start.x) * (target.y - start.y) - (p.y - start.y) * (target.x - start.x);
            require(p.x == start.x + tick + 1 && 2 * std::abs(cross) <= target.x - start.x,
                    "A clear stage deviated from the straight ray");
        }
        const auto& completed = direct.units()[0];
        require(completed.unit.position.y == target.y && completed.performance.count("Hierarchy::straight stage") &&
                !completed.performance.count("Hierarchy::refine"), "Clear stage invoked local search");

        map.set_tile({16, 12}, {0, false, true, false});
        const auto terrain = map.graph(Layer::ground, 0, {}, 3);
        Squad detour(map, units, options);
        detour.command(target);
        for (int tick = 0; tick < 80; ++tick) {
            const auto from = terrain->id(detour.units()[0].unit.position);
            detour.step();
            const auto to = terrain->id(detour.units()[0].unit.position);
            const auto edges = terrain->neighbors(from);
            require(from == to || std::any_of(edges.begin(), edges.end(), [to](Edge edge) { return edge.cell == to; }),
                    "Smoothed path cut through a blocked footprint or corner");
        }
        const auto& arrived = detour.units()[0];
        require(terrain->id(arrived.unit.position) == terrain->id(target) && arrived.performance.count("Hierarchy::refine"),
                "Blocked straight stage did not fall back to local refinement");
    }
}

void hierarchical_portal_shortcut_test() {
    const Point from{24, 4}, to{42, 4};
    for (const auto method : {Abstraction::hpa, Abstraction::mma}) {
        for (const bool blocked : {false, true}) {
            Grid grid(128, 128);
            RtsMap map(128, 128);
            if (blocked) {
                grid.set_blocked({29, 4});
                map.set_tile({29, 4}, {0, false, true, false});
            }
            const auto centers = grid.with_footprint(3);
            HierarchyOptions hierarchy;
            hierarchy.hpa_portals = HpaPortals::midpoint;
            Hierarchy index(centers, method, hierarchy);
            const auto abstract = index.plan(from, to);
            require(abstract.status == SearchStatus::found && abstract.waypoints.size() >= 3,
                    "Portal shortcut fixture did not produce an abstract crossing");
            const auto result = index.find(from, to);
            const auto best = search(centers, from, to, {Algorithm::astar});
            require(result.status == SearchStatus::found && result.cost == best.cost &&
                    (blocked ? result.stats.expanded > 0 : result.stats.expanded == 0) &&
                    result.stats.expanded <= 128, "Cross-portal shortcut was not found within budget");
            check_path(centers, result);
            if (blocked) {
                const auto capped = index.find(from, to, 8);
                require(capped.status == SearchStatus::found && capped.cost > result.cost && capped.stats.expanded <= 8,
                        "Portal refinement did not fall back with a small shortcut budget");
                check_path(centers, capped);
            }

            RtsOptions options;
            options.algorithm = method == Abstraction::hpa ? RtsAlgorithm::hpa : RtsAlgorithm::mma;
            options.hierarchy = hierarchy;
            options.incremental_hierarchy = true;
            const std::vector<Unit> units{{1, from, Layer::ground, 0, 3}};
            Squad squad(map, units, options);
            options.profile_timeline = true;
            Squad replay(map, units, options);
            squad.command(to);
            replay.command(to);
            require(squad.units()[0].path.empty(), "RTS portal shortcut eagerly refined the whole command");
            SearchResult traversed;
            traversed.path.push_back(from);
            traversed.cost = 0;
            for (int tick = 0; tick < 40 && centers.id(traversed.path.back()) != centers.id(to); ++tick) {
                squad.step();
                replay.step();
                require(squad.state_hash() == replay.state_hash(), "Portal shortcut changed with profiling enabled");
                const auto position = squad.units()[0].unit.position;
                if (centers.id(position) == centers.id(traversed.path.back())) continue;
                traversed.cost += centers.estimate(centers.id(traversed.path.back()), centers.id(position));
                traversed.path.push_back(position);
            }
            require(centers.id(traversed.path.back()) == centers.id(to) && traversed.cost == result.cost,
                    "RTS did not follow the local portal shortcut");
            check_path(centers, traversed);
        }
    }
}

void check_push_sweep(Point a, Point a_next, int a_side, Point b, Point b_next, int b_side) {
    for (const auto fraction : {1, 2, 3, 4}) {
        const auto bounds = [fraction](Point start, Point end, int side) {
            const int low = 4 * ((side - 1) / 2);
            return Point{(4 - fraction) * start.x + fraction * end.x - low,
                         (4 - fraction) * start.y + fraction * end.y - low};
        };
        const auto first = bounds(a, a_next, a_side);
        const auto second = bounds(b, b_next, b_side);
        require(first.x + 4 * a_side <= second.x || second.x + 4 * b_side <= first.x ||
                first.y + 4 * a_side <= second.y || second.y + 4 * b_side <= first.y,
                "Push overlapped the swept footprints");
    }
}

void sc2_push_test() {
    const auto run = [](int mover_side, int blocker_side, bool expect_push,
                        RtsAlgorithm algorithm = RtsAlgorithm::astar, bool corridor = false) {
        RtsMap map(40, 24);
        if (corridor) {
            for (int y = 0; y < 24; ++y) {
                if (y >= 10 && y <= 14) continue;
                for (int x = 0; x < 40; ++x) map.set_tile({x, y}, {0, false, true, false});
            }
        }
        RtsOptions options;
        options.algorithm = algorithm;
        options.movement = expect_push || !corridor ? RtsMovement::sc2_push : RtsMovement::avoid;
        options.incremental_hierarchy = true;
        options.shared_unit_occupancy = true;
        options.profile_timeline = true;
        Squad group(map, {{1, {5, 12}, Layer::ground, 0, mover_side},
                          {2, {15, 12}, Layer::ground, 0, blocker_side}}, options);
        group.command({33, 12}, {1});
        std::vector<Cell> trace;
        bool pushed = false;
        for (int tick = 0; tick < 65; ++tick) {
            const auto a = group.units()[0].unit.position;
            const auto b = group.units()[1].unit.position;
            group.step();
            const auto& mover = group.units()[0];
            const auto& blocker = group.units()[1];
            if (blocker.pushed_by) {
                require(*blocker.pushed_by == 1, "Unexpected pushing unit");
                pushed = true;
            }
            check_push_sweep(a, mover.unit.position, mover_side, b, blocker.unit.position, blocker_side);
            trace.push_back(map.grid().id(mover.unit.position));
            trace.push_back(map.grid().id(blocker.unit.position));
        }
        const auto& mover = group.units()[0];
        const auto& blocker = group.units()[1];
        if (expect_push || !corridor) require(mover.unit.position.x == 33, "SC2-style movement did not reach the goal");
        require(pushed == expect_push, "Unexpected displacement for the relative footprint sizes");
        require(expect_push ? blocker.unit.position.y != 12 : map.grid().id(blocker.unit.position) == map.grid().id({15, 12}),
                "Blocker did not yield sideways or stay anchored as expected");
        return trace;
    };
    const auto trace = run(3, 1, true);
    require(trace == run(3, 1, true), "Push simulation was not deterministic");
    run(1, 5, false);
    run(3, 3, false);
    run(1, 1, true);
    for (const auto algorithm : {RtsAlgorithm::dijkstra, RtsAlgorithm::jps, RtsAlgorithm::flow,
                                 RtsAlgorithm::hpa, RtsAlgorithm::mma}) run(3, 1, true, algorithm, true);
    run(3, 1, false, RtsAlgorithm::hpa, true);

    // A five-wide front hits several units at once, with no gaps between rows.
    RtsMap map(44, 25);
    std::vector<Unit> units{{1, {5, 12}, Layer::ground, 0, 5}};
    for (int x = 15; x <= 17; ++x) for (int y = 9; y <= 15; ++y)
        units.push_back({int(units.size()) + 1, {x, y}, Layer::ground, 0, 1});
    RtsOptions options;
    options.movement = RtsMovement::sc2_push;
    options.shared_unit_occupancy = true;
    Squad crowd(map, units, options);
    crowd.command({36, 12}, {1});
    std::set<int> yielded;
    for (int tick = 0; tick < 80; ++tick) {
        std::vector<Point> before;
        for (const auto& state : crowd.units()) before.push_back(state.unit.position);
        crowd.step();
        const auto& after = crowd.units();
        require(after[0].unit.position.y == 12, "Wide mover detoured around a pushable crowd");
        for (std::size_t i = 0; i < after.size(); ++i) {
            if (after[i].pushed_by == 1) yielded.insert(after[i].unit.id);
            for (std::size_t j = 0; j < i; ++j) {
                check_push_sweep(before[i], after[i].unit.position, units[i].footprint_side,
                                 before[j], after[j].unit.position, units[j].footprint_side);
            }
        }
    }
    require(crowd.units()[0].unit.position.x == 36 && yielded.size() >= 15,
            "Wide mover failed to push through three packed ranks");

    Squad landing(map, units, options);
    landing.command({16, 12}, {1});
    for (int tick = 0; tick < 50; ++tick) landing.step();
    require(map.grid().id(landing.units()[0].unit.position) == map.grid().id({16, 12}),
            "An idle crowd diverted a pushable landing slot");
}

void lockstep_hash_test() {
    RtsMap a(32, 16), b(32, 16);
    const std::vector<Unit> units{{1, {4, 4}, Layer::ground, 0, 2}, {2, {5, 10}}};
    RtsOptions options;
    options.algorithm = RtsAlgorithm::mma;
    options.incremental_hierarchy = true;
    options.shared_unit_occupancy = true;
    options.movement = RtsMovement::sc2_push;
    Squad first(a, units, options);
    options.profile_timeline = true;
    Squad second(b, units, options);
    require(first.state_hash() == second.state_hash(), "Profiling changed the initial lockstep hash");
    for (int i = 0; i < 48; ++i) {
        if (i == 0) {
            first.command({26, 5}, {1});
            second.command({26, 5}, {1});
        }
        if (i == 5) {
            a.set_tile({13, 5}, {0, false, true, true});
            b.set_tile({13, 5}, {0, false, true, true});
            first.command({21, 10}, {2});
            second.command({21, 10}, {2});
        }
        if (i == 10) {
            first.set_avoidance(RtsAvoidance::cooperative);
            second.set_avoidance(RtsAvoidance::cooperative);
        }
        first.step();
        second.step();
        second.clear_profile_timeline();
        require(first.state_hash() == second.state_hash(), "Equal frame inputs produced different state hashes");
    }
    a.set_tile({15, 3}, {0, false, true, false});
    b.set_tile({15, 3}, {0, false, false, true});
    require(first.state_hash() != second.state_hash(), "Different tile states produced the same lockstep hash");
}

void mixed_formation_test() {
    RtsMap map(32, 32);
    RtsOptions options;
    options.shared_unit_occupancy = true;
    options.profile_timeline = true;
    Squad group(map, {{1, {2, 7}, Layer::ground, 0, 2}, {2, {2, 12}, Layer::air, 0, 3},
                      {3, {4, 16}, Layer::ground}, {4, {5, 20}, Layer::air}}, options);
    group.command({24, 13});
    std::set<Cell> goals;
    for (const auto& state : group.units()) {
        const int side = state.unit.footprint_side ? state.unit.footprint_side : 1;
        require(state.goal.has_value(), "Mixed formation unit did not receive a slot");
        for (const auto cell : map.footprint_cells_side(*state.goal, side)) {
            require(goals.insert(cell).second, "Mixed formation overlapped assigned slots");
        }
    }

    for (int frame = 0; frame < 64; ++frame) {
        std::vector<Point> from;
        for (const auto& state : group.units()) from.push_back(state.unit.position);
        group.step();
        for (const int t : {1, 2, 3, 4}) {
            std::set<std::pair<int, int>> occupied;
            for (std::size_t i = 0; i < from.size(); ++i) {
                const auto& unit = group.units()[i].unit;
                const int side = unit.footprint_side ? unit.footprint_side : 1;
                const int low = (side - 1) / 2;
                const int x = (4 - t) * from[i].x + t * unit.position.x - 4 * low;
                const int y = (4 - t) * from[i].y + t * unit.position.y - 4 * low;
                for (int dy = 0; dy < side * 4; ++dy) {
                    for (int dx = 0; dx < side * 4; ++dx) {
                        require(occupied.emplace(x + dx, y + dy).second, "Mixed formation overlapped during a step");
                    }
                }
            }
        }
    }
    for (const auto& state : group.units()) {
        require(map.grid().id(state.unit.position) == map.grid().id(*state.goal), "Mixed formation stalled");
        std::uint64_t total_calls = 0, total_elapsed = 0;
        for (const auto& [name, profile] : state.performance) {
            total_calls += profile.calls;
            total_elapsed += profile.elapsed_ns;
        }
        require(!state.profile_timeline.empty() && state.profile_timeline.front().tick == 0, "Missing command sample");
        std::uint64_t sampled_calls = 0, sampled_elapsed = 0;
        std::map<std::string, UnitState::Profile> sampled_apis;
        for (const auto& sample : state.profile_timeline) {
            sampled_calls += sample.total.calls;
            sampled_elapsed += sample.total.elapsed_ns;
            for (const auto& call : sample.calls) {
                auto& sum = sampled_apis[state.profile_apis.at(call.api)];
                sum.calls += call.total.calls;
                sum.elapsed_ns += call.total.elapsed_ns;
            }
        }
        require(sampled_calls == total_calls && sampled_elapsed == total_elapsed, "Profile timeline totals differ");
        require(sampled_apis.size() == state.performance.size(), "Profile timeline API missing");
        for (const auto& [name, profile] : state.performance) {
            const auto& sampled = sampled_apis.at(name);
            require(sampled.calls == profile.calls && sampled.elapsed_ns == profile.elapsed_ns,
                    "Per-frame API breakdown differs from totals");
        }
    }
}

void wide_formation_recovery_test() {
    RtsMap map(32, 32);
    const std::vector<Unit> units{{1, {4, 23}, Layer::ground, 0, 3}, {2, {4, 20}, Layer::ground, 0, 3},
        {3, {1, 23}, Layer::ground, 0, 3}, {4, {7, 23}, Layer::air, 0, 3},
        {5, {4, 26}, Layer::air, 0, 3}};
    for (const auto algorithm : {RtsAlgorithm::astar, RtsAlgorithm::hpa, RtsAlgorithm::mma}) {
        RtsOptions options;
        options.algorithm = algorithm;
        options.shared_unit_occupancy = true;
        options.incremental_hierarchy = true;
        for (const auto target : {Point{29, 29}, Point{4, 4}, Point{10, 15}}) {
            Squad group(map, units, options);
            group.command(target);
            for (int tick = 0; tick < 180; ++tick) {
                group.step();
                std::set<Cell> occupied;
                for (const auto& state : group.units()) {
                    for (auto cell : map.footprint_cells_side(state.unit.position, 3)) {
                        require(occupied.insert(cell).second, "Recovery overlapped wide units");
                    }
                }
            }
            for (const auto& state : group.units()) {
                const auto cell = map.grid().id(state.unit.position);
                require(state.goal && cell == map.grid().id(*state.goal), "Wide formation stalled");
                require(map.grid().estimate(cell, map.grid().id(target)) <= 110,
                        "Wide formation recovered too far from the rally point");
            }
        }
    }
}

constexpr std::array<std::pair<Point, Point>, 4> detour_queries{{
    {{1550, 500}, {2590, 580}}, {{1280, 1000}, {2800, 1000}},
    {{320, 1250}, {3025, 1285}}, {{1300, 1700}, {3800, 1750}},
}};

Grid detour_grid() {
    Grid grid(4096, 4096);
    for (int y = 0; y < 2900; ++y) grid.set_blocked({2048, y});
    return grid;
}

void large_grid(bool full, std::ostream& output) {
    Grid grid(4096, 4096);
    const Point start{32, 100}, goal{4000, 3600};
    auto query = [&](const char* name, Algorithm algorithm, Point end) {
        const auto began = std::chrono::steady_clock::now();
        const auto result = search(grid, start, end, {algorithm});
        const auto time = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - began).count();
        require(result.status == SearchStatus::found, "Large grid route missing");
        check_path(grid, result);
        output << name << ": " << time << " ms, expanded " << result.stats.expanded
                  << ", scanned " << result.stats.scanned << ", cost " << result.cost << '\n';
        return result.cost;
    };
    const auto open = query("Open A*", Algorithm::astar, goal);
    require(open == query("Open JPS", Algorithm::jps, goal), "Large open costs differ");
    for (int wall = 512; wall < 4096; wall += 512) {
        const int center = 100 + wall * 7 / 8;
        for (int y = 0; y < 4096; ++y) if (std::abs(y - center) > 28) grid.set_blocked({wall, y});
    }
    const auto walls = query("Walls A*", Algorithm::astar, goal);
    require(walls == query("Walls JPS", Algorithm::jps, goal), "Large obstructed costs differ");
    if (full) require(walls == query("Walls flow", Algorithm::flow, goal), "Large flow cost differs");
    if (!full) return;

    const auto detour = detour_grid();
    const auto& queries = detour_queries;
    using Clock = std::chrono::steady_clock;
    auto elapsed = [](Clock::time_point time) {
        return std::chrono::duration<double, std::milli>(Clock::now() - time).count();
    };
    std::array<Cost, detour_queries.size()> optimal{};
    for (const auto algorithm : {Algorithm::astar, Algorithm::jps}) {
        double total = 0;
        for (std::size_t i = 0; i < queries.size(); ++i) {
            const auto began = Clock::now();
            const auto result = search(detour, queries[i].first, queries[i].second, {algorithm});
            total += elapsed(began);
            require(result.status == SearchStatus::found, "Detour route missing");
            check_path(detour, result);
            if (algorithm == Algorithm::astar) optimal[i] = result.cost;
            else require(optimal[i] == result.cost, "Exact detour search costs differ");
        }
        output << (algorithm == Algorithm::astar ? "Detour A*" : "Detour JPS")
                  << ": mean " << total / queries.size() << " ms\n";
    }
    for (const auto method : {Abstraction::hpa, Abstraction::mma}) {
        const auto began = Clock::now();
        const Hierarchy index(detour, method);
        const auto build = elapsed(began);
        double total = 0, worst = 0;
        for (std::size_t i = 0; i < queries.size(); ++i) {
            const auto query_start = Clock::now();
            const auto result = index.find(queries[i].first, queries[i].second);
            total += elapsed(query_start);
            require(result.status == SearchStatus::found, "Detour hierarchy route missing");
            check_path(detour, result);
            worst = std::max(worst, (double(result.cost) / optimal[i] - 1) * 100);
        }
        output << (method == Abstraction::hpa ? "Detour HPA*" : "Detour MMA") << ": build " << build
                  << " ms, mean " << total / queries.size() << " ms, nodes " << index.node_count()
                  << ", directed edges " << index.edge_count() << ", worst cost increase " << worst << "%\n";
    }
}
}

int pathlab_test_cpp(bool full, std::ostream& output) {
    try {
        allocator_test();
        grid_tests();
        hierarchy_options_test();
        grid_algorithm_extensions();
        annotated_and_multi_agent_tests();
        navigation_mesh_tests();
        rts_algorithm_extensions();
        rts_coordinated_movement_tests();
        rts_placement_test();
        rts_move_interval_test();
        rts_move_speed_test();
        large_grid_crossing_repair_test();
        collision_tests();
        group_move_test();
        mixed_formation_test();
        wide_formation_recovery_test();
        incremental_test();
        large_rts_direct_test();
        large_formation_projection_test();
        hierarchical_avoidance_test();
        segment_prefetch_test();
        hierarchical_straight_stage_test();
        hierarchical_portal_shortcut_test();
        sc2_push_test();
        lockstep_hash_test();
        rts_tests();
        large_grid(full, output);
        output << "PathLab C++ tests passed\n";
    } catch (const std::exception& error) {
        output << error.what() << '\n';
        return 1;
    }
    return 0;
}

int pathlab_bench_hierarchy(bool hpa, std::ostream& output) {
    using Clock = std::chrono::steady_clock;
    const auto millis = [](Clock::duration duration) { return std::chrono::duration<double, std::milli>(duration).count(); };
    constexpr auto category = static_cast<std::size_t>(MemoryKind::hierarchy);
    const auto map = detour_grid();
    std::array<double, 5> build_times{}, query_times{};
    for (std::size_t trial = 0; trial < build_times.size(); ++trial) {
        const auto before = memory_usage()[category];
        const auto began = Clock::now();
        Hierarchy index(map, hpa ? Abstraction::hpa : Abstraction::mma, 32);
        build_times[trial] = millis(Clock::now() - began);
        const auto ready = memory_usage()[category];
        std::uint64_t signature = 14695981039346656037ull, expanded = 0;
        for (const auto& [from, to] : detour_queries) {
            const auto plan = index.plan(from, to);
            const auto path = index.find(from, to);
            if (plan.status != SearchStatus::found || path.status != SearchStatus::found) {
                output << "Benchmark route missing\n";
                return 1;
            }
            for (const auto point : plan.waypoints) {
                signature = (signature ^ static_cast<std::uint64_t>(map.id(point))) * 1099511628211ull;
            }
            check_path(map, path);
            for (const auto point : path.path) {
                signature = (signature ^ static_cast<std::uint64_t>(map.id(point))) * 1099511628211ull;
            }
            expanded += path.stats.abstract_expanded;
        }
        constexpr int repeats = 16;
        const auto query_start = Clock::now();
        for (int repeat = 0; repeat < repeats; ++repeat) {
            for (const auto& [from, to] : detour_queries) index.plan(from, to);
        }
        query_times[trial] = millis(Clock::now() - query_start) / (repeats * detour_queries.size());
        if (trial == 0) {
            output << (hpa ? "HPA*" : "MMA") << ", nodes " << index.node_count() << ", directed edges " << index.edge_count()
                   << ", index bytes " << ready.bytes - before.bytes << ", live blocks " << ready.blocks - before.blocks
                   << ", build allocations " << ready.allocations - before.allocations
                   << ", index peak bytes " << ready.peak_bytes << ", expanded " << expanded << ", signature " << signature << '\n';
        }
    }
    std::sort(build_times.begin(), build_times.end());
    std::sort(query_times.begin(), query_times.end());
    output << "Median of five, build " << build_times[2] << " ms, plan mean " << query_times[2] << " ms\n";
    return 0;
}
