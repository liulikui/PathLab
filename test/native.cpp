#include "pathlab/pathlab.hpp"
#include "lab_tasks.h"

#include <algorithm>
#include <chrono>
#include <iostream>
#include <set>
#include <stdexcept>

using namespace pathlab;

namespace {
void require(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

void check_path(const Grid& grid, const SearchResult& result) {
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
        std::uint64_t refined = 0;
        for (const auto& state : units.units()) {
            const auto call = state.performance.find("Hierarchy::refine");
            if (call != state.performance.end()) refined += call->second.calls;
        }
        require(refined == 1, "First tick should refine at most one segment");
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
            for (const auto& call : unit.profile_timeline.back().calls) {
                const auto& name = unit.profile_apis.at(call.api);
                if (name == "Hierarchy::prefetch") prefetched = true;
                if (name == "Hierarchy::prefetch" || name == "Hierarchy::refine") segments += call.total.calls;
            }
            require(segments <= 1, "Prefetch exceeded the per-tick segment budget");
        }
        group.clear_profile_timeline();
    }
    require(prefetched, "MMA did not prefetch a segment");
    require(group.units().front().unit.position.x == 123, "Prefetch unit did not arrive");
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
            for (const auto fraction : {1, 2, 3, 4}) {
                const auto bounds = [fraction](Point start, Point end, int side) {
                    const int low = 4 * ((side - 1) / 2);
                    return Point{(4 - fraction) * start.x + fraction * end.x - low,
                                 (4 - fraction) * start.y + fraction * end.y - low};
                };
                const auto first = bounds(a, mover.unit.position, mover_side);
                const auto second = bounds(b, blocker.unit.position, blocker_side);
                require(first.x + 4 * mover_side <= second.x || second.x + 4 * blocker_side <= first.x ||
                        first.y + 4 * mover_side <= second.y || second.y + 4 * blocker_side <= first.y,
                        "Push overlapped the swept footprints");
            }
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

    Grid detour(4096, 4096);
    for (int y = 0; y < 2900; ++y) detour.set_blocked({2048, y});
    const std::array<std::pair<Point, Point>, 4> queries{{
        {{1550, 500}, {2590, 580}}, {{1280, 1000}, {2800, 1000}},
        {{320, 1250}, {3025, 1285}}, {{1300, 1700}, {3800, 1750}},
    }};
    using Clock = std::chrono::steady_clock;
    auto elapsed = [](Clock::time_point time) {
        return std::chrono::duration<double, std::milli>(Clock::now() - time).count();
    };
    std::array<Cost, queries.size()> optimal{};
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
        grid_tests();
        hierarchy_options_test();
        collision_tests();
        group_move_test();
        mixed_formation_test();
        wide_formation_recovery_test();
        incremental_test();
        segment_prefetch_test();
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
