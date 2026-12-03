#include <pathlab/pathlab.hpp>
#include "lab_tasks.h"

#include <cstdint>
#include <exception>
#include <iostream>

int pathlab_example_cpp(std::ostream& output) {
    using namespace pathlab;
    try {
        Grid grid(24, 16);
        const Point start{2, 2}, goal{20, 13};
        for (int y = 0; y < 16; ++y) {
            if (y != 11) grid.set_blocked({10, y});
        }

        SearchOptions options;
        std::uint64_t events = 0;
        options.on_event = [&](const Event&) { ++events; };
        const auto exact = search(grid, start, goal, options);
        if (exact.status != SearchStatus::found) {
            output << "A* did not find a path\n";
            return 1;
        }
        output << "A*: cost=" << exact.cost << ", steps=" << exact.path.size() - 1
                  << ", events=" << events << '\n';
        output << "Route:";
        for (const auto& p : exact.path) output << " (" << p.x << ',' << p.y << ')';
        output << '\n';

        // Build once after loading static terrain, then reuse the index for queries.
        const Hierarchy index(grid, Abstraction::hpa, 8);
        const auto route = index.find(start, goal);
        if (route.status != SearchStatus::found) {
            output << "HPA* did not find a path\n";
            return 1;
        }
        output << "HPA*: cost=" << route.cost << ", abstract expansions="
                  << route.stats.abstract_expanded << '\n';

        // In a frame-synced host, apply terrain and move commands before each step.
        RtsMap map(16, 10);
        Squad squad(map, {{1, {2, 4}}, {2, {2, 5}}});
        squad.command({13, 4});
        for (int frame = 0; frame < 24; ++frame) {
            if (frame == 3) map.set_footprint(100, {{7, 4}, {7, 5}});
            squad.step();
        }
        for (const auto& state : squad.units()) {
            const auto p = state.unit.position;
            if (!state.goal || map.grid().id(*state.goal) != map.grid().id(p)) {
                output << "Squad failed to reach its assigned slot\n";
                return 1;
            }
            output << "Frame " << squad.tick() << ": unit " << state.unit.id
                      << " reached (" << p.x << ',' << p.y << ")\n";
        }
    } catch (const std::exception& error) {
        output << error.what() << '\n';
        return 1;
    }
    return 0;
}
