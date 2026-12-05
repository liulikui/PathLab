#include "pathlab/pathlab.hpp"
#include "grid_path.hpp"
#include "coordination.hpp"

#include <algorithm>
#include <deque>
#include <numeric>
#include <queue>
#include <stdexcept>

namespace pathlab {
namespace {
using Configuration = std::vector<Cell>;
using Choices = std::vector<std::vector<Cell>>;

struct Planning {
    const Grid& grid;
    std::map<int, Grid> clearance;
    std::vector<int> sides;
    Configuration goals;
    std::vector<detail::Buffer<Cost, MemoryKind::flow>> distances;
    const MultiAgentOptions& options;
    MultiAgentResult result;
    const std::vector<detail::MotionRequest>* motion = nullptr;

    bool conflicts(std::size_t a, Cell from, Cell to, std::size_t b, Cell other, Cell other_to) const {
        if (motion && (*motion)[a].group != (*motion)[b].group) return false;
        return detail::swept_grid_overlap(grid.point(from), grid.point(to), sides[a],
            grid.point(other), grid.point(other_to), sides[b]);
    }

    Edges neighbors(std::size_t agent, Cell cell) const {
        if (motion) {
            const auto& request = (*motion)[agent];
            return request.movable ? request.terrain->neighbors(cell) : Edges{};
        }
        return clearance.at(sides[agent]).neighbors(cell);
    }

    Cost remaining(std::size_t agent, Cell cell) const {
        return distances.empty() ? grid.estimate(cell, goals[agent]) : distances[agent][cell];
    }

    Choices candidates(const Configuration& current) const {
        Choices moves;
        moves.reserve(current.size());
        for (std::size_t i = 0; i < current.size(); ++i) {
            moves.push_back({current[i]});
            for (const auto edge : neighbors(i, current[i])) moves.back().push_back(edge.cell);
            std::sort(moves.back().begin(), moves.back().end(), [&](Cell a, Cell b) {
                if (motion && current[i] == (*motion)[i].position) {
                    const auto preferred = (*motion)[i].preferred;
                    if ((a == preferred) != (b == preferred)) return a == preferred;
                }
                return std::make_pair(remaining(i, a), a) < std::make_pair(remaining(i, b), b);
            });
        }
        return moves;
    }

    bool assign_next(const Configuration& current, const Choices& moves, const std::vector<std::size_t>& order,
                     const Configuration& fixed, Configuration& next) {
        next.assign(current.size(), no_cell);
        std::vector<std::size_t> assigned;
        assigned.reserve(current.size());
        const auto inherit = [&](const auto& self, std::size_t agent, std::size_t blocker) -> bool {
            const auto checkpoint = assigned.size();
            auto preferred = moves[agent];
            if (blocker != current.size()) {
                const auto p = grid.point(current[agent]), q = grid.point(current[blocker]);
                const bool horizontal = std::abs(p.x - q.x) >= std::abs(p.y - q.y);
                const auto rank = [&](Cell cell) {
                    const auto to = grid.point(cell), anchor = grid.point(next[blocker]);
                    const auto outside = horizontal ? std::abs(to.y - anchor.y) : std::abs(to.x - anchor.x);
                    return std::make_tuple(-outside, remaining(agent, cell), cell);
                };
                std::sort(preferred.begin(), preferred.end(), [&](Cell a, Cell b) { return rank(a) < rank(b); });
            }
            for (const auto to : preferred) {
                if (fixed[agent] != no_cell && fixed[agent] != to) continue;
                if (result.assignments == options.max_assignments) return false;
                ++result.assignments;
                bool clear = true;
                for (const auto other : assigned) {
                    if (conflicts(agent, current[agent], to, other, current[other], next[other])) {
                        clear = false;
                        break;
                    }
                }
                if (!clear) continue;
                next[agent] = to;
                assigned.push_back(agent);
                for (const auto other : order) {
                    if (next[other] == no_cell && conflicts(agent, current[agent], to, other, current[other], current[other])
                        && !self(self, other, agent)) {
                        clear = false;
                        break;
                    }
                }
                if (clear) return true;
                while (assigned.size() > checkpoint) {
                    next[assigned.back()] = no_cell;
                    assigned.pop_back();
                }
            }
            return false;
        };
        for (auto i : order) if (next[i] == no_cell && !inherit(inherit, i, current.size())) return false;
        return true;
    }

    void emit(const Configuration& current) {
        auto& frame = result.frames.emplace_back();
        frame.reserve(current.size());
        for (const auto cell : current) frame.push_back(grid.point(cell));
    }

    void pibt(Configuration current, std::vector<std::size_t> order) {
        emit(current);
        Configuration next, free(current.size(), no_cell);
        std::vector<std::uint64_t> age(current.size());
        while (current != goals && result.iterations < options.max_iterations && result.assignments < options.max_assignments) {
            ++result.iterations;
            for (std::size_t i = 0; i < age.size(); ++i) age[i] = current[i] == goals[i] ? 0 : age[i] + 1;
            std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
                return age[a] == age[b] ? a < b : age[a] > age[b];
            });
            if (!assign_next(current, candidates(current), order, free, next)) break;
            emit(next);
            current.swap(next);
        }
        result.status = current == goals ? SearchStatus::found : SearchStatus::budget_exhausted;
    }

    void lacam(const Configuration& start, const std::vector<std::size_t>& order) {
        struct Constraint {
            Configuration fixed;
            std::size_t depth;
        };
        struct Node {
            Configuration cells;
            Choices moves;
            std::size_t parent;
            std::deque<Constraint> pending;
        };
        std::vector<Node> nodes;
        std::vector<std::size_t> stack;
        std::map<Configuration, std::size_t> discovered;
        const auto add = [&](const Configuration& cells, std::size_t parent) {
            const auto id = nodes.size();
            discovered.emplace(cells, id);
            nodes.push_back({cells, candidates(cells), parent, {{Configuration(cells.size(), no_cell), 0}}});
            stack.push_back(id);
        };
        add(start, 0);
        auto best = std::make_pair(std::numeric_limits<std::uint64_t>::max(), std::size_t{0});
        const auto emit_route = [&](std::size_t id) {
            std::vector<std::size_t> route;
            for (auto at = id;; at = nodes[at].parent) {
                route.push_back(at);
                if (at == 0) break;
            }
            for (auto at = route.rbegin(); at != route.rend(); ++at) emit(nodes[*at].cells);
        };
        while (!stack.empty()) {
            const auto id = stack.back();
            auto& node = nodes[id];
            if (node.cells == goals) {
                emit_route(id);
                result.status = SearchStatus::found;
                return;
            }
            if (node.pending.empty()) { stack.pop_back(); continue; }
            if (result.iterations == options.max_iterations || result.assignments == options.max_assignments) {
                result.status = SearchStatus::budget_exhausted;
                if (motion && best.second != 0) emit_route(best.second);
                return;
            }
            ++result.iterations;
            auto constraint = std::move(node.pending.front());
            node.pending.pop_front();
            if (constraint.depth < order.size()) {
                const auto agent = order[constraint.depth];
                for (const auto cell : node.moves[agent]) {
                    constraint.fixed[agent] = cell;
                    node.pending.push_back({constraint.fixed, constraint.depth + 1});
                }
                constraint.fixed[agent] = no_cell;
            }
            Configuration next;
            if (assign_next(node.cells, node.moves, order, constraint.fixed, next) &&
                discovered.find(next) == discovered.end()) {
                if (motion) {
                    std::uint64_t score = 0;
                    for (std::size_t i = 0; i < next.size(); ++i) score += remaining(i, next[i]);
                    best = std::min(best, std::make_pair(score, nodes.size()));
                }
                add(next, id);
            }
        }
    }

    void reserve(const Configuration& start) {
        using SpaceTime = std::pair<std::uint64_t, Cell>;
        using Entry = std::tuple<std::uint64_t, std::uint64_t, Cell>;
        std::vector<Configuration> trajectories;
        trajectories.reserve(start.size());
        for (std::size_t agent = 0; agent < start.size(); ++agent) {
            const auto open = [&](Cell cell, Cell next, std::uint64_t tick) {
                for (std::size_t other = 0; other < trajectories.size(); ++other) {
                    const auto& track = trajectories[other];
                    const auto a = track[std::min<std::uint64_t>(tick, track.size() - 1)];
                    const auto b = track[std::min<std::uint64_t>(tick + 1, track.size() - 1)];
                    if (conflicts(agent, cell, next, other, a, b)) return false;
                }
                return true;
            };
            const auto estimate = [&](Cell cell) {
                const auto a = grid.point(cell), b = grid.point(goals[agent]);
                return std::max(std::abs(a.x - b.x), std::abs(a.y - b.y));
            };
            std::uint64_t last_reserved = 0;
            for (const auto& track : trajectories) last_reserved = std::max<std::uint64_t>(last_reserved, track.size() - 1);
            std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
            std::map<SpaceTime, Cell> predecessors;
            queue.emplace(estimate(start[agent]), 0, start[agent]);
            predecessors.emplace(SpaceTime{0, start[agent]}, no_cell);
            bool arrived = false;
            while (!queue.empty() && result.assignments < options.max_assignments) {
                const auto [score, tick, cell] = queue.top();
                queue.pop();
                ++result.iterations;
                if (cell == goals[agent]) {
                    bool hold = true;
                    for (auto future = tick; future < last_reserved && hold; ++future) hold = open(cell, cell, future);
                    if (hold) {
                        auto& track = trajectories.emplace_back();
                        auto from = cell;
                        for (auto time = tick;; --time) {
                            track.push_back(from);
                            if (time == 0) break;
                            from = predecessors.at({time, from});
                        }
                        std::reverse(track.begin(), track.end());
                        arrived = true;
                        break;
                    }
                }
                if (tick >= options.max_iterations) continue;
                const auto visit = [&](Cell next) {
                    if (result.assignments == options.max_assignments) return;
                    ++result.assignments;
                    if (open(cell, next, tick) && predecessors.emplace(SpaceTime{tick + 1, next}, cell).second) {
                        queue.emplace(tick + 1 + estimate(next), tick + 1, next);
                    }
                };
                visit(cell);
                for (const auto edge : neighbors(agent, cell)) visit(edge.cell);
            }
            if (!arrived) { result.status = SearchStatus::budget_exhausted; return; }
        }
        std::size_t frames = 0;
        for (const auto& track : trajectories) frames = std::max(frames, track.size());
        Configuration positions(start.size());
        for (std::size_t tick = 0; tick < frames; ++tick) {
            for (std::size_t i = 0; i < positions.size(); ++i) positions[i] = trajectories[i][std::min(tick, trajectories[i].size() - 1)];
            emit(positions);
        }
        result.status = SearchStatus::found;
    }
};
} // namespace

MultiAgentResult plan_agents(const Grid& grid, const std::vector<MultiAgentRequest>& requests,
                             const MultiAgentOptions& options) {
    if (grid.depth() != 1 || requests.empty() || requests.size() > 16 || !options.max_iterations ||
        !options.max_assignments || options.algorithm < MultiAgentAlgorithm::pibt || options.algorithm > MultiAgentAlgorithm::reservation)
        throw std::invalid_argument("MAPF needs a 2D grid, 1-16 agents and positive planning budgets");
    Planning planner{grid, {}, {}, {}, {}, options, {}};
    Configuration start;
    for (const auto& request : requests) {
        const auto side = request.footprint_side;
        if (side < 1 || side > 7) throw std::invalid_argument("Invalid MAPF footprint");
        auto found = planner.clearance.find(side);
        if (found == planner.clearance.end()) found = planner.clearance.emplace(side, grid.with_footprint(side)).first;
        const auto from = grid.id(request.start), to = grid.id(request.goal);
        if (!found->second.open(from) || !found->second.open(to)) return {};
        planner.sides.push_back(side);
        start.push_back(from);
        planner.goals.push_back(to);
    }
    for (std::size_t i = 0; i < start.size(); ++i) for (std::size_t j = 0; j < i; ++j) {
        if (planner.conflicts(i, start[i], start[i], j, start[j], start[j]) ||
            planner.conflicts(i, planner.goals[i], planner.goals[i], j, planner.goals[j], planner.goals[j])) return {};
    }
    if (options.algorithm != MultiAgentAlgorithm::reservation && std::uint64_t(grid.size()) * start.size() <= 4194304) {
        planner.distances.reserve(start.size());
        for (std::size_t i = 0; i < start.size(); ++i) {
            const auto target = grid.point(planner.goals[i]);
            auto field = search(planner.clearance.at(planner.sides[i]), target, target, {Algorithm::flow});
            if (field.distances[start[i]] == infinite_cost) return {};
            planner.distances.push_back(std::move(field.distances));
        }
    }
    std::vector<std::size_t> order(start.size());
    std::iota(order.begin(), order.end(), 0);
    if (options.algorithm == MultiAgentAlgorithm::pibt) planner.pibt(start, order);
    else if (options.algorithm == MultiAgentAlgorithm::lacam) planner.lacam(start, order);
    else planner.reserve(start);
    return std::move(planner.result);
}

std::vector<Cell> detail::coordinate_step(const Grid& grid, const std::vector<MotionRequest>& requests,
                                          RtsMovement rule) {
    const MultiAgentOptions options{MultiAgentAlgorithm::pibt, rule == RtsMovement::reservation ? 8u : 24u, 1024};
    Planning planner{grid, {}, {}, {}, {}, options, {}, &requests};
    Configuration start;
    std::vector<std::size_t> order;
    start.reserve(requests.size());
    order.reserve(requests.size());
    for (std::size_t i = 0; i < requests.size(); ++i) {
        start.push_back(requests[i].position);
        planner.sides.push_back(requests[i].side);
        planner.goals.push_back(requests[i].target);
        order.push_back(i);
    }
    std::stable_partition(order.begin(), order.end(), [&](std::size_t i) { return start[i] != planner.goals[i]; });
    if (rule == RtsMovement::lacam) planner.lacam(start, order);
    if (rule == RtsMovement::reservation) planner.reserve(start);
    if (planner.result.frames.size() > 1) {
        Configuration next;
        next.reserve(start.size());
        for (const auto point : planner.result.frames[1]) next.push_back(grid.id(point));
        return next;
    }
    // Short-window failure can still admit a safe next step.
    const MultiAgentOptions single{MultiAgentAlgorithm::pibt, 1, 512};
    Planning fallback{grid, {}, planner.sides, planner.goals, {}, single, {}, &requests};
    const auto moves = fallback.candidates(start);
    Configuration next;
    if (fallback.assign_next(start, moves, order, Configuration(start.size(), no_cell), next) && next != start) return next;
    // Committed chains already account for all units they would displace.
    // A failed or exhausted chain should not stall unrelated safe moves.
    for (std::size_t i = 0; i < next.size(); ++i) if (next[i] == no_cell) next[i] = start[i];
    for (const auto i : order) {
        if (next[i] != start[i] || start[i] == planner.goals[i]) continue;
        for (const auto candidate : moves[i]) {
            if (candidate == start[i]) continue;
            bool clear = true;
            for (std::size_t other = 0; other < start.size(); ++other) {
                if (i != other && fallback.conflicts(i, start[i], candidate, other, start[other], next[other])) {
                    clear = false;
                    break;
                }
            }
            if (clear) { next[i] = candidate; break; }
        }
    }
    return next;
}

} // namespace pathlab
