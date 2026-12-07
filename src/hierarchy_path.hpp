// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "grid_path.hpp"

namespace pathlab::detail {

// Keeps both graph IDs and search records local to the nine sectors around the origin.
class SectorWindow final : public Graph {
public:
    SectorWindow(const Grid& grid, const Graph& movement, Point from, int span)
        : movement_(movement), x_(std::max(0, (from.x / span - 1) * span)),
          y_(std::max(0, (from.y / span - 1) * span)),
          width_(std::min(grid.width(), (from.x / span + 2) * span) - x_),
          height_(std::min(grid.height(), (from.y / span + 2) * span) - y_) {}

    Cell size() const noexcept override { return width_ * height_; }
    Cell id(Point p) const noexcept override {
        const int x = p.x - x_, y = p.y - y_;
        return p.z == 0 && x >= 0 && x < width_ && y >= 0 && y < height_ ? x + y * width_ : no_cell;
    }
    Point point(Cell cell) const noexcept override { return {x_ + cell % width_, y_ + cell / width_}; }
    bool open(Cell cell) const noexcept override {
        return cell >= 0 && cell < size() && movement_.open(movement_.id(point(cell)));
    }
    Edges neighbors(Cell cell) const noexcept override {
        Edges local;
        for (const auto edge : movement_.neighbors(movement_.id(point(cell)))) {
            const auto next = id(movement_.point(edge.cell));
            if (next != no_cell) local.add(next, edge.cost);
        }
        return local;
    }

private:
    const Graph& movement_;
    int x_, y_, width_, height_;
};

inline bool grid_step(const Grid& grid, const Graph* movement, Point from, Point to) {
    const auto a = grid.id(from), b = grid.id(to);
    if (!movement) return grid.neighbor(a, to.x - from.x, to.y - from.y) == b;
    const auto edges = movement->neighbors(a);
    return std::any_of(edges.begin(), edges.end(), [b](Edge edge) { return edge.cell == b; });
}

constexpr unsigned portal_ray_budget = 1024;
constexpr std::uint64_t portal_expansion_budget = 128;
constexpr unsigned portal_searches_per_tick = 2;

struct PortalShortcutBudget {
    unsigned ray_checks = portal_ray_budget;
    std::uint64_t expansions = portal_expansion_budget;
    unsigned searches = 1;
};

// One crossing may be represented by both its exit and its entry.
template<class CanStep>
SearchResult portal_shortcut(const Graph& window, Point from, const std::vector<Point>& waypoints,
                             std::size_t& next, PortalShortcutBudget& budget, const CanStep& can_step) {
    SearchResult result;
    if (next + 1 >= waypoints.size() || !budget.ray_checks) return result;
    const auto start = window.id(from);
    if (!window.open(start)) return result;
    constexpr std::size_t lookahead = 4;
    const auto end = std::min(next + lookahead, waypoints.size());
    const auto straight = [&](std::size_t index) {
        const auto target = waypoints[index];
        const auto goal = window.id(target);
        if (goal == no_cell || goal == start ||
            !straight_grid_path(from, target, can_step, result.path, &budget.ray_checks)) return false;
        result.status = SearchStatus::found;
        result.cost = window.estimate(start, goal);
        return true;
    };
    // If the destination itself is visible locally, intermediate samples are unnecessary.
    if (end < waypoints.size() && straight(waypoints.size() - 1)) {
        next = waypoints.size();
        return result;
    }
    auto visible = next;
    for (auto i = end; i-- > next + 1 && budget.ray_checks;) {
        if (straight(i)) {
            visible = i;
            break;
        }
    }
    const auto use_visible = [&] {
        if (visible != next) next = visible + 1;
        return std::move(result);
    };
    if (visible + 1 == end || !budget.expansions || !budget.searches) return use_visible();

    auto previous = start;
    Cost chain = 0, limit = 0;
    auto candidate = next;
    for (auto i = next; i < end; ++i) {
        const auto goal = window.id(waypoints[i]);
        if (goal == no_cell) break;
        chain += window.estimate(previous, goal);
        previous = goal;
        const auto direct = window.estimate(start, goal);
        const auto target = waypoints[i];
        const auto steps = std::max(std::abs(target.x - from.x), std::abs(target.y - from.y));
        // Only attempt A* when the portal chain has at least one grid step of
        // avoidable cost. The grid heuristic is a lower bound on that chain.
        if (i > visible && goal != start && static_cast<std::uint64_t>(steps) < budget.expansions &&
            direct + 10 <= chain && window.open(goal)) {
            candidate = i;
            limit = chain - 10;
        }
    }
    if (candidate == next) return use_visible();
    --budget.searches;
    auto detour = search(window, from, waypoints[candidate], {Algorithm::astar, budget.expansions});
    budget.expansions -= detour.stats.expanded;
    if (detour.status != SearchStatus::found || detour.cost > limit) return use_visible();
    smooth_grid_path(detour.path, can_step, budget.ray_checks, 24);
    detour.cost = grid_path_cost(window, detour.path);
    next = candidate + 1;
    return detour;
}

template<class CanStep>
bool append_portal_shortcut(const Graph& window, const std::vector<Point>& waypoints, std::size_t& next,
                            std::uint64_t limit, SearchResult& route, const CanStep& can_step) {
    PortalShortcutBudget work;
    if (limit) work.expansions = std::min(work.expansions, limit);
    const auto before = work.expansions;
    const auto segment = portal_shortcut(window, route.path.back(), waypoints, next, work, can_step);
    route.stats.expanded += before - work.expansions;
    if (segment.status != SearchStatus::found) return false;
    route.path.insert(route.path.end(), segment.path.begin() + 1, segment.path.end());
    route.cost += segment.cost;
    return true;
}

} // namespace pathlab::detail
