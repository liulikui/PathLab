// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <cstdlib>

namespace pathlab::detail {

inline bool same_position(Point a, Point b) noexcept {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

inline bool swept_grid_overlap(Point a, Point a_next, int a_side, Point b, Point b_next, int b_side) {
    // For one-cell steps, integer footprint edges can first touch only at 0, 1/2 or 1.
    const int offset = 4 * ((a_side - 1) / 2 - (b_side - 1) / 2);
    const auto overlap = [&](int from, int to, int other_from, int other_to, int quarter) {
        const int gap = (4 - quarter) * (from - other_from) + quarter * (to - other_to) - offset;
        return gap < 4 * b_side && gap > -4 * a_side;
    };
    for (int quarter : {1, 3}) {
        if (overlap(a.x, a_next.x, b.x, b_next.x, quarter) &&
            overlap(a.y, a_next.y, b.y, b_next.y, quarter)) return true;
    }
    return false;
}

// Cell centers are integer coordinates. Compare boundary crossing times
// without division, then verify the balanced one-cell steps used by movement.
template<class CanStep>
bool straight_grid_path(Point start, Point goal, const CanStep& can_step, std::vector<Point>& out,
                        unsigned* remaining = nullptr) {
    if (start.z != goal.z) return false;
    const int dx = std::abs(goal.x - start.x), dy = std::abs(goal.y - start.y);
    const int sx = goal.x < start.x ? -1 : 1, sy = goal.y < start.y ? -1 : 1;
    const auto check = [&](Point a, Point b) {
        if (remaining) {
            if (!*remaining) return false;
            --*remaining;
        }
        return can_step(a, b);
    };
    if (dx && dy && dx != dy) {
        auto p = start;
        for (int x = 0, y = 0; x < dx || y < dy;) {
            const auto tx = (2LL * x + 1) * dy, ty = (2LL * y + 1) * dx;
            const bool cross_x = x < dx && (y == dy || tx <= ty);
            const bool cross_y = y < dy && (x == dx || ty <= tx);
            const Point next{p.x + (cross_x ? sx : 0), p.y + (cross_y ? sy : 0), p.z};
            if (!check(p, next)) return false;
            p = next;
            x += cross_x;
            y += cross_y;
        }
    }

    out.clear();
    out.push_back(start);
    auto p = start;
    int error = dx - dy;
    while (!same_position(p, goal)) {
        auto next = p;
        const int twice = 2 * error;
        if (twice > -dy) { error -= dy; next.x += sx; }
        if (twice < dx) { error += dx; next.y += sy; }
        if (!check(p, next)) {
            out.clear();
            return false;
        }
        p = next;
        out.push_back(p);
    }
    return true;
}

inline Cost grid_path_cost(const Graph& graph, const std::vector<Point>& path) {
    Cost cost = 0;
    for (std::size_t i = 1; i < path.size(); ++i) cost += graph.estimate(graph.id(path[i - 1]), graph.id(path[i]));
    return cost;
}

template<class CanStep>
void smooth_grid_path(std::vector<Point>& path, const CanStep& can_step, unsigned& remaining,
                      std::size_t lookahead) {
    if (path.size() < 4 || !remaining) return;
    std::vector<Point> result{path.front()}, line;
    result.reserve(path.size());
    for (std::size_t current = 0; current + 1 < path.size();) {
        auto next = std::min(path.size() - 1, current + lookahead);
        while (remaining && next > current + 1) {
            if (straight_grid_path(path[current], path[next], can_step, line, &remaining)) break;
            --next;
        }
        if (!remaining) {
            result.insert(result.end(), path.begin() + current + 1, path.end());
            break;
        }
        if (next == current + 1) result.push_back(path[next]);
        else result.insert(result.end(), line.begin() + 1, line.end());
        current = next;
    }
    path = std::move(result);
}

template<class CanStep>
void smooth_grid_path(std::vector<Point>& path, const CanStep& can_step) {
    unsigned remaining = 256;
    smooth_grid_path(path, can_step, remaining, 12);
}

} // namespace pathlab::detail
