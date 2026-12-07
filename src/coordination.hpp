// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "pathlab/pathlab.hpp"

namespace pathlab::detail {

struct MotionRequest {
    const Graph* terrain;
    Cell position, preferred, target;
    int side;
    std::size_t group;
    bool movable;
};

std::vector<Cell> coordinate_step(const Grid& grid, const std::vector<MotionRequest>& requests,
                                  RtsMovement rule);

} // namespace pathlab::detail
