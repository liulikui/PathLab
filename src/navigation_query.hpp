// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include "pathlab/pathlab.hpp"

namespace pathlab::detail {

SearchResult refine_sector(const Grid& grid, Point from, Point goal, RtsAlgorithm algorithm,
                           SearchOptions options);

} // namespace pathlab::detail
