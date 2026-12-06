#pragma once

#include "pathlab/pathlab.hpp"

namespace pathlab::detail {

SearchResult refine_sector(const Grid& grid, Point from, Point goal, RtsAlgorithm algorithm,
                           SearchOptions options);

} // namespace pathlab::detail
