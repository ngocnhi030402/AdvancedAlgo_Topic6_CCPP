// The exact optimum of the coverage problem on tiny maps, to see how far the algorithms are from it.
// The problem is NP-hard (Arkin et al. 2000): this is a search over all (visited cells, position,
// heading), n * 5 * 2^n states, so it only works for n <= 16 free cells.
#pragma once

#include "ccpp/grid.h"

namespace ccpp {

// Minimum of step_cost * steps + turn_cost * turns over every path that starts at `start` and visits
// every free cell. Turns are counted as in planners.h. Throws if that is impossible or n is too large.
size_t exact_cost(const Grid& grid, const Cell& start, size_t step_cost, size_t turn_cost);

} // namespace ccpp
