// How algorithms are compared: the demo, the tests and the benchmark all use these.
#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <cstddef>

namespace ccpp {

// The metrics of a path up to the last cell it covers for the first time. What follows, such as the
// way back to the start of a closed STC tour, covers nothing new and is not counted for anyone.
// invalid_moves is still counted over the whole path.
CoverageMetrics measure(const Grid& grid, const Cell& start, CoverageResult result);

// A 90 degree turn = 1 turn, a U-turn = 2 turns, and one turn takes as long as kTurnCost steps.
inline constexpr size_t kTurnCost = 2;
inline size_t turns(const CoverageMetrics& m) { return m.turn_count + m.uturn_count; }
inline size_t time_cost(const CoverageMetrics& m) { return m.path_length + kTurnCost * turns(m); }

// The same map with every cell split into k x k cells. With k = 2 there is no partial
// 2x2 block, so STC covers everything too, and steps, turns and time can be compared directly.
Grid upscale(const Grid& grid, int k);

} // namespace ccpp
