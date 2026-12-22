// The list of all algorithms, and the rules they follow.
#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <string>
#include <vector>

namespace ccpp {

// Every algorithm is one function with this signature.
//   grid   : plan on its free cells only
//   start  : a free cell
//   returns: path = the cells visited, in order. The first one is start, each next one is a free
//            4-neighbour of the previous one. Revisiting cells is allowed.
//            If it cannot plan from this start: an empty path, and the reason in note.
//            The same input must always give the same path (fixed seed if anything is random).
// Steps, turns, coverage and overlap are counted by measure() below for everyone.
using PlannerFn = CoverageResult (*)(const Grid& grid, const Cell& start);

// On which maps does it promise to cover every reachable cell, from any start?
enum class Covers { EveryMap, DoubledMaps, NoPromise };

struct PlannerInfo {
    std::string name;
    PlannerFn fn;
    Covers covers;
};

const std::vector<PlannerInfo>& all_planners();
const PlannerInfo* find_planner(const std::string& name); // nullptr if unknown

// ---- How algorithms are compared: the demo, the tests and the benchmark all use these ----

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

// Baseline: depth-first search that walks back when stuck. Covers everything, but wastefully.
CoverageResult plan_naive_dfs(const Grid& grid, const Cell& start);

} // namespace ccpp
