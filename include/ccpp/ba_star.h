#pragma once

#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

// BA*: online complete coverage = Boustrophedon motions + A* backtracking.
//
// Reference: H. H. Viet, V.-H. Dang, M. N. U. Laskar, T. Chung, "BA*: an online complete
// coverage algorithm for cleaning robots", Applied Intelligence 39(2):217-235, 2013.
//
//   1. M = {} (tiles covered so far).
//   2. Boustrophedon motion (BM): move to the first free uncovered neighbour in the order
//      N, S, E, W until none is left (critical point).
//   3. Backtracking list L = { s in M : mu(s) >= 1 }.   4. L empty -> stop.
//   5. Next start point = argmin_{s in L} f(s, critical point).
//   6-8. Travel there through M only (A*), then go to step 2.
//
// The robot is online: the planner only ever reads the 8 neighbours of covered tiles.
//
// Difference from the paper: the paper follows any-angle smoothed paths (A*SPT). Topic 6
// metrics require unit 4-connected moves, so the emitted path stays on the grid. A*SPT is
// available as a diagnostic (BaStarOptions::measure_spt), and its goal of fewer heading
// changes is served on the grid by BaStarOptions::turn_aware.

namespace ccpp {

enum class BaStarStartCost {
    EUCLIDEAN, // Straight-line distance (paper default)
    PATH_COST  // Shortest-path length through M
};

enum class BaStarSweep {
    NORTH_SOUTH, // Priority N, S, E, W (paper)
    EAST_WEST    // Same rule on the transposed grid: W, E, S, N
};

struct BaStarOptions {
    BaStarStartCost start_cost = BaStarStartCost::EUCLIDEAN;
    BaStarSweep sweep = BaStarSweep::NORTH_SOUTH;
    bool turn_aware = false;        // Among shortest backtracking paths take one with fewest turns
    bool frontier_fallback = false; // If L is empty, resume from any covered tile that still has
                                    // a free uncovered neighbour. Guarantees completeness.
    bool measure_spt = false;       // Fill spt_* statistics (timed separately from runtime_ms)
};

// The algorithm as published (on 4-connected moves).
BaStarOptions ba_star_paper_options();
// Our extension: PATH_COST + turn_aware + frontier_fallback.
BaStarOptions ba_star_opt_options();

struct BaStarStats {
    size_t regions = 0;            // Number of boustrophedon motions
    size_t backtracks = 0;         // Number of returns to a new start point
    size_t fallbacks_used = 0;     // Backtracks supplied by frontier_fallback
    size_t backtrack_length = 0;   // Unit moves spent travelling through M
    size_t max_list_size = 0;      // Largest |L|
    double search_ms = 0.0;        // Steps 5-6 (choose start point + path search)
    double motion_ms = 0.0;        // Everything else (BM + maintaining L)
    double spt_length = 0.0;       // Euclidean length of the A*SPT-smoothed backtracking paths
    size_t spt_segments = 0;       // Number of straight segments in those smoothed paths
    std::vector<size_t> region_start; // Index in path where each BM starts
    std::vector<size_t> region_end;   // Index in path of each critical point
};

struct BaStarResult {
    CoverageResult coverage; // success == every free cell reachable from start was covered
    BaStarStats stats;
};

// mu(s) of the paper. Arrays are indexed by s1..s8 = E, NE, N, NW, W, SW, S, SE.
//   open[i]    : neighbour is free and uncovered
//   blocked[i] : neighbour is an obstacle or already covered
int ba_star_mu(const std::array<bool, 8>& open, const std::array<bool, 8>& blocked) noexcept;

BaStarResult run_ba_star(const Grid& grid, const Cell& start, const BaStarOptions& options = {});

// Convenience wrapper matching the common CoverageResult signature.
CoverageResult plan_ba_star(const Grid& grid, const Cell& start, const BaStarOptions& options = {});

} // namespace ccpp
