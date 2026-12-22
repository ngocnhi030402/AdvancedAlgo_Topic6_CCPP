// Unit tests of what turns a path into the numbers of the report: measure(), the maps, the optimum.
#include "ccpp/planners.h"

#include <gtest/gtest.h>

using namespace ccpp;

namespace {

CoverageMetrics measure_path(const Grid& grid, const std::vector<Cell>& path) {
    CoverageResult result;
    result.path = path;
    return measure(grid, path[0], result);
}

} // namespace

// ---- measure()

TEST(Measure, TurnsAndTime) {
    const CoverageMetrics m = measure_path(Grid::from_ascii({"..", "@.", "@."}), {{0, 1}, {0, 0}, {0, 1}, {1, 1}, {2, 1}});
    EXPECT_EQ(m.path_length, 4u);
    EXPECT_EQ(turns(m), 3u);     // a U-turn = 2, then a 90 degree turn = 1
    EXPECT_EQ(time_cost(m), 10u); // 4 steps + 2 x 3 turns
    EXPECT_EQ(m.overlap_visits, 1u);
}

TEST(Measure, WayBackToTheStartIsNotCounted) {
    const CoverageMetrics m = measure_path(Grid(2, 2), {{0, 0}, {0, 1}, {1, 1}, {1, 0}, {0, 0}});
    EXPECT_EQ(m.covered_cells, 4u);
    EXPECT_EQ(m.path_length, 3u);
    EXPECT_EQ(turns(m), 2u);
    EXPECT_EQ(m.overlap_visits, 0u);
}

TEST(Measure, FindsEveryIllegalMove) {
    const Grid g = Grid::from_ascii({"...", ".@."});
    EXPECT_EQ(measure_path(g, {{0, 0}, {0, 2}}).invalid_moves, 1u);  // jump
    EXPECT_EQ(measure_path(g, {{0, 1}, {1, 0}}).invalid_moves, 1u);  // diagonal
    EXPECT_EQ(measure_path(g, {{0, 0}, {0, 0}}).invalid_moves, 1u);  // standing still
    EXPECT_EQ(measure_path(g, {{0, 1}, {1, 1}}).invalid_moves, 1u);  // obstacle
    EXPECT_EQ(measure_path(g, {{0, 0}, {-1, 0}}).invalid_moves, 1u); // outside the map
}

// ---- Maps

TEST(Maps, Upscale) {
    EXPECT_EQ(upscale(Grid::from_ascii({".@.", "..."}), 2).to_ascii(), "..##..\n..##..\n......\n......\n");
}
