// Unit tests of what turns a path into the numbers of the report: measure(), the maps, the optimum.
#include "ccpp/exact.h"
#include "ccpp/mapgen.h"
#include "ccpp/planners.h"

#include <gtest/gtest.h>

#include <stdexcept>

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

// The resolution experiment: a merged cell is blocked if at least half of its 4 cells were.
TEST(Maps, HalfTheResolution) {
    const Grid g = Grid::from_ascii({"..@...", ".@..@.", "@@.@..", "@@....", ".@@@..", ".@.@@."});
    EXPECT_EQ(downsample_grid(g, 3, 3).to_ascii(), "...\n#..\n##.\n");
}

TEST(Maps, LargestComponent) {
    EXPECT_EQ(largest_component(Grid::from_ascii({"..@.", "@@..", "...@"})).to_ascii(), "###.\n##..\n...#\n");
}

// If one of these fails, the generated maps, and with them the results of the report, have changed.
TEST(Maps, SameSeedGivesTheSameMap) {
    EXPECT_EQ(gen_room(11, 11, 4, 1).to_ascii(), "...........\n"
                                                 "...#...#...\n"
                                                 "...#...#...\n"
                                                 "##.###.##.#\n"
                                                 "...#.......\n"
                                                 "...#...#...\n"
                                                 "...#...#...\n"
                                                 ".#####.##.#\n"
                                                 ".......#...\n"
                                                 "...#...#...\n"
                                                 "...#.......\n");
    EXPECT_EQ(gen_office(96, 128, 1).free_count(), 9322u);
    EXPECT_EQ(gen_random(64, 64, 0.2, 1).free_count(), 3287u); // about 80 % of 4096
}

TEST(Maps, GeneratedMapsAreConnected) {
    const Grid room = gen_room(64, 64, 11, 1), maze = gen_maze(65, 65, 3, 1), office = gen_office(96, 128, 1);
    for (const Grid& g : {room, maze, office}) EXPECT_EQ(largest_component(g).free_count(), g.free_count());
    EXPECT_EQ(maze.free_count(), 16u * 16 * 9 + 255 * 3); // 16 x 16 blocks, joined by 255 openings: no loops
}

// ---- The baseline

TEST(Baseline, DfsWalksBackWhenStuck) {
    const std::vector<Cell> expected = {{0, 1}, {0, 2}, {0, 3}, {0, 2}, {0, 1}, {0, 0}, {0, 1}};
    EXPECT_TRUE(plan_naive_dfs(Grid(1, 4), {0, 1}).path == expected);
}

// ---- Exact optimum, on maps small enough to check by hand

TEST(Exact, KnownOptima) {
    const Grid corridor(1, 6);
    EXPECT_EQ(exact_cost(corridor, {0, 0}, 1, 2), 5u);
    EXPECT_EQ(exact_cost(corridor, {0, 2}, 1, 0), 7u);  // 2 steps to the near end, then 5 back
    EXPECT_EQ(exact_cost(corridor, {0, 2}, 1, 2), 11u); // and one U-turn
    const Grid room(3, 3);
    EXPECT_EQ(exact_cost(room, {0, 0}, 1, 0), 8u); // every cell once
    EXPECT_EQ(exact_cost(room, {0, 0}, 0, 1), 4u); // zigzag or spiral
    EXPECT_EQ(exact_cost(room, {0, 1}, 1, 0), 9u); // from the middle of a side one cell is visited twice
}

TEST(Exact, RefusesWhatItCannotSolve) {
    EXPECT_THROW(exact_cost(Grid(1, 17), {0, 0}, 1, 0), std::invalid_argument); // more than 16 cells
    EXPECT_THROW(exact_cost(Grid::from_ascii({".@."}), {0, 0}, 1, 0), std::invalid_argument); // out of reach
}
