// The rules of planners.h, checked on every algorithm.
#include "ccpp/planners.h"

#include <gtest/gtest.h>

using namespace ccpp;

namespace ccpp {
void PrintTo(const PlannerInfo& p, std::ostream* os) { *os << p.name; }
}

namespace {

struct Case {
    std::string name;
    Grid grid;
};

const std::vector<Case>& cases() {
    static const std::vector<Case> all = [] {
        std::vector<Case> v = {
            {"single_cell", Grid(1, 1)},
            {"corridor_1x9", Grid(1, 9)},
            {"open_odd_7x9", Grid(7, 9)},
            {"pillar_ring", Grid::from_ascii({".....", ".@@@.", ".@@@.", "....."})},
        };
        for (const char* map : {"room-32-32-4", "maze-32-32-2", "random-32-32-20", "den312d", "Berlin_1_256"})
            v.push_back({map, Grid::load_movingai_map(std::string(CCPP_MAPS_DIR) + "/dev/" + map + ".map")});
        return v;
    }();
    return all;
}

class Contract : public testing::TestWithParam<PlannerInfo> {
protected:
    // Plans and checks the path. Only an algorithm that need not cover everything may refuse a start.
    void plan_and_check(const Grid& g, const Cell& start, bool must_cover) {
        const CoverageResult result = GetParam().fn(g, start);
        const CoverageMetrics m = measure(g, start, result);
        EXPECT_TRUE(GetParam().fn(g, start).path == result.path) << "another path for the same input";
        if (result.path.empty()) {
            EXPECT_FALSE(must_cover) << "refused: " << result.note;
            EXPECT_FALSE(result.note.empty()) << "give the reason in note";
            return;
        }
        EXPECT_TRUE(result.path.front() == start) << "path must begin at start";
        EXPECT_EQ(m.invalid_moves, 0u) << "blocked cells or jumps";
        if (must_cover) {
            EXPECT_EQ(m.covered_cells, m.reachable_free_cells) << "missed cells";
        }
    }
};

} // namespace

TEST_P(Contract, ValidPathOnEveryMap) {
    for (const Case& c : cases()) {
        SCOPED_TRACE(c.name);
        plan_and_check(c.grid, find_largest_free_mega_start(c.grid), GetParam().covers == Covers::EveryMap);
    }
}

// The main comparison runs on doubled maps: there STC must cover everything too.
TEST_P(Contract, ValidPathOnDoubledMaps) {
    for (const Case& c : cases()) {
        if (c.grid.free_count() > 4000) continue; // keep the test fast
        SCOPED_TRACE(c.name);
        const Grid g = upscale(c.grid, 2);
        plan_and_check(g, find_largest_free_mega_start(g), GetParam().covers != Covers::NoPromise);
    }
}

TEST_P(Contract, ValidPathFromEveryStart) {
    const Grid g = Grid::from_ascii({"...@....", "...@....", "........", "...@...."});
    for (int r = 0; r < g.rows(); ++r)
        for (int c = 0; c < g.cols(); ++c) {
            if (!g.is_free(r, c)) continue;
            SCOPED_TRACE("start (" + std::to_string(r) + "," + std::to_string(c) + ")");
            plan_and_check(g, {r, c}, GetParam().covers == Covers::EveryMap);
        }
}

INSTANTIATE_TEST_SUITE_P(All, Contract, testing::ValuesIn(all_planners()),
                         [](const testing::TestParamInfo<PlannerInfo>& info) { return info.param.name; });
