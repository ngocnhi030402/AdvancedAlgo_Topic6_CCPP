#include "ccpp/grid.h"
#include "ccpp/metrics.h"
#include "ccpp/stc.h"
#include "ccpp/stc_opt.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <vector>

using namespace ccpp;

static void verify_stc_invariants(const Grid& g, const Cell& start,
                                  const StcResult& res, bool expect_closed) {
    assert(res.coverage.success);
    assert(res.stats.verified_single_visit);
    assert(res.stats.tree_edges + 1 == res.stats.visited_mega_cells);

    CoverageMetrics m = evaluate_coverage(g, start, res.coverage);
    assert(m.invalid_moves == 0);
    assert(m.overlap_visits == 0);
    assert(m.covered_cells == res.stats.visited_mega_cells * 4);
    assert(m.is_closed_tour == expect_closed);
    if (expect_closed) {
        assert(m.path_length == res.stats.visited_mega_cells * 4);
        assert(m.turn_count == res.stats.formula_turns);
    } else {
        assert(m.path_length == res.stats.visited_mega_cells * 4 - 1);
    }
    assert(m.energy_cost == static_cast<double>(m.path_length) + static_cast<double>(m.turn_count));
}

static void test_single_mega_cell() {
    Grid g(2, 2, 0);
    for (StcOrder order : {StcOrder::CCW, StcOrder::CW}) {
        StcOptions opt;
        opt.order = order;
        StcResult res = run_stc(g, Cell{0, 0}, opt);
        verify_stc_invariants(g, Cell{0, 0}, res, true);
        assert(res.stats.formula_turns == 4);
    }
}

static void test_hand_traced_small_trees() {
    // 2x4 grid = 1x2 mega-cells -> 2-node tree -> exact 4 turns
    Grid g2(2, 4, 0);
    StcResult r2 = run_stc(g2, Cell{0, 0});
    verify_stc_invariants(g2, Cell{0, 0}, r2, true);
    assert(r2.stats.formula_turns == 4);

    // 4x4 grid with bottom-left 2x2 blocked -> 3-node L-tree -> exact 6 turns
    Grid g3 = Grid::from_ascii({
        "....",
        "....",
        "##..",
        "##.."
    });
    StcResult r3 = run_stc(g3, Cell{0, 0});
    verify_stc_invariants(g3, Cell{0, 0}, r3, true);
    assert(r3.stats.formula_turns == 6);
}

static void test_all_strategies_and_orders() {
    Grid room = generate_open_room(24, 24, 4, 17);
    Grid maze = generate_maze_map(24, 24, 2, 0.25, 29);

    const std::vector<StcTreeStrategy> strategies = {
        StcTreeStrategy::DFS,
        StcTreeStrategy::BFS,
        StcTreeStrategy::HORIZONTAL_BIAS,
        StcTreeStrategy::VERTICAL_BIAS,
        StcTreeStrategy::AUTO_STRAIGHT
    };

    for (const Grid* g : {&room, &maze}) {
        Cell start = g->find_first_free();
        for (auto s : strategies) {
            for (StcOrder ord : {StcOrder::CCW, StcOrder::CW}) {
                StcOptions opt;
                opt.tree_strategy = s;
                opt.order = ord;
                opt.return_to_start = true;
                StcResult res = run_stc(*g, start, opt);
                verify_stc_invariants(*g, start, res, true);

                opt.return_to_start = false;
                StcResult open_res = run_stc(*g, start, opt);
                verify_stc_invariants(*g, start, open_res, false);
            }
        }
    }
}

static void test_partial_mega_cell_omission_and_blocked_start() {
    Grid g = Grid::from_ascii({
        "....",
        "....",
        "..#.",
        "...."
    });
    StcResult res = run_stc(g, Cell{0, 0});
    verify_stc_invariants(g, Cell{0, 0}, res, true);
    assert(res.stats.free_mega_cells == 3);
    assert(res.stats.partial_mega_cells == 1);
    assert(res.stats.omitted_free_in_partial == 3);
    assert(res.stats.visited_mega_cells == 3);

    CoverageMetrics m = evaluate_coverage(g, Cell{0, 0}, res.coverage);
    assert(m.free_cells == 15);
    assert(m.covered_cells == 12);
    assert(std::abs(m.coverage_pct - 80.0) < 1e-9);

    StcResult bad_start = run_stc(g, Cell{3, 3});
    assert(!bad_start.coverage.success);

    Grid odd_g(5, 5, 0);
    StcResult odd_res = run_stc(odd_g, Cell{0, 0});
    verify_stc_invariants(odd_g, Cell{0, 0}, odd_res, true);
    assert(odd_res.stats.omitted_free_in_partial == 9);
}

static void test_disconnected_component_reported() {
    Grid g = Grid::from_ascii({
        "..##..",
        "..##..",
        "..##..",
        "..##.."
    });
    StcResult res = run_stc(g, Cell{0, 0});
    verify_stc_invariants(g, Cell{0, 0}, res, true);
    assert(res.stats.visited_mega_cells == 2);
    assert(res.stats.disconnected_free_mega_cells == 2);
    assert(res.stats.omitted_free_in_disconnected == 8);
}

static void test_downsample_floorplan_and_movingai_roundtrip() {
    Grid fp = generate_office_floorplan(64, 64);
    assert(fp.free_count() > 0 && fp.free_count() < fp.cell_count());

    Cell start = find_largest_free_mega_start(fp);
    StcResult res = run_stc(fp, start);
    verify_stc_invariants(fp, start, res, true);

    Grid ds_maj = downsample_grid(fp, 32, 32, 0.50);
    Grid ds_cons = downsample_grid(fp, 32, 32, 0.01);
    assert(ds_cons.free_count() <= ds_maj.free_count());

    const std::string tmp_path = "test_roundtrip_tmp.map";
    fp.save_movingai_map(tmp_path);
    Grid loaded = Grid::load_movingai_map(tmp_path);
    std::filesystem::remove(tmp_path);
    assert(loaded.rows() == fp.rows() && loaded.cols() == fp.cols());
    assert(loaded.to_ascii() == fp.to_ascii());
}

static void test_stc_opt_and_exact_solver() {
    // 2x2 mega-cell (4x4 fine) open grid: every spanning tree is a 4-vertex path
    // with 2 leaves (2 turns each) and 2 bends (2 turns each) = 8 turns total.
    Grid g22(4, 4, 0);
    bool proven = false;
    size_t explored = 0;
    size_t opt_turns = solve_exact_min_turns_stc(g22, Cell{0, 0}, &explored, &proven);
    assert(proven && opt_turns == 8);

    // 3x3 mega-cell (6x6 fine) open grid: exact optimum <= STC-Opt <= STC-DFS
    Grid g33(6, 6, 0);
    size_t opt33 = solve_exact_min_turns_stc(g33, Cell{0, 0}, &explored, &proven);
    StcOptResult res_opt = run_stc_opt(g33, Cell{0, 0});
    StcResult res_dfs = run_stc(g33, Cell{0, 0});
    assert(proven && opt33 > 0);
    assert(opt33 <= res_opt.stats.formula_turns);
    assert(res_opt.stats.formula_turns <= res_dfs.stats.formula_turns);

    std::vector<Grid> maps = {
        generate_open_room(20, 20, 0, 1),
        generate_open_room(32, 32, 6, 42),
        generate_multi_room(32, 32, 2, 2, 99),
        generate_maze_map(32, 32, 2, 0.35, 7)
    };
    for (const auto& g : maps) {
        Cell start = g.find_first_free();
        StcResult base = run_stc(g, start, StcOptions{StcOrder::CCW, StcTreeStrategy::DFS, true, 0});
        StcOptResult opt = run_stc_opt(g, start);
        assert(opt.coverage.success && opt.stats.verified_single_visit);

        CoverageMetrics m_base = evaluate_coverage(g, start, base.coverage);
        CoverageMetrics m_opt = evaluate_coverage(g, start, opt.coverage);
        assert(m_opt.invalid_moves == 0 && m_opt.overlap_visits == 0);
        assert(m_opt.covered_cells == m_base.covered_cells);
        assert(m_opt.path_length == m_base.path_length);
        assert(m_opt.turn_count == opt.stats.formula_turns);
        assert(m_opt.turn_count <= m_base.turn_count);
    }
}

int main() {
    test_single_mega_cell();
    test_hand_traced_small_trees();
    test_all_strategies_and_orders();
    test_partial_mega_cell_omission_and_blocked_start();
    test_disconnected_component_reported();
    test_downsample_floorplan_and_movingai_roundtrip();
    test_stc_opt_and_exact_solver();
    std::cout << "[PASS] test_stc\n";
    return 0;
}
