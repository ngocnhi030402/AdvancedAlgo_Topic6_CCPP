#include "ccpp/ba_star.h"
#include "ccpp/grid.h"
#include "ccpp/metrics.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <cassert>
#include <iostream>
#include <queue>
#include <random>
#include <string>
#include <tuple>
#include <vector>

using namespace ccpp;

static Grid random_clutter(int rows, int cols, double density, uint32_t seed) {
    std::mt19937 rng(seed);
    Grid g(rows, cols, 0);
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            g.set_obstacle(r, c, rng() < density * 4294967296.0);
        }
    }
    g.set_obstacle(rows / 2, cols / 2, false);
    return g;
}

static std::vector<BaStarOptions> all_options() {
    std::vector<BaStarOptions> out;
    for (auto cost : {BaStarStartCost::EUCLIDEAN, BaStarStartCost::PATH_COST}) {
        for (auto sweep : {BaStarSweep::NORTH_SOUTH, BaStarSweep::EAST_WEST}) {
            for (bool turn : {false, true}) {
                for (bool fallback : {false, true}) {
                    out.push_back(BaStarOptions{cost, sweep, turn, fallback, false});
                }
            }
        }
    }
    return out;
}

// Reference: 0-1 Dijkstra over (cell, heading) states restricted to `allowed` cells.
// Returns (length, turns) of the lexicographically best route a -> b, including the turn from
// heading `in` and the turn into heading `out` (-1 = no constraint).
static std::pair<int, int> best_route(const Grid& g, const std::vector<uint8_t>& allowed, Cell a, Cell b,
                                      int in, int out) {
    using State = std::tuple<int, int, int, int, int>; // length, turns, r, c, heading
    std::priority_queue<State, std::vector<State>, std::greater<State>> pq;
    std::vector<uint8_t> done(g.cell_count() * 5, 0);
    pq.push({0, 0, a.r, a.c, in < 0 ? 4 : in});
    std::pair<int, int> best{1 << 30, 1 << 30};
    while (!pq.empty()) {
        auto [len, turns, r, c, h] = pq.top();
        pq.pop();
        if (len > best.first) break;
        const size_t id = g.index(r, c) * 5 + static_cast<size_t>(h);
        if (done[id]) continue;
        done[id] = 1;
        if (Cell{r, c} == b) {
            best = std::min(best, {len, turns + ((out >= 0 && h != 4 && h != out) ? 1 : 0)});
            continue;
        }
        for (int d = 0; d < 4; ++d) {
            const Cell q{r + kDr[static_cast<size_t>(d)], c + kDc[static_cast<size_t>(d)]};
            if (g.in_bounds(q) && allowed[g.index(q)]) {
                pq.push({len + 1, turns + ((h != 4 && h != d) ? 1 : 0), q.r, q.c, d});
            }
        }
    }
    return best;
}

static int dir_of(const Cell& a, const Cell& b) {
    for (int d = 0; d < 4; ++d) {
        if (Cell{a.r + kDr[static_cast<size_t>(d)], a.c + kDc[static_cast<size_t>(d)]} == b) return d;
    }
    return -1;
}

// Replays the path and checks it against the algorithm's rules, independently of the planner.
static void verify(const Grid& g, const Cell& start, const BaStarOptions& opt, const BaStarResult& res,
                   bool check_optimal_routes) {
    const auto& path = res.coverage.path;
    const auto& st = res.stats;
    const CoverageMetrics m = evaluate_coverage(g, start, res.coverage);
    assert(path.front() == start);
    assert(m.invalid_moves == 0);
    assert(res.coverage.success == (m.covered_cells == m.reachable_free_cells));
    if (opt.frontier_fallback) assert(res.coverage.success);
    assert(st.regions == st.backtracks + 1);
    assert(st.region_start.size() == st.regions && st.region_end.size() == st.regions);
    // Every BM move covers a new cell; every other move is backtracking.
    assert(m.path_length == m.covered_cells - 1 + st.backtrack_length);

    std::vector<uint8_t> covered(g.cell_count(), 0);
    covered[g.index(start)] = 1;
    auto open_count = [&](const Cell& p) {
        int n = 0;
        for (const Cell& q : g.neighbors4(p)) n += covered[g.index(q)] ? 0 : 1;
        return n;
    };
    for (size_t k = 0; k < st.regions; ++k) {
        for (size_t i = st.region_start[k] + 1; i <= st.region_end[k]; ++i) {
            assert(!covered[g.index(path[i])]);
            covered[g.index(path[i])] = 1;
        }
        assert(open_count(path[st.region_end[k]]) == 0); // Really a critical point
        if (k + 1 == st.regions) break;
        const size_t a = st.region_end[k];
        const size_t b = st.region_start[k + 1];
        for (size_t i = a; i <= b; ++i) assert(covered[g.index(path[i])]); // Online: only known tiles
        assert(open_count(path[b]) > 0);
        if (check_optimal_routes) {
            const int in = a > 0 ? dir_of(path[a - 1], path[a]) : -1;
            const int out = dir_of(path[b], path[b + 1]);
            const auto ref = best_route(g, covered, path[a], path[b], in, out);
            assert(static_cast<int>(b - a) == ref.first);
            if (opt.turn_aware) {
                int turns = 0;
                for (size_t i = (a > 0 ? a : a + 1); i <= b; ++i) {
                    turns += dir_of(path[i - 1], path[i]) != dir_of(path[i], path[i + 1]) ? 1 : 0;
                }
                assert(turns == ref.second);
            }
        }
    }
}

static void test_mu() {
    std::array<bool, 8> open{};
    std::array<bool, 8> blocked{};
    assert(ba_star_mu(open, blocked) == 0);
    open[0] = true;    // E open
    blocked[1] = true; // NE blocked
    assert(ba_star_mu(open, blocked) == 1);
    blocked[7] = true; // SE blocked
    assert(ba_star_mu(open, blocked) == 2);

    // An open north neighbour never counts.
    std::array<bool, 8> north{};
    north[2] = true;
    std::array<bool, 8> rest;
    rest.fill(true);
    rest[2] = false;
    assert(ba_star_mu(north, rest) == 0);
}

static void test_empty_room_is_one_sweep() {
    Grid g(10, 12, 0);
    for (auto sweep : {BaStarSweep::NORTH_SOUTH, BaStarSweep::EAST_WEST}) {
        BaStarOptions opt;
        opt.sweep = sweep;
        const BaStarResult res = run_ba_star(g, Cell{0, 0}, opt);
        verify(g, Cell{0, 0}, opt, res, true);
        const CoverageMetrics m = evaluate_coverage(g, Cell{0, 0}, res.coverage);
        assert(res.coverage.success && res.stats.backtracks == 0);
        assert(m.path_length == 119 && m.overlap_visits == 0);
        // 12 columns (or 10 rows) joined by U-shaped double turns.
        assert(m.turn_count == (sweep == BaStarSweep::NORTH_SOUTH ? 22u : 18u));
    }
}

static void test_small_and_invalid_inputs() {
    Grid one(1, 1, 0);
    assert(run_ba_star(one, Cell{0, 0}).coverage.success);
    assert(run_ba_star(one, Cell{0, 0}).coverage.path.size() == 1);

    Grid corridor(1, 10, 0);
    const BaStarResult res = run_ba_star(corridor, Cell{0, 4});
    assert(res.coverage.success && res.stats.backtracks == 1);
    assert(res.coverage.path.size() - 1 == 5 + 5 + 4); // East end, back to start, west end

    Grid wall = Grid::from_ascii({"#."});
    assert(!run_ba_star(wall, Cell{0, 0}).coverage.success);
    assert(!run_ba_star(wall, Cell{5, 5}).coverage.success);
    assert(run_ba_star(wall, Cell{0, 0}).coverage.path.empty());
}

static void test_random_maps_all_options() {
    size_t runs = 0;
    size_t paper_incomplete = 0;
    for (uint32_t seed = 1; seed <= 60; ++seed) {
        const int rows = 5 + static_cast<int>(seed % 14);
        const int cols = 5 + static_cast<int>((seed * 7) % 17);
        const Grid g = random_clutter(rows, cols, 0.05 * (seed % 8), seed);
        const Cell start{rows / 2, cols / 2};
        for (const BaStarOptions& opt : all_options()) {
            const BaStarResult res = run_ba_star(g, start, opt);
            verify(g, start, opt, res, true);
            ++runs;
            paper_incomplete += res.coverage.success ? 0 : 1;
        }
    }
    std::cout << "  random clutter: " << runs << " runs verified, " << paper_incomplete
              << " incomplete without frontier_fallback\n";
}

static void test_structured_maps() {
    for (uint32_t seed : {3u, 17u, 29u}) {
        const std::vector<Grid> maps = {generate_open_room(24, 24, 4, seed), generate_multi_room(24, 24, 2, 2, seed),
                                        generate_maze_map(24, 24, 2, 0.2, seed),
                                        generate_partial_obstacle_room(32, 32, 12, seed),
                                        generate_office_floorplan(64, 64)};
        for (const Grid& g : maps) {
            const Cell start = g.find_first_free();
            for (const BaStarOptions& opt : all_options()) {
                verify(g, start, opt, run_ba_star(g, start, opt), false);
            }
        }
    }
}

// The published rule misses cells when the uncovered area extends past both ends of a covered
// column, because no tile is then a "corner". The fallback must fix exactly this case.
static void test_paper_rule_gap_and_fallback() {
    bool found = false;
    for (int rows = 3; rows <= 7 && !found; ++rows) {
        for (uint32_t seed = 1; seed <= 200 && !found; ++seed) {
            const Grid g = random_clutter(rows, 6, 0.25, seed);
            const Cell start{rows / 2, 3};
            const BaStarResult paper = run_ba_star(g, start, ba_star_paper_options());
            if (paper.coverage.success) continue;
            found = true;
            assert(!paper.coverage.note.empty());
            BaStarOptions fixed = ba_star_paper_options();
            fixed.frontier_fallback = true;
            const BaStarResult ok = run_ba_star(g, start, fixed);
            assert(ok.coverage.success && ok.stats.fallbacks_used >= 1);
        }
    }
    assert(found);
}

static void test_spt_diagnostic() {
    BaStarOptions opt;
    opt.measure_spt = true;
    const Grid g = generate_office_floorplan(64, 64);
    const Cell start = g.find_first_free();
    const BaStarResult a = run_ba_star(g, start, opt);
    const BaStarResult b = run_ba_star(g, start);
    assert(a.coverage.path == b.coverage.path); // Measuring must not change the result
    assert(a.stats.spt_length > 0.0);
    assert(a.stats.spt_length <= static_cast<double>(a.stats.backtrack_length) + 1e-9);
    assert(a.stats.spt_segments >= a.stats.backtracks);
}

int main() {
    test_mu();
    test_empty_room_is_one_sweep();
    test_small_and_invalid_inputs();
    test_random_maps_all_options();
    test_structured_maps();
    test_paper_rule_gap_and_fallback();
    test_spt_diagnostic();
    std::cout << "[PASS] test_ba_star\n";
    return 0;
}
