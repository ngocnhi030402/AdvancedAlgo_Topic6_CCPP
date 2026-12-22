#include "ccpp/grid.h"
#include "ccpp/metrics.h"
#include "ccpp/wavefront.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
#include <set>
#include <vector>

using namespace ccpp;

// Trường chamfer được làm tròn tới 1e-6 nên sai số cho phép là 1e-5.
static bool near(double a, double b) { return std::abs(a - b) < 1e-5; }

static std::vector<WavefrontOptions> all_options() {
    std::vector<WavefrontOptions> out;
    for (WaveField f : {WaveField::MANHATTAN, WaveField::CHAMFER, WaveField::NONE}) {
        for (double w : {0.0, 1.0, 3.0}) {
            WavefrontOptions o;
            o.field = f;
            o.turn_weight = w;
            out.push_back(o);
        }
    }
    return out;
}

// Bước 1: số trên từng ô đúng với tính tay.
static void test_field_values() {
    const Grid g = Grid::from_ascii({
        "...",
        ".#.",
        "..."});
    const auto m = compute_wave_field(g, Cell{0, 0}, WaveField::MANHATTAN);
    const std::vector<double> expect = {0, 1, 2, 1, -1, 3, 2, 3, 4};
    assert(m == expect);

    // Chamfer trên bản đồ trống: đường chéo dài sqrt(2); bị tường ở giữa thì không được cắt góc.
    const auto open = compute_wave_field(Grid(3, 3), Cell{0, 0}, WaveField::CHAMFER);
    assert(near(open[4], std::sqrt(2.0)) && near(open[8], 2.0 * std::sqrt(2.0)));
    const auto walled = compute_wave_field(g, Cell{0, 0}, WaveField::CHAMFER);
    assert(near(walled[8], 4.0));

    // Ô không tới được giữ giá trị -1.
    const auto split = compute_wave_field(Grid::from_ascii({".#."}), Cell{0, 0}, WaveField::MANHATTAN);
    assert(near(split[0], 0) && near(split[1], -1) && near(split[2], -1));
}

// Cơ sở của 3 chế độ turn_weight: hai ô kề nhau luôn có D lệch đúng 1.
static void test_neighbors_differ_by_one() {
    const Grid g = generate_office_floorplan(64, 64);
    const Cell goal = g.find_first_free();
    const auto dist = compute_wave_field(g, goal, WaveField::MANHATTAN);
    for (int r = 0; r < g.rows(); ++r) {
        for (int c = 0; c < g.cols(); ++c) {
            if (!g.is_free(r, c) || dist[g.index(r, c)] < 0) continue;
            for (const Cell& y : g.neighbors4(Cell{r, c})) {
                assert(near(std::abs(dist[g.index(r, c)] - dist[g.index(y)]), 1.0));
            }
        }
    }
}

// Đường đi tính tay: 1 hàng 5 ô, xuất phát ở giữa.
static void test_hand_traced_corridor() {
    const Grid g(1, 5);
    const auto res = run_wavefront(g, Cell{0, 2});
    const std::vector<Cell> expect = {{0, 2}, {0, 3}, {0, 4}, {0, 3}, {0, 2}, {0, 1}, {0, 0}};
    assert(res.coverage.path == expect);
    assert(res.stats.dead_ends == 1 && res.stats.relocation_moves == 3);
    assert(res.stats.wave_expanded == 5 && res.stats.relocation_expanded == 3);
    const auto m = evaluate_coverage(g, Cell{0, 2}, res.coverage);
    assert(m.path_length == 6 && m.turn_count == 1 && m.uturn_count == 1 && m.overlap_visits == 2);
}

using Path = std::vector<Cell>;

static Path path_with(const Grid& g, const Cell& start, double turn_weight) {
    WavefrontOptions o;
    o.turn_weight = turn_weight;
    return run_wavefront(g, start, o).coverage.path;
}

// Đường đi chính xác cho từng chế độ turn_weight, và các giá trị trong cùng một chế độ cho cùng kết quả.
static void test_turn_weight_modes() {
    const Grid square(3, 3);
    const Path base = {{0, 0}, {0, 1}, {0, 2}, {1, 2}, {2, 2}, {2, 1}, {1, 1}, {1, 0}, {2, 0}};
    const Path straight = {{0, 0}, {0, 1}, {0, 2}, {1, 2}, {2, 2}, {2, 1}, {2, 0}, {1, 0}, {1, 1}};
    assert(path_with(square, Cell{0, 0}, 0.0) == base);
    assert(path_with(square, Cell{0, 0}, 1.0) == straight);

    const Grid notch = Grid::from_ascii({"#..", "...", "..."});
    const Path tie_only = {{2, 2}, {1, 2}, {0, 2}, {0, 1}, {1, 1}, {1, 0}, {2, 0}, {2, 1}};
    const Path low_turn = {{2, 2}, {1, 2}, {0, 2}, {0, 1}, {1, 1}, {2, 1}, {2, 0}, {1, 0}};
    for (double w : {0.5, 1.0, 1.9}) assert(path_with(notch, Cell{2, 2}, w) == tie_only);
    for (double w : {2.1, kLowTurnWeight, 100.0}) assert(path_with(notch, Cell{2, 2}, w) == low_turn);
    assert(count_turns(tie_only) == 5 && count_turns(low_turn) == 4);
}

// ---- Đối chiếu với bản cài đặt ngây thơ, viết khác hẳn bản chính ----

static Grid random_grid(std::mt19937& rng, int max_side, int obstacle_percent) {
    Grid g(1 + static_cast<int>(rng() % static_cast<uint32_t>(max_side)),
           1 + static_cast<int>(rng() % static_cast<uint32_t>(max_side)));
    for (int r = 0; r < g.rows(); ++r) {
        for (int c = 0; c < g.cols(); ++c) {
            g.set_obstacle(r, c, static_cast<int>(rng() % 100) < obstacle_percent);
        }
    }
    g.set_obstacle(0, 0, false);
    return g;
}

static Path naive_wavefront(const Grid& g, const Cell& start, const std::vector<double>& dist, double w) {
    Path path = {start};
    std::set<Cell> covered = {start};
    while (true) {
        const Cell cur = path.back();
        // Mọi đường ngắn nhất từ cur, theo thứ tự BFS N, E, S, W.
        std::vector<Path> queue = {{cur}};
        std::set<Cell> seen = {cur};
        std::vector<Path> nearest;
        for (size_t i = 0; i < queue.size(); ++i) {
            const Path p = queue[i];
            if (!nearest.empty() && p.size() >= nearest.front().size()) break;
            for (const Cell& y : g.neighbors4(p.back())) {
                if (!seen.insert(y).second) continue;
                Path q = p;
                q.push_back(y);
                if (!covered.count(y)) nearest.push_back(q);
                queue.push_back(q);
            }
        }
        if (nearest.empty()) return path;
        auto score = [&](const Path& q) {
            double s = dist[g.index(q.back())];
            if (q.size() == 2 && path.size() >= 2) {
                const Cell& prev = path[path.size() - 2];
                const bool turns = (q[1].r - cur.r != cur.r - prev.r) || (q[1].c - cur.c != cur.c - prev.c);
                if (turns) s -= w;
            }
            return s;
        };
        const Path* best = &nearest.front();
        for (const Path& q : nearest) if (score(q) > score(*best)) best = &q;
        covered.insert(best->back());
        path.insert(path.end(), best->begin() + 1, best->end());
    }
}

static void test_matches_naive_simulator() {
    std::mt19937 rng(7);
    for (int round = 0; round < 400; ++round) {
        const Grid g = random_grid(rng, 8, 25);
        const std::vector<uint8_t> reach = g.reachable_mask(Cell{0, 0});
        std::vector<Cell> cells;
        for (int r = 0; r < g.rows(); ++r) {
            for (int c = 0; c < g.cols(); ++c) if (reach[g.index(r, c)]) cells.push_back(Cell{r, c});
        }
        for (WavefrontOptions o : all_options()) {
            const Cell start = cells[rng() % cells.size()];
            o.use_custom_goal = true;
            o.goal = cells[rng() % cells.size()];
            const auto res = run_wavefront(g, start, o);
            const auto dist = compute_wave_field(g, o.goal, o.field);
            assert(res.coverage.path == naive_wavefront(g, start, dist, o.turn_weight));
            assert(res.stats.wave_expanded == cells.size());
            assert(res.coverage.nodes_expanded == res.stats.wave_expanded + res.stats.relocation_expanded);
            if (o.field == WaveField::NONE) {
                for (double v : dist) assert(near(v, 0.0) || near(v, -1.0));
            }
        }
    }
}

// Tính đúng: mọi cấu hình đều phủ 100% vùng tới được, bằng các bước hợp lệ.
static void test_complete_on_all_configs() {
    const std::vector<Grid> maps = {
        Grid(1, 1), Grid(7, 9), generate_office_floorplan(64, 64),
        generate_maze_map(40, 40, 1, 0.0, 7), generate_partial_obstacle_room(32, 32, 20, 7)};
    for (const Grid& g : maps) {
        const Cell start = g.find_first_free();
        for (WavefrontOptions o : all_options()) {
            for (bool far_goal : {false, true}) {
                if (far_goal) {
                    const auto dist = compute_wave_field(g, start, WaveField::MANHATTAN);
                    size_t far = g.index(start);
                    for (size_t i = 0; i < dist.size(); ++i) if (dist[i] > dist[far]) far = i;
                    o.use_custom_goal = true;
                    o.goal = Cell{static_cast<int>(far) / g.cols(), static_cast<int>(far) % g.cols()};
                }
                const auto res = run_wavefront(g, start, o);
                const auto m = evaluate_coverage(g, start, res.coverage);
                assert(res.coverage.success && res.coverage.path.front() == start);
                assert(m.invalid_moves == 0);
                assert(m.covered_cells == m.reachable_free_cells);
                assert(m.path_length + 1 == m.reachable_free_cells + m.overlap_visits); // L = (n-1) + số lần đi lại
                // Mỗi lần thoát kẹt phủ đúng 1 ô mới, phần còn lại là đi lại.
                assert(res.stats.relocation_moves == m.overlap_visits + res.stats.dead_ends);
                assert(run_wavefront(g, start, o).coverage.path == res.coverage.path); // tất định
            }
        }
    }
}

// Mỗi lần phủ thêm một ô, ô đó phải là ô chưa phủ gần nhất tính từ ô mới phủ trước đó (BFS độc lập).
// Cận xấp xỉ O(log n) trong báo cáo dựa trên tính chất này.
static void test_always_goes_to_nearest_uncovered() {
    const Grid g = downsample_grid(generate_office_floorplan(64, 64), 32, 32, 0.5);
    const Cell start = g.find_first_free();
    for (const WavefrontOptions& o : all_options()) {
        const auto path = run_wavefront(g, start, o).coverage.path;
        std::vector<uint8_t> covered(g.cell_count(), 0);
        covered[g.index(path[0])] = 1;
        size_t last_new = 0;
        for (size_t i = 1; i < path.size(); ++i) {
            if (covered[g.index(path[i])]) continue;
            const auto dist = compute_wave_field(g, path[last_new], WaveField::MANHATTAN);
            double nearest = 1e18;
            for (size_t k = 0; k < dist.size(); ++k) {
                if (dist[k] >= 0 && !covered[k]) nearest = std::min(nearest, dist[k]);
            }
            assert(near(static_cast<double>(i - last_new), nearest));
            covered[g.index(path[i])] = 1;
            last_new = i;
        }
        assert(last_new + 1 == path.size()); // đường đi kết thúc ngay khi phủ xong ô cuối
    }
}

static void test_invalid_inputs() {
    const Grid g = Grid::from_ascii({".#."});
    assert(!run_wavefront(g, Cell{0, 1}).coverage.success);  // start là vật cản
    assert(!run_wavefront(g, Cell{-1, 0}).coverage.success); // start ngoài bản đồ
    WavefrontOptions o;
    o.use_custom_goal = true;
    o.goal = Cell{0, 2};                                     // goal ở vùng khác
    const auto res = run_wavefront(g, Cell{0, 0}, o);
    assert(!res.coverage.success && res.coverage.path.empty() && !res.coverage.note.empty());
}

int main() {
    test_field_values();
    test_neighbors_differ_by_one();
    test_hand_traced_corridor();
    test_turn_weight_modes();
    test_matches_naive_simulator();
    test_complete_on_all_configs();
    test_always_goes_to_nearest_uncovered();
    test_invalid_inputs();
    std::cout << "[PASS] test_wavefront\n";
    return 0;
}
