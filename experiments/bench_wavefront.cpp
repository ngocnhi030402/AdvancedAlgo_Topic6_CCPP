// Thực nghiệm Wavefront và Wavefront-Opt:  bench_wavefront [results_dir] [maps_dir]
// Mọi metric lấy từ measure() trong planners.h: quay đầu = 2 lần quay, thời gian = số bước + 2 x số lần quay.
//
//   wavefront_metrics.csv   bản đồ báo cáo x 30 ô xuất phát x 5 biến thể
//   wavefront_runtime.csv   thời gian và bộ nhớ trên các bản đồ báo cáo, cùng 30 ô xuất phát
//   wavefront_tuning.csv    độ nhạy turn_weight trên maps/dev (chỉ để chọn tham số, không báo cáo)
//   wavefront_gap.csv       độ dài so với tối ưu (vét cạn) trên bản đồ tối đa 16 ô
//   wavefront_scaling.csv   thời gian chạy theo kích thước, trung vị 30 lần đo
//   wavefront_paths.csv     đường đi trên floorplan_office_64 để vẽ hình
#include "ccpp/planners.h"
#include "ccpp/wavefront.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

using namespace ccpp;

namespace {

constexpr int kStarts = 30;           // số ô xuất phát ngẫu nhiên mỗi bản đồ
constexpr int kTimingReps = 30;       // số lần đo thời gian
constexpr uint32_t kReportSeed = 2026;
constexpr uint32_t kTuneSeed = 7;
constexpr double kMinReachable = 0.5; // bỏ bản đồ bị vỡ vụn khi hạ độ phân giải
constexpr size_t kMaxExactCells = 16;

struct Variant {
    std::string name;
    WaveField field;
    double turn_weight;
};
const std::vector<Variant> kVariants = {
    {"Wavefront", WaveField::MANHATTAN, 0.0},
    {"Wavefront-Opt", WaveField::MANHATTAN, kLowTurnWeight},
    {"TieStraight", WaveField::MANHATTAN, 1.0}, // chỉ ưu tiên đi thẳng khi hoà
    {"Chamfer", WaveField::CHAMFER, 0.0},       // sóng 8 hướng
    {"NoWave", WaveField::NONE, 0.0},           // tắt sóng
};

struct MapCase {
    std::string name, base;
    Grid grid;
    std::vector<Cell> cells; // vùng liên thông lớn nhất
};

WavefrontOptions options_of(WaveField field, double turn_weight) {
    WavefrontOptions o;
    o.field = field;
    o.turn_weight = turn_weight;
    return o;
}

std::vector<Cell> largest_component(const Grid& g) {
    std::vector<uint8_t> seen(g.cell_count(), 0);
    std::vector<Cell> best;
    for (int r = 0; r < g.rows(); ++r) {
        for (int c = 0; c < g.cols(); ++c) {
            if (!g.is_free(r, c) || seen[g.index(r, c)]) continue;
            std::vector<Cell> comp = {Cell{r, c}};
            seen[g.index(r, c)] = 1;
            for (size_t i = 0; i < comp.size(); ++i) {
                for (const Cell& y : g.neighbors4(comp[i])) {
                    if (seen[g.index(y)]) continue;
                    seen[g.index(y)] = 1;
                    comp.push_back(y);
                }
            }
            if (comp.size() > best.size()) best = std::move(comp);
        }
    }
    std::sort(best.begin(), best.end());
    return best;
}

Grid crop(const Grid& src, int r0, int c0, int size) {
    Grid out(size, size);
    for (int r = 0; r < size; ++r) {
        for (int c = 0; c < size; ++c) out.set_obstacle(r, c, src.is_obstacle(r0 + r, c0 + c));
    }
    return out;
}

double median(std::vector<double> v) {
    std::sort(v.begin(), v.end());
    const size_t n = v.size();
    return (n % 2) ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

std::ofstream open_csv(const std::string& path, const std::string& header) {
    std::ofstream f(path, std::ios::trunc);
    if (!f) throw std::runtime_error("cannot write " + path);
    f << header << '\n';
    return f;
}

// Chạy một cấu hình và dừng ngay nếu đường đi sai hoặc không phủ hết.
CoverageMetrics checked(const Grid& g, const Cell& s, const WavefrontResult& res) {
    const CoverageMetrics m = measure(g, s, res.coverage);
    if (!res.coverage.success || m.invalid_moves > 0 || m.covered_cells != m.reachable_free_cells) {
        throw std::logic_error("invalid or incomplete path");
    }
    return m;
}

std::vector<MapCase> report_maps(const std::string& maps_dir) {
    std::vector<MapCase> out;
    auto add = [&](const std::string& name, const std::string& base, Grid g) {
        auto cells = largest_component(g);
        const bool ok = !cells.empty() && static_cast<double>(cells.size()) >=
                                              kMinReachable * static_cast<double>(g.free_count());
        if (ok) out.push_back({name, base, std::move(g), std::move(cells)});
        else std::cout << "bo " << name << ": vung lon nhat " << cells.size() << " o\n";
    };
    for (const char* stem : {"8room_000", "16room_000", "32room_000", "maze512-2-0", "maze512-4-0", "maze512-8-0"}) {
        const Grid raw = Grid::load_movingai_map(maps_dir + "/movingai/" + stem + ".map");
        for (int factor : {1, 2, 4, 8}) {
            const int size = raw.rows() / factor;
            // Tường và cửa dày 1 ô: ngưỡng 1/factor giữ được tường mà vẫn để hở cửa.
            add(std::string(stem) + "_" + std::to_string(size), stem,
                factor == 1 ? raw : downsample_grid(raw, size, size, 1.0 / factor));
        }
    }
    for (const char* size : {"64", "128"}) {
        const std::string name = std::string("floorplan_office_") + size;
        add(name, "floorplan_office", Grid::load_movingai_map(maps_dir + "/" + name + ".map"));
    }
    return out;
}

std::string metric_rows(const MapCase& mc) {
    std::ostringstream os;
    std::mt19937 rng(kReportSeed);
    for (int i = 0; i < kStarts; ++i) {
        const Cell s = mc.cells[rng() % mc.cells.size()];
        for (const Variant& v : kVariants) {
            const auto res = run_wavefront(mc.grid, s, options_of(v.field, v.turn_weight));
            const auto m = checked(mc.grid, s, res);
            os << mc.name << ',' << mc.base << ',' << v.name << ',' << i << ',' << m.reachable_free_cells << ','
               << m.reachable_coverage_pct << ',' << m.path_length << ',' << turns(m) << ',' << m.overlap_pct << ','
               << time_cost(m) << ',' << res.stats.dead_ends << '\n';
        }
    }
    return os.str();
}

// Đo tuần tự, một lần chạy nháp trước mỗi lần đo. Bộ nhớ là tổng kích thước các mảng chính, do wavefront.cpp tính.
void write_runtime(const std::string& path, const std::vector<MapCase>& maps) {
    auto csv = open_csv(path, "map,variant,run,runtime_ms,peak_memory_bytes");
    for (const MapCase& mc : maps) {
        std::mt19937 rng(kReportSeed);
        for (int i = 0; i < kStarts; ++i) {
            const Cell s = mc.cells[rng() % mc.cells.size()];
            for (size_t v : {size_t{0}, size_t{1}}) {
                const auto options = options_of(kVariants[v].field, kVariants[v].turn_weight);
                run_wavefront(mc.grid, s, options);
                const auto res = run_wavefront(mc.grid, s, options).coverage;
                csv << mc.name << ',' << kVariants[v].name << ',' << i << ',' << res.runtime_ms << ','
                    << res.peak_memory_bytes << '\n';
            }
        }
    }
}

// Số bước ít nhất để đi qua mọi ô: BFS trên trạng thái (tập ô đã đi, ô hiện tại).
size_t shortest_coverage(const Grid& g, const std::vector<Cell>& cells, const Cell& start) {
    const size_t n = cells.size();
    auto id = [&](const Cell& x) {
        return static_cast<size_t>(std::lower_bound(cells.begin(), cells.end(), x) - cells.begin());
    };
    std::vector<uint8_t> seen((size_t{1} << n) * n, 0);
    std::vector<std::pair<size_t, size_t>> level = {{size_t{1} << id(start), id(start)}}, next;
    for (size_t steps = 0;; ++steps, level.swap(next), next.clear()) {
        for (const auto& [mask, at] : level) {
            if (mask + 1 == size_t{1} << n) return steps;
            for (const Cell& y : g.neighbors4(cells[at])) {
                const size_t to = id(y), covered = mask | (size_t{1} << to);
                if (seen[covered * n + to]) continue;
                seen[covered * n + to] = 1;
                next.push_back({covered, to});
            }
        }
    }
}

void write_gap(const std::string& path, const std::string& maps_dir) {
    auto csv = open_csv(path, "group,instance,cells,opt,wavefront,wavefront_opt");
    auto row = [&](const std::string& group, const std::string& name, const Grid& g, const Cell& s) {
        const auto cells = largest_component(g);
        csv << group << ',' << name << ',' << cells.size() << ',' << shortest_coverage(g, cells, s);
        for (size_t v : {size_t{0}, size_t{1}}) {
            csv << ',' << checked(g, s, run_wavefront(g, s, options_of(kVariants[v].field, kVariants[v].turn_weight))).path_length;
        }
        csv << '\n';
    };
    const std::vector<std::pair<std::string, std::vector<std::string>>> named = {
        {"open_3x3", {"...", "...", "..."}},
        {"open_4x4", {"....", "....", "....", "...."}},
        {"ring_4x4", {"....", ".@@.", ".@@.", "...."}},
        {"pillar_3x5", {".....", "..@..", "....."}},
        {"comb_3x5", {".....", ".@.@.", ".@.@."}},
        {"two_rooms_3x5", {"..@..", ".....", "..@.."}},
        {"plus_5x5", {"@@.@@", "@@.@@", ".....", "@@.@@", "@@.@@"}},
    };
    for (const auto& [name, rows] : named) {
        const Grid g = Grid::from_ascii(rows);
        row("named", name, g, g.find_first_free());
    }
    // 50 cửa sổ 5x5 ngẫu nhiên có 10-16 ô nối liền nhau
    std::mt19937 rng(kReportSeed);
    for (const char* stem : {"movingai/8room_000", "movingai/16room_000", "movingai/maze512-2-0", "movingai/maze512-4-0",
                             "floorplan_office_64"}) {
        const Grid full = Grid::load_movingai_map(maps_dir + "/" + stem + ".map");
        for (int taken = 0; taken < 10;) {
            const int r0 = static_cast<int>(rng() % static_cast<uint32_t>(full.rows() - 4));
            const int c0 = static_cast<int>(rng() % static_cast<uint32_t>(full.cols() - 4));
            const Grid g = crop(full, r0, c0, 5);
            const auto cells = largest_component(g);
            if (cells.size() < 10 || cells.size() > kMaxExactCells) continue;
            row("window", std::filesystem::path(stem).filename().string() + "@" + std::to_string(r0) + ":" + std::to_string(c0),
                g, cells[rng() % cells.size()]);
            ++taken;
        }
    }
}

void write_scaling(const std::string& path, const std::string& maps_dir) {
    struct Case {
        std::string family, variant;
        const Grid* grid;
        Cell start;
        WavefrontOptions options;
        size_t cells;
        std::vector<double> total{}, wave{}, sweep{}, reloc{};
        WavefrontStats stats{};
    };
    std::vector<std::pair<std::string, Grid>> families = {{"open", Grid(512, 512)}};
    for (const char* stem : {"8room_000", "32room_000", "maze512-2-0", "maze512-8-0"}) {
        families.push_back({stem, Grid::load_movingai_map(maps_dir + "/movingai/" + stem + ".map")});
    }
    std::deque<Grid> grids; // deque: con trỏ tới phần tử cũ vẫn đúng khi thêm phần tử mới
    std::vector<Case> cases;
    for (const auto& [family, full] : families) {
        for (int size : {32, 64, 128, 256, 512}) {
            grids.push_back(crop(full, 0, 0, size));
            const auto cells = largest_component(grids.back());
            for (size_t v : {size_t{0}, size_t{1}}) {
                cases.push_back({family, kVariants[v].name, &grids.back(), cells.front(),
                                 options_of(kVariants[v].field, kVariants[v].turn_weight), cells.size()});
            }
        }
    }
    // Đo xen kẽ để nhiễu của máy trải đều; mỗi lần đo có một lần chạy nháp ngay trước cho ấm cache.
    for (int rep = 0; rep < kTimingReps; ++rep) {
        for (Case& c : cases) {
            run_wavefront(*c.grid, c.start, c.options);
            const auto res = run_wavefront(*c.grid, c.start, c.options);
            c.stats = res.stats;
            c.total.push_back(res.coverage.runtime_ms);
            c.wave.push_back(res.stats.wave_ms);
            c.sweep.push_back(res.stats.sweep_ms);
            c.reloc.push_back(res.stats.relocation_ms);
        }
    }
    auto csv = open_csv(path, "family,size,cells,variant,runtime_ms,runtime_q1,runtime_q3,wave_ms,sweep_ms,relocation_ms,"
                              "relocation_expanded,dead_ends");
    for (Case& c : cases) {
        std::sort(c.total.begin(), c.total.end());
        csv << c.family << ',' << c.grid->rows() << ',' << c.cells << ',' << c.variant << ',' << median(c.total) << ','
            << c.total[kTimingReps / 4] << ',' << c.total[kTimingReps - 1 - kTimingReps / 4] << ',' << median(c.wave) << ','
            << median(c.sweep) << ',' << median(c.reloc) << ',' << c.stats.relocation_expanded << ','
            << c.stats.dead_ends << '\n';
    }
}

} // namespace

int main(int argc, char** argv) try {
    const std::string out = argc > 1 ? argv[1] : "results";
    const std::string maps_dir = argc > 2 ? argv[2] : "maps";
    std::filesystem::create_directories(out);

    // 1. Bản đồ báo cáo. Kết quả tất định nên chạy song song được.
    const auto maps = report_maps(maps_dir);
    std::vector<std::future<std::string>> jobs;
    for (const MapCase& mc : maps) jobs.push_back(std::async(std::launch::async, [&mc] { return metric_rows(mc); }));
    auto metrics = open_csv(out + "/wavefront_metrics.csv",
                            "map,base,variant,run,cells,coverage_pct,steps,turns,overlap_pct,time,dead_ends");
    for (auto& job : jobs) metrics << job.get();
    std::cout << maps.size() << " ban do bao cao\n";

    // 2. Độ nhạy turn_weight trên maps/dev
    auto tuning = open_csv(out + "/wavefront_tuning.csv", "map,turn_weight,run,steps,turns,time");
    for (const char* name : {"empty-32-32", "room-32-32-4", "maze-32-32-2", "maze-32-32-4", "random-32-32-20", "den312d",
                             "warehouse-10-20-10-2-2", "Berlin_1_256"}) {
        const Grid g = Grid::load_movingai_map(maps_dir + "/dev/" + name + ".map");
        const auto cells = largest_component(g);
        for (double w : {0.0, 0.5, 1.0, 1.9, 2.1, 3.0, 5.0, 10.0}) {
            std::mt19937 rng(kTuneSeed);
            for (int i = 0; i < kStarts; ++i) {
                const Cell s = cells[rng() % cells.size()];
                const auto m = checked(g, s, run_wavefront(g, s, options_of(WaveField::MANHATTAN, w)));
                tuning << name << ',' << w << ',' << i << ',' << m.path_length << ',' << turns(m) << ',' << time_cost(m) << '\n';
            }
        }
    }

    // 3. Optimality gap, 4. thời gian chạy (đo sau cùng, khi không còn luồng nào khác)
    write_gap(out + "/wavefront_gap.csv", maps_dir);
    write_scaling(out + "/wavefront_scaling.csv", maps_dir);
    write_runtime(out + "/wavefront_runtime.csv", maps);

    // 5. Đường đi để vẽ hình
    auto paths = open_csv(out + "/wavefront_paths.csv", "variant,step,r,c");
    const Grid office = Grid::load_movingai_map(maps_dir + "/floorplan_office_64.map");
    for (size_t v : {size_t{0}, size_t{1}}) {
        const auto path = plan_wavefront(office, largest_component(office).front(),
                                         options_of(kVariants[v].field, kVariants[v].turn_weight)).path;
        for (size_t i = 0; i < path.size(); ++i) {
            paths << kVariants[v].name << ',' << i << ',' << path[i].r << ',' << path[i].c << '\n';
        }
    }
    std::cout << "da ghi " << out << "/wavefront_*.csv\n";
    return 0;
} catch (const std::exception& e) {
    std::cerr << "Loi: " << e.what() << '\n';
    return 1;
}
