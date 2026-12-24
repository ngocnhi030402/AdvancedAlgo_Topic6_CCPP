// The experiments of BA*, with the metrics of the shared benchmark (measure() in planners.h).
//
//   ./build/bench_ba_star        run in the root of the repo, about 1 minute
//
//  results/ba_star_ablation.csv   which design choice of BA*-Opt helps, and does the sweep direction matter?
//                                 the 8 maps of maps/dev at scales 1 and 2, 10 start cells each
//  results/ba_star_scaling.csv    how does the runtime grow, and which phase takes it?
//                                 the maps, scales and start cells of the experiment "scaling" of run_experiments
//  results/ba_star_machine.txt    the computer that measured the runtimes
//
// It also prints the averages that the report uses.
#include "ccpp/ba_star.h"
#include "ccpp/mapgen.h"
#include "ccpp/planners.h"

#include <algorithm>
#include <array>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>
#include <stdexcept>

using namespace ccpp;

namespace {

constexpr size_t kStarts = 10;
constexpr uint32_t kAblationSeed = 7;   // the tuning seed
constexpr uint32_t kScalingSeed = 2026; // start_seed in config.txt
constexpr size_t kRepeats = 15;
constexpr size_t kMaxCells = 1100000;   // scaling_max_cells in config.txt

struct Variant {
    std::string name;
    BaStarOptions options;
};

BaStarOptions options(BaStarStartCost cost, bool turn_aware, bool fallback, BaStarSweep sweep = BaStarSweep::NORTH_SOUTH) {
    BaStarOptions o;
    o.start_cost = cost;
    o.turn_aware = turn_aware;
    o.frontier_fallback = fallback;
    o.sweep = sweep;
    return o;
}

const std::vector<Variant>& variants() {
    constexpr auto kLine = BaStarStartCost::EUCLIDEAN, kPath = BaStarStartCost::PATH_COST;
    static const std::vector<Variant> all = {
        {"Paper", ba_star_paper_options()},
        {"+PathCost", options(kPath, false, false)}, // each change of BA*-Opt alone
        {"+Turn", options(kLine, true, false)},
        {"+Fallback", options(kLine, false, true)},
        {"Opt", ba_star_opt_options()},
        {"Paper-EW", options(kLine, false, false, BaStarSweep::EAST_WEST)},
        {"Opt-EW", options(kPath, true, true, BaStarSweep::EAST_WEST)},
    };
    return all;
}

Grid load(const std::string& file) {
    return largest_component(Grid::load_movingai_map("maps/" + file + ".map"));
}

// The same choice as in run_experiments.cpp: shuffle all free cells, take the first ones.
std::vector<Cell> start_cells(const Grid& grid, size_t count, uint32_t seed) {
    std::vector<Cell> cells;
    for (int r = 0; r < grid.rows(); ++r)
        for (int c = 0; c < grid.cols(); ++c)
            if (grid.is_free(r, c)) cells.push_back({r, c});
    std::mt19937 rng(seed);
    for (size_t i = 0; i < count; ++i) std::swap(cells[i], cells[i + rng() % (cells.size() - i)]);
    cells.resize(count);
    return cells;
}

std::ofstream create(const std::string& file) {
    std::ofstream out(file);
    if (!out) throw std::runtime_error("cannot write " + file + ": run this in the root of the repo");
    return out;
}

void ablation() {
    std::ofstream csv = create("results/ba_star_ablation.csv");
    csv << "map,scale,start_r,start_c,cells,variant,coverage_pct,steps,turns,overlap_pct,time,"
           "sweeps,backtracks,fallbacks,backtrack_steps\n";
    std::cout << "Ablation: time/N (turns per 100 cells), mean over the starts from which every variant covers everything\n";
    for (const int scale : {1, 2}) {
        std::cout << "\nscale " << scale << "\n" << std::left << std::setw(25) << "map" << std::setw(8) << "starts";
        for (const Variant& v : variants()) std::cout << std::setw(15) << v.name;
        std::cout << "missed something\n";
        for (const char* name : {"empty-32-32", "room-32-32-4", "maze-32-32-2", "maze-32-32-4", "random-32-32-20",
                                 "den312d", "warehouse-10-20-10-2-2", "Berlin_1_256"}) {
            const Grid grid = upscale(load(std::string("dev/") + name), scale);
            const double n = static_cast<double>(grid.free_count());
            std::vector<std::array<double, 2>> sum(variants().size(), {0, 0});
            std::vector<size_t> incomplete(variants().size(), 0);
            size_t compared = 0;
            for (const Cell& start : start_cells(grid, kStarts, kAblationSeed)) {
                std::vector<CoverageMetrics> runs;
                bool all_complete = true;
                for (size_t i = 0; i < variants().size(); ++i) {
                    const BaStarResult r = run_ba_star(grid, start, variants()[i].options);
                    const CoverageMetrics m = measure(grid, start, r.coverage);
                    if (m.invalid_moves > 0) throw std::logic_error("invalid path on " + std::string(name));
                    csv << name << ',' << scale << ',' << start.r << ',' << start.c << ',' << grid.free_count() << ','
                        << variants()[i].name << ',' << m.reachable_coverage_pct << ',' << m.path_length << ',' << turns(m)
                        << ',' << m.overlap_pct << ',' << time_cost(m) << ',' << r.stats.regions << ','
                        << r.stats.backtracks << ',' << r.stats.fallbacks_used << ',' << r.stats.backtrack_length << '\n';
                    const bool complete = m.covered_cells == m.reachable_free_cells;
                    incomplete[i] += !complete;
                    all_complete = all_complete && complete;
                    runs.push_back(m);
                }
                if (!all_complete) continue; // a path that skips cells looks cheap
                ++compared;
                for (size_t i = 0; i < runs.size(); ++i) {
                    sum[i][0] += static_cast<double>(time_cost(runs[i])) / n;
                    sum[i][1] += 100.0 * static_cast<double>(turns(runs[i])) / n;
                }
            }
            std::cout << std::setw(25) << name << std::setw(8) << compared << std::fixed << std::setprecision(2);
            for (const auto& s : sum) {
                std::ostringstream cell;
                cell << std::fixed << std::setprecision(2) << s[0] / compared << " (" << s[1] / compared << ')';
                std::cout << std::setw(15) << cell.str();
            }
            for (size_t i = 0; i < variants().size(); ++i)
                if (incomplete[i]) std::cout << variants()[i].name << ' ' << incomplete[i] << "x ";
            std::cout << '\n';
        }
    }
}

void scaling() {
    std::ofstream csv = create("results/ba_star_scaling.csv");
    csv << "map,scale,cells,variant,runtime_ms,search_ms,motion_ms,backtracks,max_list_size,nodes_expanded\n";
    std::cout << "\nScaling: median run of " << kRepeats << ", at the largest scale\n"
              << std::left << std::setw(20) << "map" << std::setw(10) << "N" << std::setw(9) << "variant" << std::setw(12)
              << "total (ms)" << std::setw(14) << "search (%)" << "sweep and list (%)\n";
    for (const char* name : {"dev/empty-32-32", "benchmark/room-64-64-16", "benchmark/maze-128-128-10"}) {
        const Grid map = load(name);
        const std::string short_name = std::string(name).substr(std::string(name).find('/') + 1);
        for (int scale = 2; map.free_count() * scale * scale <= kMaxCells; scale *= 2) {
            const Grid grid = upscale(map, scale);
            const Cell start = start_cells(grid, 1, kScalingSeed)[0];
            for (const Variant& v : {variants()[0], variants()[4]}) {
                std::vector<BaStarResult> runs;
                for (size_t i = 0; i < kRepeats; ++i) {
                    runs.push_back(run_ba_star(grid, start, v.options));
                    runs.back().coverage.path = {}; // not needed, and large
                }
                // The phases are those of the median run, so they add up to its total.
                std::sort(runs.begin(), runs.end(), [](const BaStarResult& a, const BaStarResult& b) {
                    return a.coverage.runtime_ms < b.coverage.runtime_ms;
                });
                const BaStarResult& r = runs[kRepeats / 2];
                const double total = r.coverage.runtime_ms;
                csv << short_name << ',' << scale << ',' << grid.free_count() << ',' << v.name << ',' << total << ','
                    << r.stats.search_ms << ',' << r.stats.motion_ms << ',' << r.stats.backtracks << ','
                    << r.stats.max_list_size << ',' << r.coverage.nodes_expanded << '\n';
                if (map.free_count() * scale * scale * 4 > kMaxCells)
                    std::cout << std::setw(20) << short_name << std::setw(10) << grid.free_count() << std::setw(9) << v.name
                              << std::fixed << std::setprecision(1) << std::setw(12) << total << std::setw(14)
                              << 100 * r.stats.search_ms / total << 100 * r.stats.motion_ms / total << '\n';
            }
        }
    }
}

} // namespace

int main() {
    try {
        create("results/ba_star_machine.txt") << CCPP_MACHINE << '\n';
        ablation();
        scaling();
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
