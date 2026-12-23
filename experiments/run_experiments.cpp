// The benchmark: every algorithm on the same maps, from the same start cells, measured by measure().
//
//   ./build/run_experiments                    all experiments -> results/benchmark/<experiment>.csv
//   ./build/run_experiments cost coverage      only these
//
//  cost        who needs fewer steps, turns, time? 26 maps at scale 2, where everyone can cover 100 %
//  coverage    how much is covered on the original maps? the same 26 maps at scale 1
//  resolution  what changes when the cells get larger or smaller? 5 maps at scales 0.5, 1, 2, 3, 4
//  optimal     how far from the exact optimum? tiny maps
//  scaling     runtime and memory up to 1 million cells
//
// Maps, seeds and scales are in experiments/config.txt. The 26 maps are also saved in results/benchmark/maps.
// Then: python scripts/summarize.py
#include "ccpp/exact.h"
#include "ccpp/mapgen.h"
#include "ccpp/planners.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <map>
#include <new>
#include <random>
#include <sstream>

#if defined(__APPLE__)
#include <malloc/malloc.h>
#define ALLOCATED_SIZE malloc_size
#elif defined(_WIN32)
#include <malloc.h>
#define ALLOCATED_SIZE _msize
#else
#include <malloc.h>
#define ALLOCATED_SIZE malloc_usable_size
#endif

using namespace ccpp;
namespace fs = std::filesystem;

// ---- Peak memory: count what every algorithm allocates (std::vector and the like use new).
namespace {
size_t heap_now = 0, heap_peak = 0;
}
void* operator new(size_t size) {
    void* p = std::malloc(size ? size : 1);
    if (!p) throw std::bad_alloc();
    heap_now += ALLOCATED_SIZE(p);
    heap_peak = std::max(heap_peak, heap_now);
    return p;
}
void operator delete(void* p) noexcept {
    if (!p) return;
    heap_now -= std::min(heap_now, static_cast<size_t>(ALLOCATED_SIZE(p)));
    std::free(p);
}
void operator delete(void* p, size_t) noexcept { operator delete(p); }

namespace {

// ---- Settings, from experiments/config.txt

std::map<std::string, std::vector<std::string>> settings;

void read_settings(const std::string& file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("cannot read " + file);
    for (std::string line; std::getline(in, line);) {
        std::istringstream words(line.substr(0, line.find('#')));
        std::string name, value;
        words >> name;
        while (words >> value) settings[name].push_back(value);
    }
}

std::vector<std::string> values(const std::string& name) {
    const auto it = settings.find(name);
    if (it == settings.end()) throw std::runtime_error("config.txt: missing setting " + name);
    return it->second;
}

double number(const std::string& name) { return std::stod(values(name)[0]); }

// ---- Maps

struct Map {
    std::string name, type;
    Grid grid;
    double scale = 1;
};

Map from_file(const std::string& name, const std::string& type) {
    for (const char* dir : {"/maps/benchmark/", "/maps/dev/"}) {
        const std::string file = CCPP_DIR + std::string(dir) + name + ".map";
        if (fs::exists(file)) return {name, type, largest_component(Grid::load_movingai_map(file))};
    }
    throw std::runtime_error("no such map: " + name);
}

// Below 1, a merged cell is an obstacle if at least half of it was: 1-cell walls and doors survive 0.5.
Map scaled(Map map, double scale) {
    const auto smaller = [&](int cells) { return static_cast<int>(cells * scale); };
    map.grid = scale < 1 ? largest_component(downsample_grid(map.grid, smaller(map.grid.rows()), smaller(map.grid.cols())))
                         : upscale(map.grid, static_cast<int>(scale));
    map.scale = scale;
    return map;
}

// The maps of the comparison: none of them is used to develop or tune an algorithm.
std::vector<Map> comparison_maps() {
    std::vector<Map> maps;
    for (const char* type : {"room", "maze", "city", "warehouse"})
        for (const std::string& name : values(type)) maps.push_back(from_file(name, type));
    for (const std::string& text : values("map_seeds")) {
        const uint32_t seed = std::stoul(text);
        const std::string s = "-s" + text;
        maps.push_back({"gen-room-64-64-10" + s, "room", gen_room(64, 64, 11, seed)});
        maps.push_back({"gen-maze-65-65-3" + s, "maze", gen_maze(65, 65, 3, seed)});
        maps.push_back({"gen-office-96-128" + s, "office", gen_office(96, 128, seed)});
        maps.push_back({"gen-random-64-64-20" + s, "random", largest_component(gen_random(64, 64, 0.2, seed))});
    }
    return maps;
}

Map map_named(const std::string& name) {
    for (const Map& m : comparison_maps())
        if (m.name == name) return m;
    return from_file(name, "open");
}

std::vector<Map> maps_of(const std::string& experiment) {
    std::vector<Map> maps;
    if (experiment == "cost") {
        for (const Map& m : comparison_maps()) maps.push_back(scaled(m, 2));
    } else if (experiment == "coverage") {
        maps = comparison_maps();
    } else if (experiment == "resolution") {
        for (const std::string& name : values("resolution_maps"))
            for (const std::string& scale : values("resolution_scales"))
                maps.push_back(scaled(map_named(name), std::stod(scale)));
    } else if (experiment == "optimal") {
        // Scale 2 of every shape of 3 or 4 cells: 12 or 16 cells, and STC can cover them.
        const std::vector<std::pair<const char*, std::vector<std::string>>> shapes = {
            {"I3", {"..."}}, {"L3", {"..", ".@"}}, {"I4", {"...."}}, {"L4", {"...", ".@@"}},
            {"O4", {"..", ".."}}, {"S4", {"@..", "..@"}}, {"T4", {"...", "@.@"}}};
        for (const auto& [name, rows] : shapes) maps.push_back(scaled({name, "2-wide", Grid::from_ascii(rows)}, 2));
        // Corridors and doors of 1 cell: only the algorithms that revisit cells can cover these.
        maps.push_back({"open-3x5", "1-wide", Grid(3, 5)});
        maps.push_back({"ring-4x4", "1-wide", Grid::from_ascii({"....", ".@@.", ".@@.", "...."})});
        maps.push_back({"door", "1-wide", Grid::from_ascii({"..@..", ".....", "..@.."})});
        maps.push_back({"cross", "1-wide", Grid::from_ascii({"@.@", "...", "@.@"})});
        maps.push_back({"comb", "1-wide", Grid::from_ascii({".@.@.", ".@.@.", "....."})});
        maps.push_back({"stairs", "1-wide", Grid::from_ascii({"..@@", "@..@", "@@.."})});
    } else if (experiment == "scaling") {
        for (const std::string& name : values("scaling_maps")) {
            const Map m = map_named(name);
            for (int scale = 2; m.grid.free_count() * scale * scale <= number("scaling_max_cells"); scale *= 2)
                maps.push_back(scaled(m, scale));
        }
    } else {
        throw std::invalid_argument("unknown experiment: " + experiment);
    }
    return maps;
}

// Random free cells: shuffle the list of all free cells and take the first ones. They are the same on
// every machine and for every algorithm.
std::vector<Cell> start_cells(const Grid& grid, size_t count) {
    std::vector<Cell> cells;
    for (int r = 0; r < grid.rows(); ++r)
        for (int c = 0; c < grid.cols(); ++c)
            if (grid.is_free(r, c)) cells.push_back({r, c});
    count = std::min(count, cells.size());
    std::mt19937 rng(static_cast<uint32_t>(number("start_seed")));
    for (size_t i = 0; i < count; ++i) std::swap(cells[i], cells[i + rng() % (cells.size() - i)]);
    cells.resize(count);
    return cells;
}

// ---- One run

struct Run {
    std::string status; // ok (it may still miss cells), refused (no path from this start), invalid
    CoverageMetrics metrics;
    double runtime_ms = 0;
    double peak_kb = 0;
};

// The time is the median of `repeats` calls, or that of the first one if it already takes a second.
// The whole call is timed, so it includes what an algorithm spends on checking its own path (stc, ba_star).
Run run(const PlannerInfo& planner, const Grid& grid, const Cell& start, size_t repeats) {
    CoverageResult result;
    std::vector<double> ms;
    Run out;
    do {
        result = {};
        const size_t before = heap_peak = heap_now;
        const auto t0 = std::chrono::steady_clock::now();
        result = planner.fn(grid, start);
        ms.push_back(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
        out.peak_kb = (heap_peak - before) / 1024.0;
    } while (ms.size() < repeats && ms[0] < 1000);
    std::sort(ms.begin(), ms.end());
    out.runtime_ms = ms[ms.size() / 2];

    out.metrics = measure(grid, start, result);
    if (result.path.empty()) out.status = "refused";
    else out.status = out.metrics.invalid_moves == 0 && result.path[0] == start ? "ok" : "invalid";
    return out;
}

// ---- One experiment -> one CSV file. Returns the number of invalid paths.

int run_experiment(const std::string& name, const fs::path& dir) {
    const bool scaling = name == "scaling"; // one start cell, but timed several times
    const size_t starts = scaling ? 1 : static_cast<size_t>(number("start_cells"));
    const size_t repeats = scaling ? static_cast<size_t>(number("timing_repeats")) : 1;
    std::ofstream csv(dir / (name + ".csv"));
    csv << "map,type,scale,start_r,start_c,cells,steps_opt,turns_opt,time_opt,"
           "algo,status,coverage_pct,steps,turns,overlap_pct,time,runtime_ms,peak_kb\n";
    int runs = 0, invalid = 0;
    for (const Map& map : maps_of(name)) {
        const Grid& grid = map.grid;
        for (const Cell& start : start_cells(grid, starts)) {
            std::ostringstream row; // the columns that are the same for every algorithm
            row << map.name << ',' << map.type << ',' << map.scale << ',' << start.r << ',' << start.c << ','
                << grid.free_count() << ',';
            if (name == "optimal") // fewest steps, fewest turns, lowest time
                row << exact_cost(grid, start, 1, 0) << ',' << exact_cost(grid, start, 0, 1) << ','
                    << exact_cost(grid, start, 1, kTurnCost) << ',';
            else row << ",,,";
            for (const PlannerInfo& planner : all_planners()) {
                const Run r = run(planner, grid, start, repeats);
                const CoverageMetrics& m = r.metrics;
                csv << row.str() << planner.name << ',' << r.status << ',' << m.reachable_coverage_pct << ','
                    << m.path_length << ',' << turns(m) << ',' << m.overlap_pct << ',' << time_cost(m) << ','
                    << r.runtime_ms << ',' << r.peak_kb << '\n';
                ++runs;
                if (r.status == "invalid") {
                    ++invalid;
                    std::cout << "  INVALID PATH: " << planner.name << " on " << map.name << '\n';
                }
            }
        }
    }
    std::cout << name << ": " << runs << " runs, " << invalid << " invalid paths\n";
    return invalid;
}

} // namespace

int main(int argc, char** argv) {
    try {
        read_settings(CCPP_DIR "/experiments/config.txt");
        std::vector<std::string> names(argv + 1, argv + argc);
        if (names.empty()) names = {"cost", "coverage", "resolution", "optimal", "scaling"};

        const fs::path dir = "results/benchmark";
        fs::create_directories(dir / "maps");
        for (const Map& m : comparison_maps()) m.grid.save_movingai_map((dir / "maps" / (m.name + ".map")).string());
        std::ofstream(dir / "machine.txt") << CCPP_MACHINE << '\n';
        int invalid = 0;
        for (const std::string& name : names) invalid += run_experiment(name, dir);
        return invalid ? 1 : 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 2;
    }
}
