// Try one algorithm on one map: is the path valid, how good is it, which cells are missed?
//
//   ./build/demo stc maps/dev/maze-32-32-4.map      the map as it is
//   ./build/demo stc maps/dev/maze-32-32-4.map 2    every cell split into 2 x 2 cells
//   ./build/demo stc maps/dev/maze-32-32-4.map 2 path.csv    also write the path, one "row,column" per line
#include "ccpp/planners.h"

#include <exception>
#include <fstream>
#include <iostream>

using namespace ccpp;

int main(int argc, char** argv) {
    const PlannerInfo* planner = argc >= 3 && argc <= 5 ? find_planner(argv[1]) : nullptr;
    if (!planner) {
        std::cerr << "usage: demo ALGORITHM MAP_FILE [SCALE [PATH_FILE]], algorithms:";
        for (const PlannerInfo& p : all_planners()) std::cerr << ' ' << p.name;
        std::cerr << '\n';
        return 2;
    }
    try {
        const Grid grid = upscale(Grid::load_movingai_map(argv[2]), argc >= 4 ? std::stoi(argv[3]) : 1);
        const Cell start = find_largest_free_mega_start(grid); // STC needs a free 2x2 block
        const CoverageResult result = planner->fn(grid, start);
        if (result.path.empty()) {
            std::cout << planner->name << ": " << result.note << '\n';
            return 1;
        }
        const CoverageMetrics m = measure(grid, start, result);
        if (m.invalid_moves > 0 || result.path.front() != start) {
            std::cout << "INVALID PATH: " << m.invalid_moves << " invalid moves, or wrong first cell\n";
            return 1;
        }

        if (argc == 5) {
            std::ofstream out(argv[4]);
            for (const Cell& c : result.path) out << c.r << ',' << c.c << '\n';
        }

        // '@' = obstacle, '.' = covered, 'x' = missed, ' ' = cannot be reached from the start
        std::vector<char> covered(grid.cell_count(), 0);
        for (const Cell& c : result.path) covered[grid.index(c)] = 1;
        const auto reachable = grid.reachable_mask(start);
        for (int r = 0; r < grid.rows(); ++r) {
            for (int c = 0; c < grid.cols(); ++c) {
                const size_t i = grid.index(r, c);
                std::cout << (!grid.is_free(r, c) ? '@' : covered[i] ? '.' : reachable[i] ? 'x' : ' ');
            }
            std::cout << '\n';
        }
        std::cout << "coverage " << m.reachable_coverage_pct << " %  (missed "
                  << m.reachable_free_cells - m.covered_cells << " of " << m.reachable_free_cells
                  << " reachable cells)\nsteps    " << m.path_length << "\nturns    " << turns(m)
                  << "  (U-turn = 2)\noverlap  " << m.overlap_pct << " %\ntime     "
                  << time_cost(m) << "  (steps + " << kTurnCost << " x turns)\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
