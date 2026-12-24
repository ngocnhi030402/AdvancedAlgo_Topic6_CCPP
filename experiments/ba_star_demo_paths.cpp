// Writes the paths of BA* that scripts/animate_ba_star.py draws.
//
//   ./build/ba_star_demo_paths        run in the root of the repo -> results/ba_star_demo_paths.json
#include "ccpp/ba_star.h"
#include "ccpp/mapgen.h"
#include "ccpp/planners.h"

#include <fstream>
#include <iostream>
#include <stdexcept>

using namespace ccpp;

namespace {

struct Panel {
    std::string title;
    BaStarOptions options;
};

struct Scene {
    std::string name, title;
    Grid grid;
    Cell start;
    std::vector<Panel> panels;
};

Grid crop(const Grid& map, int r0, int c0, int rows, int cols) {
    Grid out(rows, cols);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) out.set_obstacle(r, c, map.is_obstacle(r0 + r, c0 + c));
    return largest_component(out);
}

void write_cells(std::ostream& out, const std::vector<Cell>& cells) {
    out << '[';
    for (size_t i = 0; i < cells.size(); ++i) out << (i ? "," : "") << '[' << cells[i].r << ',' << cells[i].c << ']';
    out << ']';
}

// The backtracking list of the paper after the first `length` cells of the path: covered cells with mu >= 1.
std::vector<Cell> backtracking_list(const Grid& grid, const std::vector<Cell>& path, size_t length, bool north_south) {
    constexpr int dr[8] = {0, -1, -1, -1, 0, 1, 1, 1}; // s1..s8: E, NE, N, NW, W, SW, S, SE
    constexpr int dc[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    std::vector<char> covered(grid.cell_count(), 0);
    for (size_t i = 0; i < length; ++i) covered[grid.index(path[i])] = 1;
    std::vector<Cell> list;
    for (int r = 0; r < grid.rows(); ++r)
        for (int c = 0; c < grid.cols(); ++c) {
            if (!grid.is_free(r, c) || !covered[grid.index(r, c)]) continue;
            std::array<bool, 8> open{}, blocked{};
            for (size_t k = 0; k < 8; ++k) {
                const Cell q{r + (north_south ? dr[k] : dc[k]), c + (north_south ? dc[k] : dr[k])};
                open[k] = grid.is_free(q) && !covered[grid.index(q)];
                blocked[k] = !open[k];
            }
            if (ba_star_mu(open, blocked) >= 1) list.push_back({r, c});
        }
    return list;
}

void write_panel(std::ostream& out, const Scene& scene, const Panel& panel) {
    const BaStarResult result = run_ba_star(scene.grid, scene.start, panel.options);
    const CoverageMetrics m = measure(scene.grid, scene.start, result.coverage);
    if (m.invalid_moves > 0) throw std::logic_error("invalid path: " + scene.name);
    out << "      {\"title\": \"" << panel.title << "\", \"steps\": " << m.path_length << ", \"turns\": " << turns(m)
        << ", \"covered\": " << m.covered_cells << ",\n       \"path\": ";
    write_cells(out, result.coverage.path);
    out << ",\n       \"sweeps\": [";
    for (size_t k = 0; k < result.stats.regions; ++k) {
        const size_t end = result.stats.region_end[k];
        out << (k ? ", " : "") << "{\"first\": " << result.stats.region_start[k] << ", \"last\": " << end << ", \"list\": ";
        write_cells(out, backtracking_list(scene.grid, result.coverage.path, end + 1,
                                           panel.options.sweep == BaStarSweep::NORTH_SOUTH));
        out << '}';
    }
    out << "]}";
}

} // namespace

int main() {
    try {
        const BaStarOptions paper = ba_star_paper_options(), opt = ba_star_opt_options();
        BaStarOptions east_west = paper;
        east_west.sweep = BaStarSweep::EAST_WEST;

        const Grid room = Grid::load_movingai_map("maps/dev/room-32-32-4.map");
        const Grid aisles = crop(Grid::load_movingai_map("maps/dev/warehouse-10-20-10-2-2.map"), 0, 20, 26, 44);
        const std::vector<Panel> variants = {{"BA* gốc", paper}, {"BA*-Opt", opt}};
        const std::vector<Scene> scenes = {
            {"steps", "BA* chạy như thế nào",
             Grid::from_ascii({"......", "......", "..##..", "..##..", "......", "......"}), {0, 0}, {{"BA* gốc", paper}}},
            {"door", "Xuất phát giữa cửa: bản gốc bỏ sót, bản Opt quay lại",
             Grid::from_ascii({"..@..", ".....", "..@.."}), {1, 2}, variants},
            {"room", "Bản đồ phòng room-32-32-4, cửa rộng 1 ô", room, find_largest_free_mega_start(room), variants},
            {"warehouse", "Kho hàng (một góc warehouse-10-20-10-2-2): chỉ đổi hướng quét", aisles,
             find_largest_free_mega_start(aisles), {{"Quét Bắc-Nam (gốc)", paper}, {"Quét Đông-Tây", east_west}}},
        };

        std::ofstream out("results/ba_star_demo_paths.json");
        if (!out) throw std::runtime_error("run this in the root of the repo");
        out << "{\"scenes\": [\n";
        for (size_t i = 0; i < scenes.size(); ++i) {
            const Scene& s = scenes[i];
            out << (i ? ",\n" : "") << "  {\"name\": \"" << s.name << "\", \"title\": \"" << s.title
                << "\", \"reachable\": " << s.grid.reachable_free_count(s.start) << ",\n   \"grid\": [";
            for (int r = 0; r < s.grid.rows(); ++r) {
                out << (r ? "," : "") << '"';
                for (int c = 0; c < s.grid.cols(); ++c) out << (s.grid.is_free(r, c) ? '.' : '#');
                out << '"';
            }
            out << "],\n   \"panels\": [\n";
            for (size_t p = 0; p < s.panels.size(); ++p) {
                if (p) out << ",\n";
                write_panel(out, s, s.panels[p]);
            }
            out << "\n   ]}";
        }
        out << "\n]}\n";
        std::cout << "wrote results/ba_star_demo_paths.json\n";
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
