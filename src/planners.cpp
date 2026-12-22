#include "ccpp/planners.h"

#include "ccpp/ba_star.h"
#include "ccpp/stc.h"
#include "ccpp/stc_opt.h"
#include "ccpp/wavefront.h"

namespace ccpp {

const std::vector<PlannerInfo>& all_planners() {
    static const std::vector<PlannerInfo> planners = {
        // _opt: the improved variant of the same algorithm (README.md)
        {"stc", [](const Grid& g, const Cell& s) { return plan_stc(g, s); }, Covers::DoubledMaps}, // skips partial 2x2 blocks
        {"stc_opt", [](const Grid& g, const Cell& s) { return plan_stc_opt(g, s); }, Covers::DoubledMaps},
        {"wavefront", [](const Grid& g, const Cell& s) { return plan_wavefront(g, s); }, Covers::EveryMap},
        {"wavefront_opt", [](const Grid& g, const Cell& s) {
             WavefrontOptions options;
             options.turn_weight = kLowTurnWeight;
             return plan_wavefront(g, s, options);
         }, Covers::EveryMap},
        {"ba_star", [](const Grid& g, const Cell& s) { return plan_ba_star(g, s); }, Covers::NoPromise}, // as published: may stop early
        {"ba_star_opt", [](const Grid& g, const Cell& s) { return plan_ba_star(g, s, ba_star_opt_options()); }, Covers::EveryMap},
        {"naive_dfs", plan_naive_dfs, Covers::EveryMap},
    };
    return planners;
}

const PlannerInfo* find_planner(const std::string& name) {
    for (const PlannerInfo& p : all_planners())
        if (p.name == name) return &p;
    return nullptr;
}

CoverageMetrics measure(const Grid& grid, const Cell& start, CoverageResult result) {
    const size_t invalid_moves = evaluate_coverage(grid, start, result).invalid_moves;
    std::vector<char> visited(grid.cell_count(), 0);
    size_t length = 0; // up to the last first-time visit
    for (size_t i = 0; i < result.path.size(); ++i) {
        const Cell& cell = result.path[i];
        if (!grid.is_free(cell) || visited[grid.index(cell)]) continue;
        visited[grid.index(cell)] = 1;
        length = i + 1;
    }
    result.path.resize(length);
    CoverageMetrics m = evaluate_coverage(grid, start, result);
    m.invalid_moves = invalid_moves;
    return m;
}

Grid upscale(const Grid& grid, int k) {
    Grid out(grid.rows() * k, grid.cols() * k);
    for (int r = 0; r < out.rows(); ++r)
        for (int c = 0; c < out.cols(); ++c) out.set_obstacle(r, c, grid.is_obstacle(r / k, c / k));
    return out;
}

// Move to the first unvisited neighbour in N, E, S, W order; when stuck,
// step back along the DFS stack (every step back is a real move).
CoverageResult plan_naive_dfs(const Grid& grid, const Cell& start) {
    CoverageResult result;
    result.algorithm = "naive_dfs";
    if (!grid.is_free(start)) {
        result.note = "start cell is out of bounds or blocked";
        return result;
    }
    std::vector<Cell>& path = result.path;
    std::vector<char> visited(grid.cell_count(), 0);
    std::vector<Cell> stack{start};
    path.push_back(start);
    visited[grid.index(start)] = 1;
    size_t last_new = 0; // index in path of the last first-time visit

    while (!stack.empty()) {
        const Cell cur = stack.back();
        bool moved = false;
        for (int d = 0; d < 4; ++d) {
            const Cell next{cur.r + kDr[d], cur.c + kDc[d]};
            if (!grid.is_free(next) || visited[grid.index(next)]) continue;
            visited[grid.index(next)] = 1;
            stack.push_back(next);
            path.push_back(next);
            last_new = path.size() - 1;
            moved = true;
            break;
        }
        if (!moved) {
            stack.pop_back();
            if (!stack.empty()) path.push_back(stack.back());
        }
    }
    path.resize(last_new + 1); // drop the final walk back: it covers nothing new
    result.success = true;
    return result;
}

} // namespace ccpp
