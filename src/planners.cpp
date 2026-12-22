#include "ccpp/planners.h"

namespace ccpp {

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

} // namespace ccpp
