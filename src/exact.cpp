#include "ccpp/exact.h"

#include <cstdint>
#include <queue>
#include <stdexcept>
#include <vector>

namespace ccpp {

size_t exact_cost(const Grid& grid, const Cell& start, size_t step_cost, size_t turn_cost) {
    const size_t n = grid.free_count();
    if (n > 16 || !grid.is_free(start) || grid.reachable_free_count(start) != n)
        throw std::invalid_argument("exact_cost: too many free cells, or some cannot be reached");

    std::vector<size_t> id(grid.cell_count()); // number of each free cell, 0 .. n-1
    std::vector<Cell> cells;
    for (int r = 0; r < grid.rows(); ++r)
        for (int c = 0; c < grid.cols(); ++c)
            if (grid.is_free(r, c)) {
                id[grid.index(r, c)] = cells.size();
                cells.push_back({r, c});
            }

    constexpr int kNoHeading = 4; // before the first move
    struct State {
        size_t cost;
        uint32_t visited; // bit i = cell i was visited
        size_t cell;
        int heading;
    };
    const auto costs_more = [](const State& a, const State& b) { return a.cost > b.cost; };
    std::priority_queue<State, std::vector<State>, decltype(costs_more)> queue(costs_more); // cheapest first
    const uint32_t all = (1u << n) - 1;
    std::vector<char> done((static_cast<size_t>(all) + 1) * n * 5, 0);

    // Dijkstra: the first state taken from the queue that has visited every cell is the cheapest one.
    const size_t first = id[grid.index(start)];
    queue.push({0, 1u << first, first, kNoHeading});
    while (!queue.empty()) {
        const State s = queue.top();
        queue.pop();
        if (s.visited == all) return s.cost;
        char& settled = done[(s.visited * n + s.cell) * 5 + s.heading];
        if (settled) continue;
        settled = 1;
        for (int d = 0; d < 4; ++d) {
            const Cell next{cells[s.cell].r + kDr[d], cells[s.cell].c + kDc[d]};
            if (!grid.is_free(next)) continue;
            const size_t turns = s.heading == kNoHeading || s.heading == d ? 0 : (s.heading + 2) % 4 == d ? 2 : 1;
            const size_t j = id[grid.index(next)];
            queue.push({s.cost + step_cost + turn_cost * turns, s.visited | (1u << j), j, d});
        }
    }
    throw std::logic_error("exact_cost: no path found");
}

} // namespace ccpp
