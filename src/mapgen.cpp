#include "ccpp/mapgen.h"

#include <algorithm>
#include <random>
#include <vector>

namespace ccpp {

namespace {

// The raw output of std::mt19937 is fixed by the standard.
class Rng {
public:
    explicit Rng(uint32_t seed) : gen_(seed) {}
    int below(int n) { return static_cast<int>(gen_() % static_cast<uint32_t>(n)); } // 0 .. n-1
    bool chance(double p) { return gen_() < p * 4294967296.0; }

private:
    std::mt19937 gen_;
};

void fill(Grid& g, int top, int left, int height, int width, bool blocked) {
    for (int r = top; r < top + height; ++r)
        for (int c = left; c < left + width; ++c) g.set_obstacle(r, c, blocked);
}

struct Edge {
    int a, b; // neighbouring rooms, b is the one to the east (b == a + 1) or to the south of a
};

// Random spanning tree (depth-first) of rows x cols rooms, numbered row by row: enough doors to
// reach every room.
std::vector<Edge> random_spanning_tree(int rows, int cols, Rng& rng) {
    std::vector<Edge> edges;
    std::vector<char> visited(static_cast<size_t>(rows) * cols, 0);
    std::vector<int> stack{0};
    visited[0] = 1;
    while (!stack.empty()) {
        const int cur = stack.back();
        std::vector<int> next;
        for (int d = 0; d < 4; ++d) {
            const int r = cur / cols + kDr[d], c = cur % cols + kDc[d];
            if (r >= 0 && r < rows && c >= 0 && c < cols && !visited[r * cols + c]) next.push_back(r * cols + c);
        }
        if (next.empty()) {
            stack.pop_back();
            continue;
        }
        const int room = next[rng.below(static_cast<int>(next.size()))];
        visited[room] = 1;
        stack.push_back(room);
        edges.push_back({std::min(cur, room), std::max(cur, room)});
    }
    return edges;
}

} // namespace

Grid gen_room(int rows, int cols, int period, uint32_t seed) {
    Rng rng(seed);
    const int size = period - 1; // a room is size x size, then comes its east / south wall
    Grid g(rows, cols);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) g.set_obstacle(r, c, r % period == size || c % period == size);

    const int room_rows = (rows + size) / period, room_cols = (cols + size) / period;
    std::vector<char> east(static_cast<size_t>(room_rows) * room_cols, 0), south = east;
    for (const Edge& e : random_spanning_tree(room_rows, room_cols, rng)) (e.b == e.a + 1 ? east : south)[e.a] = 1;

    // A random row (or column) that crosses room number i, which the edge of the map may cut.
    auto inside = [&](int i, int limit) { return i * period + rng.below(std::min(size, limit - i * period)); };
    for (int i = 0; i < room_rows; ++i)
        for (int j = 0; j < room_cols; ++j) { // doors of the tree, and a door in half of the other walls
            const int room = i * room_cols + j;
            if (j + 1 < room_cols && (east[room] || rng.chance(0.5)))
                g.set_obstacle(inside(i, rows), j * period + size, false);
            if (i + 1 < room_rows && (south[room] || rng.chance(0.5)))
                g.set_obstacle(i * period + size, inside(j, cols), false);
        }
    return g;
}

Grid gen_maze(int rows, int cols, int corridor, uint32_t seed) {
    Rng rng(seed);
    const int period = corridor + 1; // a block of the corridor, then a wall
    const int maze_rows = (rows - 1) / period, maze_cols = (cols - 1) / period;
    Grid g(rows, cols, 1);
    auto open = [&](int block, int height, int width) {
        fill(g, 1 + block / maze_cols * period, 1 + block % maze_cols * period, height, width, false);
    };
    for (int block = 0; block < maze_rows * maze_cols; ++block) open(block, corridor, corridor);
    for (const Edge& e : random_spanning_tree(maze_rows, maze_cols, rng)) {
        if (e.b == e.a + 1) open(e.a, corridor, corridor + 1); // one column more: no wall to the east
        else open(e.a, corridor + 1, corridor);
    }
    return g;
}

Grid gen_office(int rows, int cols, uint32_t seed) {
    Rng rng(seed);
    Grid g(rows, cols, 1);
    const int corridor = rows / 2 - 3; // first of its 6 rows
    fill(g, corridor, 1, 6, cols - 2, false);
    for (int c = 8; c + 2 < cols; c += 16) fill(g, corridor + 2, c, 2, 2, true); // pillars

    struct Side { int top, height, wall; };
    for (const Side& side : {Side{1, corridor - 2, corridor - 1}, Side{corridor + 7, rows - corridor - 8, corridor + 6}}) {
        for (int left = 1; left < cols - 1;) {
            const int remaining = cols - 1 - left;
            int width = 14 + rng.below(13); // 14 .. 26
            if (remaining - width < 12) width = remaining; // the last room takes the rest
            fill(g, side.top, left, side.height, width, false);
            fill(g, side.wall, left + 1 + rng.below(width - 5), 1, 4, false); // door
            // Desks of 2 x 4 cells, never against a wall or another desk, so the room stays connected.
            for (int r = side.top + 2; r + 4 <= side.top + side.height; r += 4)
                for (int c = left + 2; c + 6 <= left + width; c += 6)
                    if (rng.chance(0.75)) fill(g, r, c, 2, 4, true);
            left += width + 1;
        }
    }
    return g;
}

Grid gen_random(int rows, int cols, double density, uint32_t seed) {
    Rng rng(seed);
    Grid g(rows, cols);
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) g.set_obstacle(r, c, rng.chance(density));
    return g;
}

Grid largest_component(const Grid& grid) {
    std::vector<char> seen(grid.cell_count(), 0);
    std::vector<Cell> largest;
    for (int r = 0; r < grid.rows(); ++r)
        for (int c = 0; c < grid.cols(); ++c) {
            if (!grid.is_free(r, c) || seen[grid.index(r, c)]) continue;
            std::vector<Cell> found{{r, c}}; // breadth-first search; the list is also the queue
            seen[grid.index(r, c)] = 1;
            for (size_t i = 0; i < found.size(); ++i)
                for (int d = 0; d < 4; ++d) {
                    const Cell next{found[i].r + kDr[d], found[i].c + kDc[d]};
                    if (!grid.is_free(next) || seen[grid.index(next)]) continue;
                    seen[grid.index(next)] = 1;
                    found.push_back(next);
                }
            if (found.size() > largest.size()) largest = std::move(found);
        }
    Grid out(grid.rows(), grid.cols(), 1);
    for (const Cell& cell : largest) out.set_obstacle(cell, false);
    return out;
}

} // namespace ccpp
