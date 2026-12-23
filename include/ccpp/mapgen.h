// Maps of the benchmark that are generated instead of stored: the same seed gives the same map on
// every machine (std::uniform_int_distribution and std::shuffle do not guarantee that).
#pragma once

#include "ccpp/grid.h"

#include <cstdint>

namespace ccpp {

// Square rooms with 1-cell walls, one every `period` cells, and 1-cell doors. Always connected.
Grid gen_room(int rows, int cols, int period, uint32_t seed);

// Maze without loops: corridors `corridor` cells wide, 1-cell walls.
Grid gen_maze(int rows, int cols, int corridor, uint32_t seed);

// Office floor: a corridor with pillars, and above and below it rooms with desks and 4-cell doors.
Grid gen_office(int rows, int cols, uint32_t seed);

// Every cell is an obstacle with probability `density`. May be disconnected: use largest_component.
Grid gen_random(int rows, int cols, double density, uint32_t seed);

// Only the largest connected region stays free.
Grid largest_component(const Grid& grid);

} // namespace ccpp
