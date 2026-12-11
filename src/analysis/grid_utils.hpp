#ifndef GRID_UTILS_HPP
#define GRID_UTILS_HPP

#include <cstdint>
#include <glm/glm.hpp>
#include <queue>
#include <vector>
#include "analysis/terrain_grid.hpp"

// Small helpers over the terrain grid's per-cell arrays, shared by every phase of the resort analysis
// (bases, summits, runs). Arrays use the terrain grid's layout: GRID_W x GRID_H cells,
// row-major, cell (0,0) at the bottom-left of the box (see TerrainGrid::cellIndex / cellOf).
// No GL or Kinect here, so resort_test can use them on synthetic terrain.

// ---- Min-priority queue -----------------------------------------------------------------------
// Used by the bases' flood (key = water level) and the runs' search (key = cost to reach a base).

// One queue entry: a cell waiting to be processed with key z (a height, or a cost).
// order is a push counter; it breaks ties between equal keys (see Higher).
struct PQCell {
	float z;
	uint32_t order;
	int idx;
};

// std::priority_queue keeps the "largest" element on top, where "largest" means: a is below b
// whenever the comparator says compare(a, b) is true. The default comparator is std::less, so the
// biggest value comes out first (a max-heap). This comparator says a ranks below b when a is HIGHER,
// so the lowest key rises to the top instead (a min-heap). On equal keys, the entry pushed later
// ranks lower, so equal keys come out first-in, first-out.
struct Higher {
	bool operator()(const PQCell &a, const PQCell &b) const {
		return a.z != b.z ? a.z > b.z : a.order > b.order;
	}
};

using MinPQ = std::priority_queue<PQCell, std::vector<PQCell>, Higher>;

// ---- Grid helpers -----------------------------------------------------------------------------

// Writes the 8-connected neighbors of cell idx that lie inside the grid to out (always in the same
// order: row below, same row, row above, left to right) and returns how many there are:
// 8 inside, 5 on an edge, 3 at a corner.
int neighbors8(int idx, int out[8]);

// Every border cell exactly once, clockwise as seen from above: up the left side from the bottom-left
// corner, right along the top, down the right side, then left along the bottom.
// 2 * (GRID_W + GRID_H) - 4 cells; consecutive entries (and the last and first) are neighbors.
std::vector<int> perimeterRing();

// Surface gradient at cell idx: (dz/dx, dz/dy), mm of height per mm across the sand. Central differences
// over the two neighbors on each axis, using the real cell spacing (cells are not exactly square);
// one-sided at the box edges, where one neighbor is missing.
glm::vec2 heightGradient(const std::vector<float> &h, int idx);

// Steepness at cell idx in degrees: 0 = flat, 45 = rises 1 mm per mm. The angle of the gradient's length.
float slopeDeg(const std::vector<float> &h, int idx);

#endif
