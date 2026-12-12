#ifndef GRID_UTILS_HPP
#define GRID_UTILS_HPP

#include <cstdint>
#include <glm/glm.hpp>
#include <queue>
#include <vector>
#include "analysis/terrain_grid.hpp"

// Helpers shared by every part of the analysis. Per-cell arrays are GRID_W x GRID_H, row-major, cell (0,0) at the
// bottom-left of the box (see TerrainGrid::cellIndex / cellOf)

// ---- Min-priority queue -----------------------------------------------------------------------
// Used by the bases' flood (key = water level) and the runs' search (key = cost to reach a base)

// One queue entry: cell idx with key z; order is a push counter that breaks ties (see Higher)
struct PQCell {
	float z;
	uint32_t order;
	int idx;
};

// std::priority_queue is a max-heap by default (std::less). Ranking a below b when a is HIGHER makes it a
// min-heap; on equal keys the later push ranks lower, so ties come out first-in, first-out
struct Higher {
	bool operator()(const PQCell &a, const PQCell &b) const {
		return a.z != b.z ? a.z > b.z : a.order > b.order;
	}
};

using MinPQ = std::priority_queue<PQCell, std::vector<PQCell>, Higher>;

// ---- Grid helpers -----------------------------------------------------------------------------

// Writes cell idx's in-grid 8-neighbors to out (row below, same row, row above; left to right) and returns
// the count: 8 inside, 5 on an edge, 3 at a corner
int neighbors8(int idx, int out[8]);

// Surface gradient (dz/dx, dz/dy) at cell idx, mm per mm. Central differences with the real cell spacing;
// one-sided at the box edges
glm::vec2 heightGradient(const std::vector<float> &h, int idx);

// Steepness at cell idx in degrees: 0 = flat, 45 = rises 1 mm per mm
float slopeDeg(const std::vector<float> &h, int idx);

#endif
