#ifndef RESORT_HPP
#define RESORT_HPP

#include <cstdint>
#include <queue>
#include <vector>
#include "terrain_grid.hpp"

// Resort analysis: reads the terrain grid's heights and finds where the ski resort goes.
// Per-cell arrays (heights, labels, ...) use the terrain grid's layout: GRID_W x GRID_H cells,
// row-major, cell (0,0) at the bottom-left of the box (see TerrainGrid::cellIndex / cellOf).
// No GL or Kinect here: the analysis has no use for them, and leaving them out lets resort_test
// run it on synthetic terrain without a window or a sensor.

// ---- Parameters (all of them, in one place) ----------------------------------------------------

// Tunable: the knobs to adjust against real sand.
//   (none yet)

// Fixed: named so the code reads clearly, not meant for tuning.
// Perimeter window half-width in ring cells: 16 cells ~ 75 mm each side, ~15 cm of border in all.
// Structural: wide enough that one hill's runoff, which reaches the edge spread over neighboring border
// cells, lands in one window; narrow enough that the window still says where along the edge it leaves.
constexpr int kEdgeWindowHalfCells = 16;
// Heights closer together than this count as equal in the flood's queue (see flood()). About the noise
// left in the terrain grid: smaller differences are noise, and must not decide which way water crosses
// flat sand, or the outlets jump around between rebuilds. Real slopes rise more than this within a cell
// or two, so they still steer the water.
constexpr float kFloodToleranceMm = 2.0f;

// ---- Min-priority queue -----------------------------------------------------------------------

// One queue entry: a cell waiting to be processed at height z.
// order is a push counter; it breaks ties between equal heights (see Higher).
struct PQCell {
	float z;
	uint32_t order;
	int idx;
};

// std::priority_queue keeps the "largest" element on top, where "largest" means: a is below b
// whenever the comparator says compare(a, b) is true. The default comparator is std::less, so the
// biggest value comes out first (a max-heap). This comparator says a ranks below b when a is HIGHER,
// so the lowest cell rises to the top instead (a min-heap). On equal heights, the entry pushed later
// ranks lower, so equal heights come out first-in, first-out.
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

// ---- Drainage ---------------------------------------------------------------------------------

// Priority-Flood with watershed labels (Barnes, Lehman & Mulla 2014, https://arxiv.org/abs/1511.04463).
// Floods the terrain upward from the seed cells, like an ocean rising from the outlets, and returns
// a label per cell: the label of the seed whose water reaches that cell first, i.e. the outlet that cell
// drains to. Cells no seed can reach keep label -1 (can't happen when every border cell is a seed).
// Two refinements keep sensor noise from deciding where water goes:
//  - the queue orders cells by water level rounded down to kFloodToleranceMm steps, so noise-sized
//    height differences tie, and first-in-first-out order spreads water evenly across flat sand;
//  - when a cell leaves the queue, it takes the label of its steepest-dropping finished neighbor
//    (at least kFloodToleranceMm lower), so on slopes water still runs straight downhill.
// h: heights in mm, one per grid cell. seeds[k] is a cell index and seedLabels[k] its label.
std::vector<int> flood(const std::vector<float> &h, const std::vector<int> &seeds, const std::vector<int> &seedLabels);

// flood() seeded with every border cell, each with its own label: its position in perimeterRing()
// (0 .. ring size - 1). label[c] = b then means "cell c drains out over the box edge at ring cell b".
std::vector<int> floodFromBorder(const std::vector<float> &h);

// ---- Outlet scoring ---------------------------------------------------------------------------

// A stretch of border where a lot of sand drains out: a possible base. Internal to the analysis
// (the result only keeps chosen bases); declared here so resort_test can inspect it.
struct OutletCandidate {
	int outletIdx;		// Grid cell: the lowest border cell in the window, where the water actually leaves
	float scoreCm3;		// Volume of sand above outlet level that drains out through this window
	int windowStart;	// Ring indices of the window's first and last cell (inclusive, clockwise;
	int windowEnd;		//   wraps past the end of the ring, so windowStart > windowEnd near ring index 0)
};

// Score of the window centered on every ring index c (window = ring cells c - kEdgeWindowHalfCells ..
// c + kEdgeWindowHalfCells, wrapping around the corners): the sand volume (cm^3) above the window's lowest
// border cell that drains out through any border cell in the window. label is floodFromBorder's output.
std::vector<float> windowScores(const std::vector<float> &h, const std::vector<int> &label);

// The best window, then the best window centered at least 2 * kEdgeWindowHalfCells + 1 ring cells away
// from it (so the two don't overlap). Always two candidates, best first; the second may score 0.
std::vector<OutletCandidate> scoreOutlets(const std::vector<float> &h, const std::vector<int> &label);

#endif
