#ifndef RESORT_HPP
#define RESORT_HPP

#include <cstdint>
#include <memory>
#include <queue>
#include <vector>
#include "analysis/terrain_grid.hpp"

// Resort analysis: reads the terrain grid's heights and finds where the ski resort goes.
// Per-cell arrays (heights, labels, ...) use the terrain grid's layout: GRID_W x GRID_H cells,
// row-major, cell (0,0) at the bottom-left of the box (see TerrainGrid::cellIndex / cellOf).
// No GL or Kinect here: the analysis has no use for them, and leaving them out lets resort_test
// run it on synthetic terrain without a window or a sensor.

// ---- Parameters (all of them, in one place) ----------------------------------------------------

// Tunable: the knobs to adjust against real sand.
constexpr float kMinBaseScoreCm3 = 200.0f;	// Best outlet scores below this: no resort (the sand is flat)
constexpr float kBase2OnRatio    = 0.40f;	// Base 2 appears once its score reaches 40% of base 1's
constexpr float kBaseRadiusMm    = 60.0f;	// A base region reaches at most this far from its outlet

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
// Base 2 disappears only once its score falls below 25% of base 1's. Only needs to sit comfortably
// below kBase2OnRatio, so a score hovering near one threshold can't flip base 2 on and off.
constexpr float kBase2OffRatio = 0.25f;
// Outlets this close (mm) count as "the same base" across rebuilds, for the hysteresis.
// Just needs to exceed how far an outlet jitters between rebuilds of unchanged sand.
constexpr float kBaseMatchRadiusMm = 60.0f;
// Steepest ground a base region may include, in degrees. Keeps the region on the flat ground at the foot
// of the slopes, where skiers gather; kBaseRadiusMm is what sets its visible size.
constexpr float kBaseMaxSlopeDeg = 12.0f;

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

// Surface gradient at cell idx: (dz/dx, dz/dy), mm of height per mm across the sand. Central differences
// over the two neighbors on each axis, using the real cell spacing (cells are not exactly square);
// one-sided at the box edges, where one neighbor is missing.
glm::vec2 heightGradient(const std::vector<float> &h, int idx);

// Steepness at cell idx in degrees: 0 = flat, 45 = rises 1 mm per mm. The angle of the gradient's length.
float slopeDeg(const std::vector<float> &h, int idx);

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
	int outletIdx;		// Grid cell where the water leaves: the window's lowest border cell (within kFloodToleranceMm,
						//   the one nearest the window center)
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

// ---- Base region ------------------------------------------------------------------------------

// True if ring index b lies in the window windowStart..windowEnd (inclusive; the window may wrap past
// the end of the ring, in which case windowStart > windowEnd)
bool inRingWindow(int b, int windowStart, int windowEnd);

// The gentle ground at a base: cells connected to the outlet (8-neighbors) that are flatter than
// kBaseMaxSlopeDeg, within kBaseRadiusMm of the outlet, and drain out through this base's window
// (label in windowStart..windowEnd). The outlet itself is always included, even if steep.
std::vector<int> baseRegion(const std::vector<float> &h, const std::vector<int> &label, int outletIdx,
							int windowStart, int windowEnd);

// ---- The result -------------------------------------------------------------------------------

// A base area of the resort: where the sand drains out over the box edge
struct Base {
	int outletIdx;			// Border cell where the water leaves
	float scoreCm3;			// Height-weighted drainage score (see windowScores)
	std::vector<int> cells;	// The gentle base region around the outlet (see baseRegion)
};

// Everything the analysis found in one terrain grid. Built whole by buildResortAnalysis and never changed
// afterwards: rendering (and later the skiers) only ever read a finished result. Later phases add their
// own parts (summits, runs, lifts) here.
struct ResortAnalysis {
	int version = -1;			// Terrain version of the grid it was built from
	std::vector<Base> bases;	// 0, 1 or 2 bases, best first
	struct Debug {				// For the debug overlay and log; swapped in together with the bases
		std::vector<int> label;	// Per cell: the ring index of the border cell it drains to (see floodFromBorder)
		std::vector<OutletCandidate> candidates;	// Both scored candidates, best first; bases[k] came from
													// candidates[k] (so candidates[k] holds base k's window)
	} debug;
};

// Hysteresis for base 2: harder to appear than to stay, so it doesn't flicker when its score hovers
// near the threshold. wasPresent = the previous result had a base at (about) the same outlet.
bool keepBase2(float score1, float score2, bool wasPresent);

// True if prev (may be null) has a base whose outlet is within kBaseMatchRadiusMm of outletIdx.
// Compares positions, never labels: labels are renumbered on every rebuild.
bool hadBaseNear(const ResortAnalysis *prev, int outletIdx);

// Build a new result from heights h (one per grid cell) and the previous result (null on the first run;
// only read, for the hysteresis). Nothing outside sees the new result until it's returned, so the holder
// swaps it in with one assignment:  current = buildResortAnalysis(grid, current);
// Anything still holding the old pointer keeps the old result alive.
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const std::vector<float> &h, int version,
														  std::shared_ptr<const ResortAnalysis> prev);
// The same, reading the heights and version from the terrain grid (what the app calls)
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid,
														  std::shared_ptr<const ResortAnalysis> prev);

#endif
