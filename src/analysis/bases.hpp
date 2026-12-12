#ifndef BASES_HPP
#define BASES_HPP

#include <vector>
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"

// Phase 3, base areas: where the sand drains out over the box edge, found with a Priority-Flood from the
// border, scored by the volume of sand draining through each stretch of edge.
// Per-cell arrays use the terrain grid's layout (see grid_utils.hpp). No GL or Kinect.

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

// True if cell idx is flat enough for a base region: flatter than kBaseMaxSlopeDeg, or within kBaseEdgeSlackMm
// of the box edge, where real sand rises toward the walls (see params.hpp)
bool baseSlopeOk(const std::vector<float> &h, int idx);

// The gentle ground at a base: cells connected to the outlet (8-neighbors) that pass baseSlopeOk, lie within
// kBaseRadiusMm of the outlet, and drain out through this base's window (label in windowStart..windowEnd).
// The outlet itself is always included, even if steep.
std::vector<int> baseRegion(const std::vector<float> &h, const std::vector<int> &label, int outletIdx,
							int windowStart, int windowEnd);

// Center of a base region in mm from the box's bottom-left corner: the middle of its extent, halfway between its
// outermost cells on each axis. The region is an apron at the outlet, so the center normally lies on it, but a
// region bent around a slope can put it beside the region instead.
glm::vec2 regionCenterMM(const std::vector<int> &cells);

// ---- Bases ------------------------------------------------------------------------------------

// A base area of the resort: where the sand drains out over the box edge
struct Base {
	int outletIdx;			// Border cell where the water leaves
	float scoreCm3;			// Height-weighted drainage score (see windowScores)
	std::vector<int> cells;	// The gentle base region around the outlet (see baseRegion)
};

// Hysteresis for base 2: harder to appear than to stay, so it doesn't flicker when its score hovers
// near the threshold. wasPresent = the previous result had a base at (about) the same outlet.
bool keepBase2(float score1, float score2, bool wasPresent);

// True if prevBases (the previous result's bases; null on the first run) has a base whose outlet is within
// kBaseMatchRadiusMm of outletIdx. Compares positions, never labels: labels are renumbered on every rebuild.
bool hadBaseNear(const std::vector<Base> *prevBases, int outletIdx);

#endif
