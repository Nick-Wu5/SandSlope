#ifndef RUNS_HPP
#define RUNS_HPP

#include <vector>
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/summits.hpp"

// Phase 5, ski runs: smooth paths from each summit down to a base.
// One search runs outward from every base cell at once (a multi-source Dijkstra). Every cell it reaches records
// its next step toward a base; a run is then just a walk along those pointers from a start near a summit.
// Reads the Phase 3 bases' cells and the Phase 4 summits; never calls their search functions.
// Per-cell arrays use the terrain grid's layout (see grid_utils.hpp). No GL or Kinect.

// ---- One step between neighbors ---------------------------------------------------------------

// Distance in mm between the centers of neighboring cells a and b: one cell across, or the diagonal for a
// diagonal neighbor, with the real cell size (cells are not exactly square)
float stepDistMm(int a, int b);

// Slope of the single step from cell a to its neighbor b, in degrees: atan(|h[b] - h[a]| / stepDistMm(a, b)).
// The rise-over-run of one step, where slopeDeg (grid_utils) is the slope of the surface around one cell.
// Unsigned: the same whichever way the step is taken.
float stepSlopeDeg(const std::vector<float> &h, int a, int b);

// What a step costs in the search: its length in mm times 1 + kSteepPenalty * (slope / kMaxRunSlopeDeg)^2.
// A flat step costs its length; a step just under the cliff limit costs 1 + kSteepPenalty times its length.
float stepCostMm(float distMm, float slopeDeg);

// ---- The search outward from every base -------------------------------------------------------

// next[] values that aren't a neighbor's index
constexpr int kNextAtBase = -1;		// A base cell: the run ends here
constexpr int kNextUnreached = -2;	// No allowed path to any base

// The search's result, per cell
struct RunSearch {
	std::vector<float> cost;	// Cheapest cost to reach a base (see stepCostMm); infinity if unreached
	std::vector<int> next;		// The neighbor one step closer to a base, or kNextAtBase / kNextUnreached
	std::vector<float> hiMark;	// Highest height (mm) on the path from the base out to this cell
};

// One Dijkstra search seeded with every cell of every base at cost 0 (in base order, then each base's cell
// order). Grows outward, cheapest cell first; from a cell c it extends to a neighbor n only if both hold:
//  - no climbing for the skier: h[n] >= hiMark[c] - kMaxClimbMm. A skier coming down from n would pass through
//    every point of c's path, so n may not sit more than kMaxClimbMm below the highest of them;
//  - no cliff: stepSlopeDeg(h, c, n) < kMaxRunSlopeDeg.
// Ties in cost come out in push order (MinPQ), so the same heights and bases always give the same result.
RunSearch searchFromBases(const std::vector<float> &h, const std::vector<Base> &bases);

// How many cells the search could not reach (next == kNextUnreached)
int countUnreached(const RunSearch &search);

// ---- Following the pointers -------------------------------------------------------------------

// Walk next from cell `from` to a base: cells gets every cell from `from` to the base cell, in order. Returns false
// (and leaves cells empty) if `from` is unreached, or if the walk runs past GRID_W * GRID_H steps, which would mean a
// loop. searchFromBases never makes one, but the guard keeps a bug from hanging the app.
bool traceToBase(const RunSearch &search, int from, std::vector<int> &cells);

// How far a path ever rises above the lowest point before it, in mm: the largest z[i] - min(z[0..i]).
// z = heights along the path, in skiing order. 0 for a path that never rises.
float maxClimbMm(const std::vector<float> &z);

// The fall line from cell `from`: again and again, the steepest downhill step (biggest drop per mm) to a neighbor
// the search reached, never a cliff (stepSlopeDeg < kMaxRunSlopeDeg). Stops once it has gone kLeadInMm, on a base
// cell, or where no neighbor is lower. Ties go to the first neighbor in neighbors8 order. Returns the cells from
// `from` (always included) to where it stopped. Only ever goes down, so it can never climb.
std::vector<int> fallLine(const std::vector<float> &h, const RunSearch &search, int from);

// ---- Starts and raw runs ----------------------------------------------------------------------

// The cell where the run from summit s in start slot `slot` (0 .. kStartSlots - 1) begins: kStartRingMm from the
// summit at angle 360 / kStartSlots * slot degrees (0 = +x, counterclockwise, in sandbox mm), snapped to the cell
// containing that point (the cell whose center is nearest). -1 if the point is off the grid.
int startCell(const Summit &s, int slot);

// A run as cells, before choosing, smoothing or grading: the fall line from its start, then the search's pointers
struct RawRun {
	int summitIdx;				// Index into the summits list
	int slot;					// Start slot 0 .. kStartSlots - 1
	std::vector<int> cells;		// Start cell first, base cell last
	std::vector<float> arcMm;	// Arc length at each cell: distance along the run from the start, mm (arcMm[0] = 0)
	int baseId;					// Index of the base whose region holds the last cell
	int leadInCells;			// How many of the cells, from the start, came from the fall line (the rest: pointers)
	float lengthMm() const { return arcMm.back(); }
};

// One raw run per summit and slot whose start cell is on the grid and reached (a start with no path gets no run):
// fallLine from the start cell, then traceToBase from where the fall line stopped.
// Still never climbs more than kMaxClimbMm: the fall line only goes down, so every cell on it is at least as high
// as where it joins the pointers, and the pointer path from there never rises kMaxClimbMm above any of its own points.
// Ordered by summit (as listed, highest first), then slot.
std::vector<RawRun> traceRawRuns(const std::vector<float> &h, const RunSearch &search,
								 const std::vector<Summit> &summits, const std::vector<Base> &bases);

// ---- Choosing the runs ------------------------------------------------------------------------

// How soon two runs meet: over every cell they share, the smaller of its two distances from the start (arc length
// along a, along b); the smallest of those. Infinity if they share no cell. Usually they meet through the pointers and
// stay together from there, but a fall line can touch another run and leave it again, so every shared cell counts.
float joinDistanceMm(const RawRun &a, const RawRun &b);

// Same face: the two runs share a cell within kSameFaceJoinMm of the start along either run.
// Only meaningful for two runs from the same summit (it compares distances from their starts).
bool sameFace(const RawRun &a, const RawRun &b);

// How much the two runs' drawn strips would overlap: the share of a's length (0..1) whose cells lie within
// kRunStripWidthMm of some cell of b, and the same for b against a; the larger of the two (so a short run lying
// alongside a long one counts as fully covered). Measured by distance, not shared cells: two runs a cell apart
// never share a cell but overlap almost completely. Works for runs from any summits.
float overlapFraction(const RawRun &a, const RawRun &b);

// Two runs from the same summit that can't both be kept: the same face, or overlapping more than kMaxRunOverlap
bool redundant(const RawRun &a, const RawRun &b);

// Smallest angular gap, in degrees, between start slots placed around the circle (slot k at 360 / kStartSlots * k),
// counting the wrap from the last back to the first. 360 for a single slot; 0 slots: 0.
float smallestSlotGapDeg(std::vector<int> slots);

// Choosing happens at two levels: pickSummitFaces decides which faces of ONE peak get a run (knowing nothing about
// other summits or the total cap); chooseResortRuns shares the kMaxRunsTotal places out between the summits and
// calls pickSummitFaces once per summit.

// The runs one summit keeps: among every set of up to maxRuns of its raw runs with no redundant pair
// (same face, or overlapping: see redundant), the largest; among those, the one whose slots are spread widest
// (largest smallestSlotGapDeg); ties go to the set with the lowest slot numbers. candidates: indices into raw of
// that summit's runs. maxRuns is kMaxRunsPerSummit, or fewer when the resort cap leaves fewer places. Returns
// indices into raw, in slot order.
std::vector<int> pickSummitFaces(const std::vector<RawRun> &raw, const std::vector<int> &candidates,
								 int maxRuns = kMaxRunsPerSummit);

// The runs the whole resort keeps, summits in list order (tallest first), until kMaxRunsTotal is reached. For each
// summit: drop its runs that overlap a run already kept (from a taller summit) by more than kMaxRunOverlap, then
// pickSummitFaces on the rest, allowed as many runs as there are places left (at most kMaxRunsPerSummit). A summit
// cut short by the cap gets its best-spread smaller set, not the first few of its full set.
// Returns indices into raw, ordered by summit, then slot.
std::vector<int> chooseResortRuns(const std::vector<RawRun> &raw, int summitCount);

#endif
