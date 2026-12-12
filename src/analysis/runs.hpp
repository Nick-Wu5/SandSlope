#ifndef RUNS_HPP
#define RUNS_HPP

#include <vector>
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/summits.hpp"

// Ski runs: smooth paths from each summit down to a base.
// One multi-source Dijkstra grows out from every base cell at once, and each cell records its next step toward a
// base; a run is then a walk along those pointers from a start near a summit. No GL or Kinect

// ---- One step between neighbors ---------------------------------------------------------------

// Distance in mm between the centers of neighbor cells a and b (real cell size: cells aren't exactly square)
float stepDistMm(int a, int b);

// Unsigned slope of the single step a -> b, in degrees (slopeDeg in grid_utils is the surface slope at one cell)
float stepSlopeDeg(const std::vector<float> &h, int a, int b);

// Search cost of a step: distMm * (1 + kSteepPenalty * (slope / kMaxRunSlopeDeg)^2)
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

// Dijkstra seeded with every base cell at cost 0. From cell c it extends to neighbor n only if:
//  - no climb: h[n] >= hiMark[c] - kMaxClimbMm (a skier from n passes every point of c's path)
//  - no cliff: stepSlopeDeg(h, c, n) < kMaxRunSlopeDeg
// Equal costs pop in push order, so the same input always gives the same result
RunSearch searchFromBases(const std::vector<float> &h, const std::vector<Base> &bases);

// How many cells the search could not reach (next == kNextUnreached)
int countUnreached(const RunSearch &search);

// ---- Following the pointers -------------------------------------------------------------------

// Walk next from `from` to a base, filling cells with the path. False (cells empty) if unreached, or if the walk
// exceeds GRID_W * GRID_H steps (a loop: shouldn't happen, but a bug can't hang the app)
bool traceToBase(const RunSearch &search, int from, std::vector<int> &cells);

// Largest rise above the lowest point so far along heights z (skiing order): max of z[i] - min(z[0..i])
float maxClimbMm(const std::vector<float> &z);

// The fall line from `from`: repeatedly the steepest downhill step (drop per mm) to a reached, non-cliff neighbor.
// Stops after kLeadInMm, on a base cell, or when nothing is lower; ties go to the first neighbor. Only goes down
std::vector<int> fallLine(const std::vector<float> &h, const RunSearch &search, int from);

// ---- Starts and raw runs ----------------------------------------------------------------------

// Start cell for summit s, slot `slot`: kStartRingMm out at 360 / kStartSlots * slot degrees (0 = +x, CCW).
// -1 if off the grid
int startCell(const Summit &s, int slot);

// A run as cells, before choosing, smoothing or grading: the fall line from its start, then the search's pointers
struct RawRun {
	int summitIdx;				// Index into the summits list
	int slot;					// Start slot 0 .. kStartSlots - 1
	std::vector<int> cells;		// Start cell first, base cell last
	std::vector<float> arcMm;	// Distance along the run from the start at each cell, mm (arcMm[0] = 0)
	int baseId;					// Index of the base whose region holds the last cell
	int leadInCells;			// How many cells, from the start, came from the fall line (the rest: pointers)
	float lengthMm() const { return arcMm.back(); }
};

// One raw run per reachable on-grid start: fallLine, then traceToBase from where it stopped. Still never climbs
// more than kMaxClimbMm, since the fall line only descends. Ordered by summit (highest first), then slot
std::vector<RawRun> traceRawRuns(const std::vector<float> &h, const RunSearch &search,
								 const std::vector<Summit> &summits, const std::vector<Base> &bases);

// ---- Choosing the runs ------------------------------------------------------------------------

// How soon two runs meet: the smallest distance from the start (along either run) of any cell they share.
// Infinity if none. Checks every shared cell, since a fall line can touch another run and leave again
float joinDistanceMm(const RawRun &a, const RawRun &b);

// Same face: the runs share a cell within kSameFaceJoinMm of the start. Only meaningful for runs from one summit
bool sameFace(const RawRun &a, const RawRun &b);

// How much the runs' strips overlap: the share of a's length within kRunStripWidthMm of b, or b's of a, whichever
// is larger (so a short run beside a long one counts as covered). By distance, not shared cells
float overlapFraction(const RawRun &a, const RawRun &b);

// Two runs that can't both be kept: the same face, or overlapping more than kMaxRunOverlap
bool redundant(const RawRun &a, const RawRun &b);

// Smallest angular gap in degrees between the given start slots, including the wrap. 1 slot: 360; 0 slots: 0
float smallestSlotGapDeg(std::vector<int> slots);

// Choosing has two levels: pickSummitFaces picks faces for ONE summit; chooseResortRuns shares the kMaxRunsTotal
// places out between summits and calls it once per summit

// The best set of up to maxRuns of one summit's runs (candidates: indices into raw) with no redundant pair:
// largest first, then widest slot spread, then lowest slots. Returns indices into raw, in slot order
std::vector<int> pickSummitFaces(const std::vector<RawRun> &raw, const std::vector<int> &candidates,
								 int maxRuns = kMaxRunsPerSummit);

// The resort's runs, tallest summit first, until kMaxRunsTotal. Per summit: drop runs overlapping one already kept,
// then pickSummitFaces with the places left. Returns indices into raw, by summit then slot
std::vector<int> chooseResortRuns(const std::vector<RawRun> &raw, int summitCount);

// ---- Smoothing a chosen run -------------------------------------------------------------------
// Points are in sandbox mm, like Summit::xMm / yMm and TerrainGrid::cellCenterMM

// Bilinear height (mm) at point p. Near the walls (past the outer cell centers) uses the edge cells
float heightAtMm(const std::vector<float> &h, glm::vec2 p);

// Every n-th cell's center (plus first and last), so smoothing rounds real bends, not the cell zigzag
std::vector<glm::vec2> downsampleCells(const std::vector<int> &cells, int n = kKeepEveryNthCell);

// Chaikin corner cutting: each pass replaces every segment with its 1/4 and 3/4 points, keeping the endpoints
// (n points -> 2n). The curve stays inside the original corners and never gets longer
std::vector<glm::vec2> chaikin(const std::vector<glm::vec2> &poly, int rounds = kChaikinRounds);

// Resample poly every spacingMm along its length, plus the last point (final gap may be shorter). s gets each
// point's arc length. If zIn is given (one per poly point), zOut gets it interpolated at each output point
void resampleEvenly(const std::vector<glm::vec2> &poly, float spacingMm, std::vector<glm::vec2> &pts,
					std::vector<float> &s, const std::vector<float> *zIn = nullptr, std::vector<float> *zOut = nullptr);

// A chosen run in its final shape, before grading: evenly spaced points with heights and arc length
struct SmoothRun {
	std::vector<glm::vec2> pts;		// Evenly spaced points, kResampleMm apart (the last gap can be shorter), mm
	std::vector<float> zMm;			// Height at each point, mm
	std::vector<float> s;			// Arc length at each point, mm (s[0] = 0): what skiers move along
	bool fellBack = false;			// True if smoothing made it climb, so this is the raw cell path instead
	float smoothClimbMm = 0.0f;		// How far the smoothed curve climbed (maxClimbMm), kept or not: for the log
	float lengthMm() const { return s.empty() ? 0.0f : s.back(); }
};

// Final shape of a raw run: downsample, chaikin, resample, heightAtMm. Smoothing can cut a corner up a valley side,
// so if it climbs more than kMaxClimbMm, fall back to the raw cell path (resampled, cell heights interpolated)
SmoothRun smoothRun(const std::vector<float> &h, const RawRun &raw);

// ---- Grading, and the finished runs -----------------------------------------------------------

enum class Grade { Green, Blue, Black };

// A finished run, as the rest of the resort sees it (drawing and skiers)
struct Run {
	int summitIdx;					// Index into ResortAnalysis::summits
	int slot;						// Start slot 0 .. kStartSlots - 1 (angle = 360 / kStartSlots * slot)
	int baseId;						// The base it ends at (index into ResortAnalysis::bases)
	std::vector<glm::vec2> pts;		// Smoothed, evenly spaced points, mm (see SmoothRun)
	std::vector<float> s;			// Arc length at each point, mm: what skiers move along
	float lengthMm;
	float steepness;				// Steepest kGradeWindowMm stretch: its drop / its length (see runSteepness)
	Grade grade;
};

// Steepest kGradeWindowMm stretch of the run: max drop / arc length (rises count as 0). A run shorter than one
// window uses its whole length. A ratio like a slope (0.5 = 26.6 degrees)
float runSteepness(const SmoothRun &run);

// A steepness ratio as an angle in degrees: atan(steepness)
float steepnessDeg(float steepness);

// Grades by rank: gentlest third green, middle blue, steepest black (rank r of n gets floor(3r / n)). Equally steep
// runs share their group's first grade, so a single round pile, whose runs all tie, is all green
void gradeRuns(std::vector<Run> &runs);

// The finished, graded runs, one per chosen run in chosen order. smooth[n] is chosen[n] smoothed
std::vector<Run> finishRuns(const std::vector<RawRun> &raw, const std::vector<int> &chosen,
							const std::vector<SmoothRun> &smooth);

// True if a and b draw identically (same points and grade), so the cross-fade draws an unchanged run once
bool sameRun(const Run &a, const Run &b);

#endif
