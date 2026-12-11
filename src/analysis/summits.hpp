#ifndef SUMMITS_HPP
#define SUMMITS_HPP

#include <vector>

// Phase 4, summits: the peaks that runs start from and lifts go up to. Local maxima with non-maximum
// suppression: a candidate is the highest cell within kSummitPeakRadiusMm; it qualifies if it stands
// high enough above the lowest cell around it; qualifying summits too close together merge into the higher.
// Pure functions over a height array plus the grid and cell size: no GL, no Kinect, no global grid state,
// so the bonus (saddle-based prominence) version can replace the summit search without touching anything else.

// ---- Circular neighborhoods -------------------------------------------------------------------

// One cell of a neighborhood, relative to the cell at its center
struct Offset {
	int di, dj;		// Cell offset: column (i) and row (j)
	float distMm;	// Distance from the center cell, in mm on the sand
};

// Every cell offset within radiusMm of the center: (di * cellW)^2 + (dj * cellH)^2 <= radiusMm^2, using the
// real cell size, so the neighborhood is a true circle on the sand even though cells are not quite square.
// Sorted nearest first (ties: by dj, then di), so the order is fixed. includeCenter: whether (0, 0) is in it.
// Build each list once and reuse it for every cell; offsets that fall off the grid are the caller's to skip.
std::vector<Offset> diskOffsets(float radiusMm, float cellW, float cellH, bool includeCenter);

// ---- Candidates: highest within kSummitPeakRadiusMm -------------------------------------------

// Cell n "beats" cell c: strictly higher, or exactly equal and with a lower index. The tie-break makes
// "highest" well defined on an exactly flat top: one cell of it wins, instead of all of them or none.
bool beats(int n, int c, const std::vector<float> &h);

// True if no cell in disk (offsets around (i, j), nearest first; off-grid offsets skipped) beats cell (i, j).
// Stops at the first neighbor that beats it. comparisons, if given, is increased by the beats() calls made.
bool isCandidate(int i, int j, const std::vector<float> &h, const std::vector<Offset> &disk, int gridW, int gridH,
				 long long *comparisons = nullptr);

// Every candidate cell, in index order. disk: diskOffsets(kSummitPeakRadiusMm, ..., false).
std::vector<int> findCandidates(const std::vector<float> &h, int gridW, int gridH, const std::vector<Offset> &disk,
								long long *comparisons = nullptr);

// ---- Relief: does it stand out? ---------------------------------------------------------------

// How far cell (i, j) stands above the lowest cell in disk around it (off-grid offsets skipped), in mm.
// disk: diskOffsets(kSummitReliefRadiusMm, ..., true). Including the center is harmless (relief >= 0).
float reliefAt(int i, int j, const std::vector<float> &h, const std::vector<Offset> &disk, int gridW, int gridH);

// A candidate with the numbers the later stages need (and the debug overlay shows)
struct SummitCandidate {
	int idx;			// Grid cell
	float heightMm;		// h at the cell
	float reliefMm;		// See reliefAt
};

// Relief for each candidate, then split by kSummitMinReliefMm: qualifying (relief >= the threshold) goes on to
// the merge; rejected is kept only for the debug overlay. Both keep the candidates' order.
// disk: diskOffsets(kSummitReliefRadiusMm, ..., true).
void splitByRelief(const std::vector<int> &candidates, const std::vector<float> &h, const std::vector<Offset> &disk,
				   int gridW, int gridH, std::vector<SummitCandidate> &qualifying, std::vector<SummitCandidate> &rejected);

// ---- Merge nearby summits ---------------------------------------------------------------------

// Non-maximum suppression over the qualifying candidates: taken highest first (ties: lower index first), each
// is kept unless a summit already kept lies within kSummitMergeRadiusMm (in mm, real cell size). kept comes out
// highest first; merged gets the ones dropped (for the debug overlay), in the order they were dropped.
void mergeNearby(const std::vector<SummitCandidate> &qualifying, int gridW, float cellW, float cellH,
				 std::vector<SummitCandidate> &kept, std::vector<SummitCandidate> &merged);

// ---- The summit search ------------------------------------------------------------------------

// A summit of the resort: a peak that runs start from and a lift goes up to
struct Summit {
	int idx;			// Grid cell of the peak
	float xMm, yMm;		// Center of that cell in sandbox mm, from the bottom-left corner of the box
	float heightMm;		// h at the peak
	float reliefMm;		// Height above the lowest cell within kSummitReliefRadiusMm
};

// The candidates that did not become summits, and why. Only for the debug overlay and log: kept apart from
// Summit so the rest of the resort (runs, lifts) never sees them.
struct SummitDebug {
	std::vector<SummitCandidate> lowRelief;	// Rejected by the relief test (most are noise bumps on the floor)
	std::vector<SummitCandidate> merged;	// Qualified, but within kSummitMergeRadiusMm of a higher summit
};

// THE summit search: candidates (highest within kSummitPeakRadiusMm), then the relief test, then the merge.
// Pure: heights in (gridW x gridH, row-major, mm), summits out, highest first; nothing else read or written.
// This is the whole interface of Phase 4: the bonus version (saddle-based prominence) replaces this function,
// with the same inputs and outputs, and nothing else in the resort has to change.
// debug, if given, receives the candidates that did not become summits.
std::vector<Summit> findSummits(const std::vector<float> &h, int gridW, int gridH, float cellW, float cellH,
								SummitDebug *debug = nullptr);

#endif
