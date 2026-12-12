#ifndef SUMMITS_HPP
#define SUMMITS_HPP

#include <vector>

// Summits: the peaks that runs start from. Local maxima with non-maximum suppression: a candidate is the
// highest cell within kSummitPeakRadiusMm, it qualifies with enough relief, and nearby summits merge into the
// higher. Pure functions (no GL, Kinect or global grid state)

// ---- Circular neighborhoods -------------------------------------------------------------------

// One cell of a neighborhood, relative to the cell at its center
struct Offset {
	int di, dj;		// Cell offset: column (i) and row (j)
	float distMm;	// Distance from the center cell, in mm on the sand
};

// Every cell offset within radiusMm of the center, using the real cell size so it's a true circle on the sand.
// Nearest first (ties: dj, then di). Build once and reuse; callers skip offsets that fall off the grid
std::vector<Offset> diskOffsets(float radiusMm, float cellW, float cellH, bool includeCenter);

// ---- Candidates: highest within kSummitPeakRadiusMm -------------------------------------------

// Cell n "beats" cell c: higher, or exactly equal with a lower index (so one cell of a flat top wins)
bool beats(int n, int c, const std::vector<float> &h);

// True if no cell in disk around (i, j) beats it; stops at the first that does. comparisons counts beats() calls
bool isCandidate(int i, int j, const std::vector<float> &h, const std::vector<Offset> &disk, int gridW, int gridH,
				 long long *comparisons = nullptr);

// Every candidate cell, in index order. disk: diskOffsets(kSummitPeakRadiusMm, ..., false)
std::vector<int> findCandidates(const std::vector<float> &h, int gridW, int gridH, const std::vector<Offset> &disk,
								long long *comparisons = nullptr);

// ---- Relief: does it stand out? ---------------------------------------------------------------

// How far cell (i, j) stands above the lowest cell in disk around it, mm.
// disk: diskOffsets(kSummitReliefRadiusMm, ..., true)
float reliefAt(int i, int j, const std::vector<float> &h, const std::vector<Offset> &disk, int gridW, int gridH);

// A candidate with the numbers the later stages need (and the debug overlay shows)
struct SummitCandidate {
	int idx;			// Grid cell
	float heightMm;		// h at the cell
	float reliefMm;		// See reliefAt
};

// Split candidates by kSummitMinReliefMm: qualifying go on to the merge, rejected are for the debug overlay.
// Both keep the candidates' order. disk: diskOffsets(kSummitReliefRadiusMm, ..., true)
void splitByRelief(const std::vector<int> &candidates, const std::vector<float> &h, const std::vector<Offset> &disk,
				   int gridW, int gridH, std::vector<SummitCandidate> &qualifying, std::vector<SummitCandidate> &rejected);

// ---- Merge nearby summits ---------------------------------------------------------------------

// Non-maximum suppression: highest first (ties: lower index), each is kept unless a kept summit lies within
// kSummitMergeRadiusMm. kept comes out highest first; merged gets the dropped ones, for the debug overlay
void mergeNearby(const std::vector<SummitCandidate> &qualifying, int gridW, float cellW, float cellH,
				 std::vector<SummitCandidate> &kept, std::vector<SummitCandidate> &merged);

// ---- The summit search ------------------------------------------------------------------------

// A summit of the resort: a peak that runs start from
struct Summit {
	int idx;			// Grid cell of the peak
	float xMm, yMm;		// Center of that cell in sandbox mm, from the bottom-left corner of the box
	float heightMm;		// h at the peak
	float reliefMm;		// Height above the lowest cell within kSummitReliefRadiusMm
};

// Candidates that did not become summits, and why; for the debug overlay and log only
struct SummitDebug {
	std::vector<SummitCandidate> lowRelief;	// Rejected by the relief test (most are noise bumps on the floor)
	std::vector<SummitCandidate> merged;	// Qualified, but within kSummitMergeRadiusMm of a higher summit
};

// THE summit search (this file's whole interface): candidates, relief test, merge. Heights in (gridW x gridH,
// row-major, mm), summits out, highest first. debug, if given, gets the candidates that didn't make it
std::vector<Summit> findSummits(const std::vector<float> &h, int gridW, int gridH, float cellW, float cellH,
								SummitDebug *debug = nullptr);

#endif
