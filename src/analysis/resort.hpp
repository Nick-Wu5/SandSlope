#ifndef RESORT_HPP
#define RESORT_HPP

#include <memory>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/runs.hpp"
#include "analysis/summits.hpp"
#include "analysis/terrain_grid.hpp"

// Resort analysis orchestrator: defines the result (ResortAnalysis) and builds it from the parts below.
// Each part lives in its own file and knows nothing about the others:
//   params.hpp       every parameter, in one place
//   grid_utils.hpp   shared helpers (neighbors, priority queue, slope)
//   bases.hpp        bases, camps on the lowest flat ground where the runs end
//   summits.hpp      summits, the peaks that runs start from
//   runs.hpp         ski runs from the summits down to the bases
// No GL or Kinect in the analysis, so resort_test can run it on synthetic terrain

// Everything the analysis found in one terrain grid. Built whole by buildResortAnalysis and never changed after,
// so every part describes the same sand and readers (rendering, skiers) only see finished results
struct ResortAnalysis {
	int version = -1;				// Terrain version of the grid it was built from
	std::vector<Base> bases;		// 0, 1 or 2 bases, lowest camp first
	std::vector<Summit> summits;	// Highest first (see findSummits)
	std::vector<Run> runs;			// Finished, graded runs, by summit then slot (see finishRuns)
	struct Debug {					// For the debug overlay and log; swapped in together with everything else
		// Bases. Empty when there are no summits (no resort, so no camps are looked for)
		std::vector<int> camps;			// Center cells of the camps found (0-2), lowest first; each base is one of them
		std::vector<CampStats> campStats;	// The camp's disk stats at each camp (same order as camps)
		std::vector<float> campScores;	// Drainage score of each camp, cm^3 (see campScores)
		std::vector<int> drainsTo;		// Per cell: which camp (index into camps) its sand drains to (see campDrainage)
		SummitDebug summits;		// Summit candidates that were rejected (low relief) or merged
		double summitsMs = 0.0;		// Time findSummits took, for the log
		// Runs: the intermediate steps (the finished runs are ResortAnalysis::runs)
		RunSearch runSearch;			// Per cell: cost, next step toward a base, high-water mark (see searchFromBases)
		std::vector<RawRun> rawRuns;	// Every start that reached a base, by summit then slot (see traceRawRuns)
		std::vector<int> chosenRuns;	// The runs kept: indices into rawRuns, by summit then slot (see chooseResortRuns)
		std::vector<SmoothRun> smoothRuns;	// Each chosen run smoothed, in the same order as chosenRuns (see smoothRun)
		double runsMs = 0.0;			// Time the runs took (search + trace + choose + smooth + grade), for the log
	} debug;
};

// Build a new result from heights h and the previous result (null on the first run; read for hysteresis).
// Swap it in with one assignment: current = buildResortAnalysis(grid, current); old holders keep the old one alive
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const std::vector<float> &h, int version,
														  std::shared_ptr<const ResortAnalysis> prev);
// Center cell of the camp that didn't become a base (too little drainage), or -1. At most one: the best always does
int nearMissBase(const ResortAnalysis &r);

// The same, reading the heights and version from the terrain grid (what the app calls)
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid,
														  std::shared_ptr<const ResortAnalysis> prev);

#endif
