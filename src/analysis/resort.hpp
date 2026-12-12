#ifndef RESORT_HPP
#define RESORT_HPP

#include <memory>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/runs.hpp"
#include "analysis/summits.hpp"
#include "analysis/terrain_grid.hpp"

// Resort analysis: reads the terrain grid's heights and finds where the ski resort goes.
// This file is the orchestrator: it defines the result (ResortAnalysis) and runs the phases in order to
// build it. Each phase lives in its own file and knows nothing about the others:
//   params.hpp       every parameter, in one place
//   grid_utils.hpp   helpers shared by the phases (neighbors, priority queue, slope)
//   bases.hpp        Phase 3: bases, camps on the lowest flat ground where the runs end
//   summits.hpp      Phase 4: summits, the peaks that runs start from and lifts go up to
//   runs.hpp         Phase 5: ski runs from the summits down to the bases
// No GL or Kinect anywhere in the analysis: it has no use for them, and leaving them out lets resort_test
// run it on synthetic terrain without a window or a sensor.

// Everything the analysis found in one terrain grid. Built whole by buildResortAnalysis and never changed
// afterwards: rendering (and later the skiers) only ever read a finished result. Every phase's output lives
// here, built from the same grid in the same rebuild, so the parts always agree with each other (runs will
// join summits to bases; both must describe the same sand). Later phases add their own parts (runs, lifts).
struct ResortAnalysis {
	int version = -1;				// Terrain version of the grid it was built from
	std::vector<Base> bases;		// 0, 1 or 2 bases, lowest camp first
	std::vector<Summit> summits;	// Highest first (see findSummits)
	std::vector<Run> runs;			// Finished, graded runs, by summit then slot (see finishRuns)
	struct Debug {					// For the debug overlay and log; swapped in together with everything else
		// Phase 3. Empty when there are no summits (no resort, so no camps are looked for).
		std::vector<int> camps;			// Center cells of the camps found (0-2), lowest first; each base is one of them
		std::vector<CampStats> campStats;	// The camp's disk stats at each camp (same order as camps)
		std::vector<float> campScores;	// Drainage score of each camp, cm^3 (see campScores)
		std::vector<int> drainsTo;		// Per cell: which camp (index into camps) its sand drains to (see campDrainage)
		SummitDebug summits;		// Summit candidates that were rejected (low relief) or merged
		double summitsMs = 0.0;		// Time findSummits took (Phase 4 alone), for the log
		// Phase 5. The steps that lead to runs: the search, every raw run, which were kept, and their smoothed shapes
		// (with heights and whether smoothing fell back). The finished runs are ResortAnalysis::runs.
		RunSearch runSearch;			// Per cell: cost, next step toward a base, high-water mark (see searchFromBases)
		std::vector<RawRun> rawRuns;	// Every start that reached a base, by summit then slot (see traceRawRuns)
		std::vector<int> chosenRuns;	// The runs kept: indices into rawRuns, by summit then slot (see chooseResortRuns)
		std::vector<SmoothRun> smoothRuns;	// Each chosen run smoothed, in the same order as chosenRuns (see smoothRun)
		double runsMs = 0.0;			// Time Phase 5 took (search + trace + choose + smooth + grade), for the log
	} debug;
};

// Build a new result from heights h (one per grid cell) and the previous result (null on the first run;
// only read, for the hysteresis). Nothing outside sees the new result until it's returned, so the holder
// swaps it in with one assignment:  current = buildResortAnalysis(grid, current);
// Anything still holding the old pointer keeps the old result alive.
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const std::vector<float> &h, int version,
														  std::shared_ptr<const ResortAnalysis> prev);
// The closest near-miss base in a result: the camp that was found but didn't become a base, because too little sand
// drains to it (under kBaseOnRatio of the best camp's, or kBaseOffRatio if it was a base last rebuild). Its center
// cell, or -1 if every camp is a base. There is at most one: the best-drained camp always becomes a base.
int nearMissBase(const ResortAnalysis &r);

// The same, reading the heights and version from the terrain grid (what the app calls)
std::shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid,
														  std::shared_ptr<const ResortAnalysis> prev);

#endif
