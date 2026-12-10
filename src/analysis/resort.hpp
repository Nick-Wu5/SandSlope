#ifndef RESORT_HPP
#define RESORT_HPP

#include <memory>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/terrain_grid.hpp"

// Resort analysis: reads the terrain grid's heights and finds where the ski resort goes.
// This file is the orchestrator: it defines the result (ResortAnalysis) and runs the phases in order to
// build it. Each phase lives in its own file and knows nothing about the others:
//   params.hpp       every parameter, in one place
//   grid_utils.hpp   helpers shared by the phases (neighbors, perimeter ring, slope)
//   bases.hpp        Phase 3: base areas, where the sand drains out over the box edge
// No GL or Kinect anywhere in the analysis: it has no use for them, and leaving them out lets resort_test
// run it on synthetic terrain without a window or a sensor.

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
