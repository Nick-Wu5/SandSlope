#ifndef SYNTH_TERRAIN_HPP
#define SYNTH_TERRAIN_HPP

#include <string>
#include <vector>

// Synthetic height grids for testing the resort analysis without a Kinect or a sandbox.
// Same layout as TerrainGrid: GRID_W x GRID_H cells, idx = j * GRID_W + i, cell (0,0) = bottom-left,
// heights in mm above the sandbox floor, untouched sand at TERRAIN_BASE_MM.
// Shapes are defined in physical mm on the sand, so they keep their size if the grid resolution changes.
namespace synth {

std::vector<float> flat();		// Base sand with +-1 mm noise (fixed seed: same grid every run)
std::vector<float> cone();		// Central cone, 120 mm tall, 200 mm radius
std::vector<float> ridge();		// 100 mm ridge running across the short side of the box, centered
std::vector<float> crater();	// 100 mm ring ridge (radius 130 mm) around a bowl 30 mm below base sand

// Press a fingerprint into the sand: a round dent 10 mm deep, 20 mm across, centered at (xMM, yMM)
// measured from the bottom-left corner of the box
void addFingerprint(std::vector<float> &h, float xMM, float yMM);

// The generator called name ("flat", "cone", "ridge", "crater"); returns false if there is none
bool byName(const std::string &name, std::vector<float> &out);

}

#endif
