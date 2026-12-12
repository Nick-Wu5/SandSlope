#ifndef SYNTH_TERRAIN_HPP
#define SYNTH_TERRAIN_HPP

#include <string>
#include <vector>

// Synthetic height grids for testing the resort analysis without a Kinect or a sandbox.
// Same layout as TerrainGrid: GRID_W x GRID_H cells, idx = j * GRID_W + i, cell (0,0) = bottom-left,
// heights in mm above the sandbox floor, untouched sand at TERRAIN_BASE_MM.
// Shapes are defined in physical mm on the sand, so they keep their size if the grid resolution changes.
// Every shape has a little noise, like real sand: +-1 mm on flat, +-0.5 mm on the others. The seed is
// fixed, so each call returns exactly the same grid.
namespace synth {

std::vector<float> flat();		// Base sand
std::vector<float> cone();		// Central cone, 120 mm tall, 200 mm radius
std::vector<float> ridge();		// 100 mm ridge running across the short side of the box, centered
std::vector<float> crater();	// 100 mm ring ridge (radius 130 mm) around a bowl 30 mm below base sand

// Summit terrains (Phase 4); with flat, cone and ridge above
std::vector<float> bump();		// One 50 mm bump, 60 mm radius, centered: too small to be a summit
// Two cones, 110 mm (left) and 95 mm (right) tall, 120 mm radius, separationMM apart, centered in the box.
// Where they overlap the surface is the taller of the two.
std::vector<float> twoPiles(float separationMM);
std::vector<float> plateau();	// 160 mm cone (200 mm radius) cut flat at 140 mm, with the usual noise on top
std::vector<float> edgePile();	// The standard cone with its tip on the left wall: half a cone
std::vector<float> shoulder();	// The standard cone plus a 50 mm bump on its flank, 140 mm from the tip

// Run terrains (Phase 5); with cone, piles20, ridge and flat above
// Two piles on the middle row, 350 mm apart: steep on the left (110 mm, radius 165 mm, 34 degrees) and gentle on
// the right (90 mm, radius 177 mm, 27 degrees). For grading: every run off the gentle one should be less steep.
std::vector<float> steepGentle();
// The standard cone with a vertical 40 mm cut across its east face, 70 mm east of the tip and 160 mm long
std::vector<float> cliffCone();
// The standard cone with a round dent (45 mm deep, 95 mm radius) 130 mm south of the tip. The dent holds water:
// its floor sits ~11 mm below the lowest point of its rim
std::vector<float> pitCone();
// The standard cone with the sand rising 8 mm over the last 20 mm toward every wall (22 degrees), like the real box:
// a base's outlet sits on that lip, and its region has to get past it (kBaseEdgeSlackMm)
std::vector<float> lipCone();

// Press a fingerprint into the sand: a round dent 10 mm deep, 20 mm across, centered at (xMM, yMM)
// measured from the bottom-left corner of the box
void addFingerprint(std::vector<float> &h, float xMM, float yMM);

// The generator called name ("flat", "cone", "ridge", "crater", "bump", "piles20", "piles10" (twoPiles 200 / 100 mm),
// "plateau", "edgepile", "shoulder", "steepgentle", "cliffcone", "pitcone", "lipcone"); returns false if there is none.
// A name ending in .txt is a grid saved from the app (Shift+G), loaded from that path instead.
bool byName(const std::string &name, std::vector<float> &out);

}

#endif
