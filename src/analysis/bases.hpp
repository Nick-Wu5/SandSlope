#ifndef BASES_HPP
#define BASES_HPP

#include <vector>
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/summits.hpp"		// diskOffsets: camps use the same circular neighborhoods as the summit search

// Phase 3, bases: base camps on the lowest flat ground in the box, where the runs end. A camp is a disk
// kCampDiameterMm across that is flat enough (relief at most kCampMaxReliefMm); there are up to two, the lowest and
// the lowest at least kCampSeparationMm from it. A Priority-Flood seeded from the camps finds how much sand drains to
// each, and a camp becomes a base if enough does, compared with the best camp.
// Per-cell arrays use the terrain grid's layout (see grid_utils.hpp). No GL or Kinect.

// ---- Drainage ---------------------------------------------------------------------------------

// Priority-Flood with watershed labels (Barnes, Lehman & Mulla 2014, https://arxiv.org/abs/1511.04463).
// Floods the terrain upward from the seed cells, like a lake rising from them, and returns a label per cell: the
// label of the seed whose water reaches that cell first, i.e. the seed that cell drains to. Pits fill up and spill
// over, so a cell in a hollow still drains somewhere. Cells no seed can reach keep label -1 (can't happen on the
// grid, which is all one piece).
// Two refinements keep sensor noise from deciding where water goes:
//  - the queue orders cells by water level rounded down to kFloodToleranceMm steps, so noise-sized
//    height differences tie, and first-in-first-out order spreads water evenly across flat sand;
//  - when a cell leaves the queue, it takes the label of its steepest-dropping finished neighbor
//    (at least kFloodToleranceMm lower), so on slopes water still runs straight downhill.
// h: heights in mm, one per grid cell. seeds[k] is a cell index and seedLabels[k] its label.
std::vector<int> flood(const std::vector<float> &h, const std::vector<int> &seeds, const std::vector<int> &seedLabels);

// ---- Base camps -------------------------------------------------------------------------------

// A camp disk centered on one cell
struct CampStats {
	bool fits;			// The whole disk lies inside the box (a camp never hangs over the wall)
	float meanMm;		// Mean height of the disk's cells: how low the camp sits
	float reliefMm;		// Highest minus lowest cell in the disk: how flat it is
};

// The disk of a camp: every cell offset within kCampDiameterMm / 2 of the center, nearest first
std::vector<Offset> campDisk();

// The cells of the camp centered on centerIdx (only those inside the box; all of them when the camp fits)
std::vector<int> campCells(int centerIdx);

// CampStats for the camp centered on every cell, in the terrain grid's layout. meanMm and reliefMm are only
// filled in where fits is true.
std::vector<CampStats> campStatsMap(const std::vector<float> &h);

// True if a camp can go here: its disk fits in the box and its relief is at most kCampMaxReliefMm
bool campFlat(const CampStats &s);

// The lowest camp (lowest meanMm) that passes campFlat and whose center is at least kCampSeparationMm from every
// center in awayFrom; -1 if there is none. Ties go to the lower cell index, so the same sand gives the same camp.
int lowestCamp(const std::vector<CampStats> &stats, const std::vector<int> &awayFrom);

// Stickiness, so a camp on a broad flat floor doesn't wander with the noise between rebuilds: the previous camp
// (center previous, or -1 for none) stays if it still passes campFlat, is still kCampSeparationMm from every center in
// awayFrom, and sits no more than kCampStickMm above lowest (this rebuild's lowestCamp). Otherwise lowest.
int stickyCamp(const std::vector<CampStats> &stats, int lowest, int previous, const std::vector<int> &awayFrom);

// Which camp each cell's sand drains to: flood() seeded with every cell of each camp's disk, labeled with the
// camp's position in camps (0 or 1). Every cell gets a label (the flood reaches the whole box).
std::vector<int> campDrainage(const std::vector<float> &h, const std::vector<int> &camps);

// Drainage score of each camp, cm^3: the sand that drains to it (drainsTo, from campDrainage) standing above the
// camp's mean height, each cell counted from 0 (a cell below the camp adds nothing; it never subtracts)
std::vector<float> campScores(const std::vector<float> &h, const std::vector<int> &camps,
							  const std::vector<CampStats> &stats, const std::vector<int> &drainsTo);

// ---- Bases ------------------------------------------------------------------------------------

// A base area of the resort: a camp of flat, low ground where the runs end
struct Base {
	int centerIdx;			// Center cell of the camp's disk (where the Resort view puts the base's dot)
	float scoreCm3;			// Drainage score: sand that drains to this camp, above it (see campScores)
	std::vector<int> cells;	// The camp's disk (see campCells)
};

// Hysteresis for showing a camp as a base: it needs kBaseOnRatio of the best camp's score to appear, but only
// kBaseOffRatio to stay, so it doesn't flicker when its score hovers near the threshold. The best camp itself always
// passes (its ratio is 1). wasPresent = the previous result had a base at (about) the same place.
bool keepCamp(float bestScore, float score, bool wasPresent);

// True if prevBases (the previous result's bases; null on the first run) has a base whose center is within
// kBaseMatchRadiusMm of centerIdx. Compares positions, never indices: a camp's index can change between rebuilds.
bool hadBaseNear(const std::vector<Base> *prevBases, int centerIdx);

#endif
