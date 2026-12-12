#ifndef BASES_HPP
#define BASES_HPP

#include <vector>
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/summits.hpp"		// diskOffsets

// Bases: camps on the lowest flat ground, where the runs end. Up to two flat disks: the lowest, and the
// lowest at least kCampSeparationMm from it. A Priority-Flood from the camps measures how much sand drains to each;
// a camp becomes a base if enough does, compared with the best camp. No GL or Kinect

// ---- Drainage ---------------------------------------------------------------------------------

// Priority-Flood with watershed labels (Barnes, Lehman & Mulla 2014, arXiv:1511.04463; see README References).
// Raises a lake from the seed cells and labels each cell with the seed whose water reaches it first, i.e. the
// seed it drains to. Pits fill and spill, so hollows still drain somewhere; unreachable cells keep -1.
// Two refinements keep noise from deciding where water goes:
//  - queue levels round down to kFloodToleranceMm steps, so noise ties and FIFO spreads water evenly on flats
//  - a popped cell takes the label of its steepest-dropping finished neighbor, so water runs downhill on slopes
// seeds[k] is a cell index and seedLabels[k] its label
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

// CampStats for a camp centered on every cell (meanMm and reliefMm only where fits)
std::vector<CampStats> campStatsMap(const std::vector<float> &h);

// True if a camp can go here: its disk fits in the box and its relief is at most kCampMaxReliefMm
bool campFlat(const CampStats &s);

// Lowest flat camp at least kCampSeparationMm from every center in awayFrom; -1 if none. Ties: lower cell index
int lowestCamp(const std::vector<CampStats> &stats, const std::vector<int> &awayFrom);

// Keeps the previous camp (or -1) if it's still flat, still far from awayFrom, and within kCampStickMm of lowest;
// otherwise lowest. Stops a camp on a broad flat floor from wandering with the noise
int stickyCamp(const std::vector<CampStats> &stats, int lowest, int previous, const std::vector<int> &awayFrom);

// Which camp (index into camps) each cell drains to: flood() seeded with each camp's disk
std::vector<int> campDrainage(const std::vector<float> &h, const std::vector<int> &camps);

// Drainage score of each camp, cm^3: the volume of its draining sand above the camp's mean (cells below add 0)
std::vector<float> campScores(const std::vector<float> &h, const std::vector<int> &camps,
							  const std::vector<CampStats> &stats, const std::vector<int> &drainsTo);

// ---- Bases ------------------------------------------------------------------------------------

// A base area of the resort: a camp of flat, low ground where the runs end
struct Base {
	int centerIdx;			// Center cell of the camp's disk (where the Resort view puts the base's dot)
	float scoreCm3;			// Drainage score: sand that drains to this camp, above it (see campScores)
	std::vector<int> cells;	// The camp's disk (see campCells)
};

// Hysteresis: a camp needs kBaseOnRatio of the best score to appear but only kBaseOffRatio to stay, so it doesn't
// flicker. wasPresent = the previous result had a base at about the same place
bool keepCamp(float bestScore, float score, bool wasPresent);

// True if prevBases (null on the first run) has a base within kBaseMatchRadiusMm of centerIdx. By position,
// since indices can change between rebuilds
bool hadBaseNear(const std::vector<Base> *prevBases, int centerIdx);

#endif
