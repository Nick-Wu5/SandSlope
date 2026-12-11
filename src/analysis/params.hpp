#ifndef PARAMS_HPP
#define PARAMS_HPP

// Every parameter of the resort analysis, in one place, one section per phase.
// Tunable values are the knobs to adjust against real sand; fixed values are named so the code reads
// clearly, and are not meant for tuning. Lengths are in mm on the sand unless the name says otherwise.

// ---- Bases (Phase 3) --------------------------------------------------------------------------

// Tunable: the knobs to adjust against real sand.
constexpr float kMinBaseScoreCm3 = 200.0f;	// Best outlet scores below this: no resort (the sand is flat)
constexpr float kBase2OnRatio    = 0.40f;	// Base 2 appears once its score reaches 40% of base 1's
constexpr float kBaseRadiusMm    = 60.0f;	// A base region reaches at most this far from its outlet

// Fixed: named so the code reads clearly, not meant for tuning.
// Perimeter window half-width in ring cells: 16 cells ~ 75 mm each side, ~15 cm of border in all.
// Structural: wide enough that one hill's runoff, which reaches the edge spread over neighboring border
// cells, lands in one window; narrow enough that the window still says where along the edge it leaves.
constexpr int kEdgeWindowHalfCells = 16;
// Heights closer together than this count as equal in the flood's queue (see flood()). About the noise
// left in the terrain grid: smaller differences are noise, and must not decide which way water crosses
// flat sand, or the outlets jump around between rebuilds. Real slopes rise more than this within a cell
// or two, so they still steer the water.
constexpr float kFloodToleranceMm = 2.0f;
// Base 2 disappears only once its score falls below 25% of base 1's. Only needs to sit comfortably
// below kBase2OnRatio, so a score hovering near one threshold can't flip base 2 on and off.
constexpr float kBase2OffRatio = 0.25f;
// Outlets this close (mm) count as "the same base" across rebuilds, for the hysteresis.
// Just needs to exceed how far an outlet jitters between rebuilds of unchanged sand.
constexpr float kBaseMatchRadiusMm = 60.0f;
// Steepest ground a base region may include, in degrees. Keeps the region on the flat ground at the foot
// of the slopes, where skiers gather; kBaseRadiusMm is what sets its visible size.
constexpr float kBaseMaxSlopeDeg = 12.0f;

// ---- Summits (Phase 4) ------------------------------------------------------------------------

// Tunable: the knobs to adjust against real sand.
constexpr float kSummitMinReliefMm   = 70.0f;	// A summit must stand this far above the lowest cell around it
constexpr float kSummitMergeRadiusMm = 120.0f;	// Two summits closer than this merge into the higher one

// Fixed: named so the code reads clearly, not meant for tuning.
// Candidate neighborhood: a summit candidate is the highest cell within this distance. Only needs to be
// bigger than the blur and noise bumps; the merge radius (tunable, later) does the real thinning.
constexpr float kSummitPeakRadiusMm = 40.0f;
// How far around a candidate to look for the low ground it must rise above. Structural: this distance
// defines what "relief" means, so changing it changes the meaning of the relief threshold too.
constexpr float kSummitReliefRadiusMm = 150.0f;

#endif
