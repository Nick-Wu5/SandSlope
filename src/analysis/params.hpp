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
// Within this distance of the box edge, a base region ignores kBaseMaxSlopeDeg. Real sand rises toward the walls
// (saved grids: ~7 mm over the last 20-25 mm, about 17 degrees), so the outlet sits on a steep lip and the gentle
// ground behind it was cut off: regions of 1-22 cells. 25 mm clears the lip on every saved grid (125-228 cells);
// 50 mm gave the same regions but switches the slope test off for nearly all of a 60 mm region.
constexpr float kBaseEdgeSlackMm = 25.0f;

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
// Two summits closer than this merge into the higher one. Raised from 120 before Phase 5, because each summit gets
// its own runs: at 120, a lump on a pile's flank (the shoulder test, 140 mm out) became a summit with runs starting
// halfway down the mountain, and a ridge crest split into 4 noise-placed summits. Kept under 200 so two piles 20 cm
// apart (piles20) still count as two.
constexpr float kSummitMergeRadiusMm = 180.0f;

// Fixed: named so the code reads clearly, not meant for tuning.
// Candidate neighborhood: a summit candidate is the highest cell within this distance. Only needs to be
// bigger than the blur and noise bumps; the merge radius (tunable, later) does the real thinning.
constexpr float kSummitPeakRadiusMm = 40.0f;
// How far around a candidate to look for the low ground it must rise above. Structural: this distance
// defines what "relief" means, so changing it changes the meaning of the relief threshold too.
constexpr float kSummitReliefRadiusMm = 150.0f;

// ---- Runs (Phase 5) ---------------------------------------------------------------------------

// Tunable: the knobs to adjust against real sand.
// A single cell-to-cell step steeper than this is a cliff: the run search won't cross it. Just above sand's angle
// of repose (~34 degrees), so any slope sand can hold is skiable and only cut or dug walls are cliffs.
constexpr float kMaxRunSlopeDeg = 38.0f;
// How much more steep steps cost: a step costs its length times 1 + kSteepPenalty * (slope / kMaxRunSlopeDeg)^2.
// 0 = runs take the shortest way down whatever the steepness; higher = runs wind more to stay on gentler ground.
// Squared, so gentle steps cost almost nothing extra and only the steep ones are pushed away.
constexpr float kSteepPenalty = 2.0f;
// How far a run may rise above the lowest point before it, in mm: a skier carrying speed coasts over a small rise.
// Also absorbs real sand and Kinect noise, which leave bumps of a few mm on a slope. Lower = runs avoid every
// rise and hollows strand more of the sand; higher = runs cross dips and low saddles a real skier couldn't.
constexpr float kMaxClimbMm = 7.5f;

// Fixed: named so the code reads clearly, not meant for tuning.
// Runs start on a ring this far out from each summit: far enough from the peak that the directions really differ
// (at the peak itself every direction is "down"), close enough that the run still starts near the top.
constexpr float kStartRingMm = 30.0f;
// Starts per summit, evenly spaced around the ring: one per 60 degrees
constexpr int kStartSlots = 6;
// Each run first follows the fall line (the steepest allowed downhill step, again and again) for this far from its
// start, then joins the search's pointers. Without it, a start only 3 cm from the peak turns straight for the
// nearest base, and runs from one summit bundle together; with it, each run goes down its own face, as real runs
// do, and curves toward the base lower down.
constexpr float kLeadInMm = 80.0f;
// Two runs from one summit that share a cell within this distance of the start (along either run) come down the same
// face: they pour into the same gully almost at once, so drawing both would just double one run. Matches kLeadInMm,
// so runs whose fall lines converge count as one face.
constexpr float kSameFaceJoinMm = 80.0f;
// Runs kept per summit, each on a different face, and in total over all summits (tallest summits first). Six runs
// is about what reads clearly on a sandbox from across the room.
constexpr int kMaxRunsPerSummit = 3;
constexpr int kMaxRunsTotal = 6;
// Width of a run's drawn strip, mm (6 cm: reads as a ski run from across the room). Also what "overlapping" means
// when choosing runs: two strips overlap wherever their center lines are closer than this.
constexpr float kRunStripWidthMm = 60.0f;
// Two runs are redundant if more than this share of one lies within kRunStripWidthMm of the other: their strips
// would be painted over each other for most of the way, and read as one run. Runs from different faces still meet
// near the base they share: with 60 mm strips the kept runs on the test terrains overlap 25-45% (cliffcone 45%),
// so this can't go much lower without dropping runs that only merge at the bottom.
constexpr float kMaxRunOverlap = 0.5f;

#endif
