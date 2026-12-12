#ifndef PARAMS_HPP
#define PARAMS_HPP

// Every parameter of the resort analysis, in one place, one section per phase.
// Tunable values are the knobs to adjust against real sand; fixed values are named so the code reads
// clearly, and are not meant for tuning. Lengths are in mm on the sand unless the name says otherwise.

// ---- Bases (Phase 3) --------------------------------------------------------------------------
// A base is a camp: a disk of flat, low ground anywhere in the box, the lowest place skiers can gather, which is where
// runs coming down the slopes end up. Up to two camps; each becomes a base if enough sand drains to it.

// Tunable: the knobs to adjust against real sand.
constexpr float kCampDiameterMm = 80.0f;	// A camp is a disk this wide (221 cells)
// Flat enough for a camp: highest minus lowest cell in the disk at most this. Measured over the whole disk rather
// than cell by cell, because a single cell's slope on real sand is mostly noise (even the flattest 80 mm patches on the
// saved grids have only 40-60% of their cells under 12 degrees), while 15 mm over 80 mm is about 10 degrees on
// average. Keeps a camp out of a dug hole (25+ mm of relief) and off a pile's flank. Real-sand camps sit at 12-14 mm.
constexpr float kCampMaxReliefMm = 15.0f;
// Two camps' centers at least this far apart: far enough that two camps read as two places, not one big one
constexpr float kCampSeparationMm = 250.0f;
// A camp becomes a base once the sand draining to it reaches 40% of the best camp's (the best camp always does)
constexpr float kBaseOnRatio = 0.30f;

// Fixed: named so the code reads clearly, not meant for tuning.
// A base stays until its camp's share falls below 25% of the best camp's. Only needs to sit comfortably below
// kBaseOnRatio, so a share hovering near one threshold can't flip the base on and off.
constexpr float kBaseOffRatio = 0.15f;
// A camp this close (mm) to one of last rebuild's bases counts as "the same base", for the on / off hysteresis
constexpr float kBaseMatchRadiusMm = 60.0f;
// A camp stays where it was unless a new spot is lower by more than this. About the noise left in the terrain grid
// (the same 2 mm as kFloodToleranceMm): on a broad flat floor every spot is equally low to within the noise, and
// without this the camp would jump around it between rebuilds of unchanged sand.
constexpr float kCampStickMm = 2.0f;
// Heights closer together than this count as equal in the drainage flood's queue (see flood()). About the noise
// left in the terrain grid: smaller differences are noise, and must not decide which way water crosses flat sand,
// or which camp a cell drains to would flip between rebuilds. Real slopes rise more than this within a cell or two,
// so they still steer the water.
constexpr float kFloodToleranceMm = 2.0f;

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
constexpr float kRunStripWidthMm = 40.0f;
// Two runs are redundant if more than this share of one lies within kRunStripWidthMm of the other: their strips
// would be painted over each other for most of the way, and read as one run. Runs from different faces still meet
// near the base they share: with 60 mm strips the kept runs on the test terrains overlap 25-45% (cliffcone 45%),
// so this can't go much lower without dropping runs that only merge at the bottom.
constexpr float kMaxRunOverlap = 0.75f;
// Smoothing (Step 6). A raw run zigzags from cell to cell in 45-degree steps; these turn it into a smooth curve.
// Keep every 4th cell before smoothing (always the first and last): about 19 mm between control points, so the
// smoothing rounds the run's real bends, not the cell-to-cell staircase
constexpr int kKeepEveryNthCell = 4;
// Corner-cutting passes (Chaikin). Each pass doubles the points and rounds every corner further; 3 if runs still
// look jagged
constexpr int kChaikinRounds = 2;
// Spacing of the final, evenly spaced run points, mm. Even spacing lets grading (Step 7) slide a fixed window of
// points along a run, and lets skiers (Phase 6) move along the run by arc length
constexpr float kResampleMm = 2.0f;
// Grading (Step 7): a run is as hard as its steepest stretch this long (25 points at kResampleMm). Long enough that
// one noisy cell or a lip at the start can't make a run black, short enough to catch a steep pitch in an easy run
constexpr float kGradeWindowMm = 50.0f;

// Drawing (Step 8). Tunable: the look, judged from a few feet back, the way the audience sees it.
// Each run is a kRunStripWidthMm strip: a colored line along each edge, and a faint wash of the same color between.
constexpr float kRunEdgeAlpha = 0.70f;	// Opacity of a run's edge lines: carries the grade color across the room
constexpr float kRunFillAlpha = 0.12f;	// Opacity of the wash inside the edges, so the sand shows through. 0 = outlines only
// Fixed: on every rebuild the old runs fade out and the new ones fade in over this long (s), so they never pop
constexpr float kRunFadeSec = 1.0f;

#endif
