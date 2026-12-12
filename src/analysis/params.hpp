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
// A camp becomes a base once the sand draining to it reaches 30% of the best camp's (the best camp always does)
constexpr float kBaseOnRatio = 0.30f;

// Fixed: named so the code reads clearly, not meant for tuning.
// A base stays until its camp's share falls below 15% of the best camp's. Only needs to sit comfortably below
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
constexpr float kSummitMinReliefMm   = 60.0f;	// A summit must stand this far above the lowest cell around it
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
constexpr float kSummitReliefRadiusMm = 200.0f;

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
// Width of a run's drawn strip, mm (4 cm: reads as a ski run from across the room). Also what "overlapping" means
// when choosing runs: two strips overlap wherever their center lines are closer than this.
constexpr float kRunStripWidthMm = 40.0f;
// Two runs are redundant if more than this share of one lies within kRunStripWidthMm of the other: their strips
// would be painted over each other for most of the way, and read as one run. Runs from different faces still meet
// near the base they share: with 40 mm strips the kept runs on the test terrains overlap up to 68% (ridge 68%,
// piles20 58%, cliffcone 37%), so this can't go much lower without dropping runs that only merge at the bottom.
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

// ---- Skiers (Phase 6) -------------------------------------------------------------------------
// Times in seconds, speeds in mm/s. Skiers live in src/sim/skiers.hpp; their parameters sit here with the others.

// Tunable: the knobs to adjust at the sandbox.
// The carve: each skier swings side to side across its run in a sine wave, tied to distance travelled (not time), so
// the carve has the same shape at any speed.
constexpr float kCarveWavelengthMm = 60.0f;	// One full left-right-left carve every 60 mm (2.4 in) down the run
// How far a skier's center swings off the run's center line, either way: 6 mm (0.24 in). Keep it under 8.5 mm
// (0.33 in), so the center stays well inside the 40 mm strip (20 mm each side of the center line) and the swing
// reads as carving down the run, not wandering off it.
constexpr float kCarveAmpMm = 6.0f;
// How far the sprite turns either way from straight down the run through each carve. About the angle the carve's
// path itself turns at its steepest (atan(2 pi * kCarveAmpMm / kCarveWavelengthMm) = 32 degrees), so the skier points
// the way it is actually moving.
constexpr float kCarveSwingDeg = 30.0f;
// Speed down a run by its grade, before each skier's own jitter. Green 30 mm/s (1.2 in/s) takes about 8-10 s on a
// typical run; steeper runs are faster, so the grades read from across the room by how the skiers move.
constexpr float kSpeedGreenMmS = 30.0f;
constexpr float kSpeedBlueMmS = 45.0f;	// 1.8 in/s
constexpr float kSpeedBlackMmS = 65.0f;	// 2.6 in/s
// Average time between new skiers at the top of each run. Tuned on real sand from 4 s: skiers came a little too often
constexpr float kSpawnIntervalSec = 5.0f;
// A skier's size on the sand along its longer side: 20 mm (0.8 in). Tuned on real sand from 25 mm, which looked a
// little too big; still easy to see from across the room.
constexpr float kSkierSizeMm = 20.0f;

// Fixed: named so the code reads clearly, not meant for tuning.
// Each skier's speed is its grade's speed times 1 +- up to this (15%), so skiers on one run spread out instead of
// moving as a block
constexpr float kSpeedJitter = 0.15f;
// Each wait for the next spawn is kSpawnIntervalSec times 1 +- up to this (40%): 3 to 7 s at 5 s. Evenly timed
// spawns would march down every run in lockstep, and runs started together would spawn together forever.
constexpr float kSpawnJitter = 0.4f;
// Spawning on a run pauses while it has this many skiers, and everywhere while the resort has kMaxSkiers (6 runs x 4)
constexpr int kMaxSkiersPerRun = 4;
constexpr int kMaxSkiers = 24;
// Skiers placed partway down each brand-new run, so it isn't empty for the ~10 s the first one takes to come down
constexpr int kSeedSkiersPerRun = 2;
// A new skier fades in over this long, so it doesn't pop into view
constexpr float kSkierFadeInSec = 0.3f;
// A skier fades out over its last 15 mm (0.6 in) before the base, where it is removed
constexpr float kSkierArriveFadeMm = 15.0f;
// How many character images there are (assets/skier1.png .. skier5.png); each skier gets one at random
constexpr int kSkierSpriteCount = 5;
// Which way the skiers face in the images, degrees (0 = right, counterclockwise): all five face DOWN the image, toward
// the viewer, as top-down skiing art usually does. You see their faces (goggles over a nose) and the fronts of their
// helmets; the points beside their heads are the ski tails sticking up behind them. Each sprite is turned by
// heading - kSpriteForwardDeg, so every character faces along its run, down the slope.
constexpr float kSpriteForwardDeg = 270.0f;
// Each image pixel becomes a kSpriteUpscale x kSpriteUpscale block of texels at load time, then the texture is sampled
// with linear filtering. Linear alone blurs pixel art; nearest alone keeps it crisp but makes a continuously turning
// sprite shimmer. Big nearest blocks sampled linearly get both: blending only happens in a thin band where two blocks
// meet, so edges stay sharp, but that band moves smoothly as the sprite turns, instead of whole pixels popping.
constexpr int kSpriteUpscale = 4;
// Transparent border added around every image, in image pixels, before the upscale. Most of the art runs right to its
// image's edge (ski tips and tails), which the quad's edge would cut off hard; the border lets it fade out like
// every other edge of the art.
constexpr int kSpritePadPx = 1;
// On a rebuild, a new run "is the same run" as an old one (and its skiers carry on, untouched) if it starts from the
// same slot of a summit within 20 mm (0.8 in) of the old run's summit, ends at the same base (one within
// kBaseMatchRadiusMm of the old base: by place, since base numbers can swap), and is within 10% of the old length.
// Loose enough for a rebuild of unchanged sand, whose summits move a cell or two in the noise; tight enough that a
// run that really moved fades out and lets the new one fade in.
constexpr float kRunMatchMm = 20.0f;
constexpr float kRunMatchLenRatio = 0.10f;
// Longest frame step a skier moves by. A hitch (a slow rebuild, the Kinect restarting, a debugger pause) would
// otherwise move every skier by the whole gap at once and teleport it down the run; past this they just slow down
// for that frame. 0.1 s is six frames at 60 Hz: far above a normal frame, so ordinary frames are never cut.
constexpr float kMaxDtSec = 0.1f;

#endif
