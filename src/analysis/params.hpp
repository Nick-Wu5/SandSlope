#ifndef PARAMS_HPP
#define PARAMS_HPP

// Every parameter of the resort analysis, one section per part. Tunable values are knobs to adjust against real
// sand; fixed values are named for readability, not for tuning. Lengths are mm on the sand unless named otherwise

// ---- Bases ------------------------------------------------------------------------------------
// A base is a camp: a disk of flat, low ground where the runs end. Up to two; each becomes a base if enough sand
// drains to it

// Tunable
constexpr float kCampDiameterMm = 80.0f;	// A camp is a disk this wide (221 cells)
// Flat enough for a camp: highest minus lowest cell in the disk at most this (~10 degrees over 80 mm). Measured over
// the disk because per-cell slope on real sand is mostly noise. Keeps camps out of dug holes (25+ mm) and off pile
// flanks; real-sand camps sit at 12-14 mm
constexpr float kCampMaxReliefMm = 15.0f;
constexpr float kCampSeparationMm = 250.0f;	// Min distance between camp centers, so two camps read as two places
constexpr float kBaseOnRatio = 0.30f;		// A camp becomes a base at this share of the best camp's drainage

// Fixed
constexpr float kBaseOffRatio = 0.15f;		// A base stays until its share falls below this (hysteresis vs kBaseOnRatio)
constexpr float kBaseMatchRadiusMm = 60.0f;	// A camp this close to a previous base is "the same base" for hysteresis
// A camp only moves if a new spot is lower by more than this (~grid noise), so on a broad flat floor it doesn't
// jump around between rebuilds of unchanged sand
constexpr float kCampStickMm = 2.0f;
// Heights closer than this tie in the drainage flood's queue (see flood()), so noise can't decide which way water
// crosses flat sand. Real slopes rise more than this within a cell or two, so they still steer the water
constexpr float kFloodToleranceMm = 2.0f;

// ---- Summits ----------------------------------------------------------------------------------

// Tunable
constexpr float kSummitMinReliefMm   = 60.0f;	// A summit must stand this far above the lowest cell around it
// Summits closer than this merge into the higher one. At 120, flank lumps and ridge noise became extra summits;
// keep under 200 so two piles 20 cm apart (piles20) stay two
constexpr float kSummitMergeRadiusMm = 180.0f;

// Fixed
// A candidate is the highest cell within this distance; only needs to beat blur and noise bumps (merge does the rest)
constexpr float kSummitPeakRadiusMm = 40.0f;
// How far around a candidate to look for low ground. Defines what "relief" means, so it changes kSummitMinReliefMm too
constexpr float kSummitReliefRadiusMm = 200.0f;

// ---- Runs -------------------------------------------------------------------------------------

// Tunable
// A cell-to-cell step steeper than this is a cliff the search won't cross. Just above sand's angle of repose
// (~34 degrees), so only cut or dug walls are cliffs
constexpr float kMaxRunSlopeDeg = 38.0f;
// A step costs its length times 1 + kSteepPenalty * (slope / kMaxRunSlopeDeg)^2. 0 = shortest way down;
// higher = runs wind more to stay on gentle ground
constexpr float kSteepPenalty = 2.0f;
// How far a run may rise above its lowest point so far: a skier coasts over small rises and Kinect noise.
// Lower = more sand stranded in hollows; higher = runs cross dips a skier couldn't
constexpr float kMaxClimbMm = 7.5f;

// Fixed
// Runs start on a ring this far from each summit: far enough that directions differ, close enough to start near the top
constexpr float kStartRingMm = 30.0f;
constexpr int kStartSlots = 6;		// Starts per summit, evenly spaced around the ring (every 60 degrees)
// Each run follows the fall line this far before joining the search's pointers, so it goes down its own face
// instead of turning straight for the nearest base and bundling with its neighbors
constexpr float kLeadInMm = 80.0f;
// Two runs from one summit that meet within this distance of their starts share a face. Matches kLeadInMm
constexpr float kSameFaceJoinMm = 80.0f;
// Runs kept per summit (each on a different face) and in total, tallest summits first; ~6 reads clearly from afar
constexpr int kMaxRunsPerSummit = 3;
constexpr int kMaxRunsTotal = 6;
// Width of a run's drawn strip; also what "overlapping" means when choosing runs
constexpr float kRunStripWidthMm = 40.0f;
// Two runs are redundant if more than this share of one lies within a strip width of the other. Runs on different
// faces still overlap near a shared base (up to 68% on the test terrains), so this can't go much lower
constexpr float kMaxRunOverlap = 0.75f;
// Smoothing: turns a raw run's 45-degree cell zigzag into a curve
constexpr int kKeepEveryNthCell = 4;	// Keep every 4th cell (~19 mm apart) so smoothing rounds real bends, not stairs
constexpr int kChaikinRounds = 2;		// Corner-cutting passes; try 3 if runs still look jagged
constexpr float kResampleMm = 2.0f;		// Final point spacing; even spacing lets grading and skiers use arc length
// Grading: a run is as hard as its steepest stretch this long. Long enough to ignore one noisy cell,
// short enough to catch a steep pitch in an easy run
constexpr float kGradeWindowMm = 50.0f;

// Drawing. Tunable, judged from a few feet back: each run is a colored line along each edge plus a faint wash
constexpr float kRunEdgeAlpha = 0.70f;	// Edge line opacity: carries the grade color across the room
constexpr float kRunFillAlpha = 0.12f;	// Wash opacity, so the sand shows through. 0 = outlines only
constexpr float kRunFadeSec = 1.0f;		// Fixed: old runs fade out and new ones fade in over this long on a rebuild

// ---- Skiers -----------------------------------------------------------------------------------
// Times in seconds, speeds in mm/s. Skiers live in src/sim/skiers.hpp

// Tunable
// The carve: a sine-wave swing across the run, tied to distance (not time) so its shape is the same at any speed
constexpr float kCarveWavelengthMm = 60.0f;	// One full left-right-left carve per this distance
constexpr float kCarveAmpMm = 6.0f;			// Swing off the center line; keep under ~8.5 to stay well inside the strip
// Sprite turn either way through each carve. ~ the path's own max turn, atan(2 pi * amp / wavelength) = 32 degrees
constexpr float kCarveSwingDeg = 30.0f;
// Speed by grade, before per-skier jitter. Faster on steeper runs, so grades read from across the room
constexpr float kSpeedGreenMmS = 30.0f;		// ~8-10 s down a typical run
constexpr float kSpeedBlueMmS = 45.0f;
constexpr float kSpeedBlackMmS = 65.0f;
constexpr float kSpawnIntervalSec = 5.0f;	// Average time between new skiers at the top of each run
constexpr float kSkierSizeMm = 20.0f;		// Skier size on the sand, along its longer side

// Fixed
constexpr float kSpeedJitter = 0.15f;	// Each skier's speed is its grade's times 1 +- up to this, so they spread out
// Each spawn wait is kSpawnIntervalSec times 1 +- up to this (3-7 s at 5 s), so runs don't spawn in lockstep
constexpr float kSpawnJitter = 0.4f;
// Spawning pauses on a run with this many skiers, and everywhere at kMaxSkiers (6 runs x 4)
constexpr int kMaxSkiersPerRun = 4;
constexpr int kMaxSkiers = 24;
constexpr int kSeedSkiersPerRun = 2;		// Skiers placed partway down a brand-new run, so it isn't empty at first
constexpr float kSkierFadeInSec = 0.3f;		// A new skier fades in over this long
constexpr float kSkierArriveFadeMm = 15.0f;	// A skier fades out over its last this-many mm before the base
constexpr int kSkierSpriteCount = 5;		// Character images (assets/skier1.png .. skier5.png), one picked at random
// Direction the characters face in their images, degrees (0 = right, CCW): all face down the image, toward the
// viewer. Each sprite is turned by heading - kSpriteForwardDeg, so it faces down its run
constexpr float kSpriteForwardDeg = 270.0f;
// Each image pixel becomes an N x N texel block at load, then is sampled linearly: edges stay crisp like nearest,
// but turn smoothly instead of popping whole pixels
constexpr int kSpriteUpscale = 4;
// Transparent border (image px) around each image, so art touching the image edge fades out instead of being cut
constexpr int kSpritePadPx = 1;
// On a rebuild, a new run is "the same run" (its skiers carry on) if it starts from the same slot of a summit within
// kRunMatchMm of the old one, ends at the same base (by place), and is within kRunMatchLenRatio of the old length.
// Loose enough for noise, tight enough that a run that really moved cross-fades
constexpr float kRunMatchMm = 20.0f;
constexpr float kRunMatchLenRatio = 0.10f;
// Longest frame step a skier moves by, so a hitch (slow rebuild, debugger pause) slows skiers instead of teleporting
// them. Six frames at 60 Hz, so normal frames are never cut
constexpr float kMaxDtSec = 0.1f;

#endif
