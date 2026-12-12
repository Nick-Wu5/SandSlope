#ifndef SKIERS_HPP
#define SKIERS_HPP

#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <vector>
#include "analysis/resort.hpp"
#include "analysis/runs.hpp"

// Phase 6, skiers: little figures that ski down the Phase 5 runs.
// The runs are part of the immutable resort result; the skiers move every frame, so they live here, outside it.
// Plain C++ with no GL, so resort_test can run the motion without a window. Positions are in sandbox mm, like
// Run::pts (from the bottom-left corner of the box, y up the projection).

// ---- Sampling a run -----------------------------------------------------------------------------

// Where a run is at one distance along it, and which way it goes there
struct RunSample {
	glm::vec2 point;	// The position, mm
	glm::vec2 tangent;	// Unit direction of travel (downhill along the run)
	glm::vec2 normal;	// The tangent turned 90 degrees counterclockwise, (-t.y, t.x): unit, pointing to the left of
						// the direction of travel as the projection is drawn. The sideways direction for the carve
};

// The run at distance sMm from its start, measured along it. sMm is clamped to 0 .. run.lengthMm, so 0 gives the
// first point and lengthMm the last. The point is interpolated between the two run points around sMm; the tangent
// is the direction of the segment between them, so it changes in small steps from one 2 mm segment to the next.
// The segment is found with one division, since run points are kResampleMm apart (see resampleEvenly).
RunSample sampleRun(const Run &run, float sMm);

// ---- Skiers and their motion --------------------------------------------------------------------

// One skier: only what changes or differs between skiers. Where it is on the sand and which way it faces are worked
// out from this when needed (skierPose), never stored, so they can't fall out of step with it.
struct Skier {
	// The result its run belongs to. Holding it keeps the run alive even after a rebuild replaces that result, so a
	// skier can finish fading out on a run that no longer exists (Step 4).
	std::shared_ptr<const ResortAnalysis> result;
	int runIdx;			// Index into result->runs
	float sMm;			// Distance along the run from its start, mm
	float speedMmS;		// From the run's grade, +- kSpeedJitter (Step 3)
	float carvePhase0;	// Random start phase, radians, so skiers on one run don't wiggle in lockstep
	float ageSec;		// Time since it appeared, for the spawn fade-in (Step 3)
	int spriteIdx;		// Which character image (Step 6)

	const Run &run() const { return result->runs[runIdx]; }
};

// Where a skier is and which way it faces, worked out from its state
struct SkierPose {
	glm::vec2 posMm;	// Its center, mm
	float headingRad;	// The direction it faces, radians: 0 = +x, counterclockwise (like the start slots)
	float offsetMm;		// How far its center is off the run's center line, along the normal (+ = the run's left)
};

// A skier's pose, from its distance along the run and its carve phase:
//   phase   = carvePhase0 + 2 pi * sMm / kCarveWavelengthMm      tied to distance, not time
//   offset  = kCarveAmpMm * sin(phase)                           sideways, along the run's normal
//   heading = run direction + kCarveSwingDeg * cos(phase)        a quarter cycle ahead of the offset
// So the skier points most sideways while crossing the center line, and straight down the run at the edges of each
// swing, like a real carve.
SkierPose skierPose(const Skier &skier);

// A grade's speed (kSpeedGreenMmS, kSpeedBlueMmS, kSpeedBlackMmS), before each skier's jitter
float gradeSpeedMmS(Grade grade);

// How visible a skier is on its own, 0..1: fadeIn * arriveFade. fadeIn rises 0 -> 1 over its first
// kSkierFadeInSec; arriveFade falls 1 -> 0 over its last kSkierArriveFadeMm before the base. Both linear.
// SkierSystem::alphaOf multiplies in the fade of its run during a rebuild's cross-fade.
float skierAlpha(const Skier &skier);

// Which run of result `to` is run runIdx of result `from`, after a rebuild: the run with the same start slot, from a
// summit within kRunMatchMm of the old run's summit, to a base within kBaseMatchRadiusMm of the old run's base, and
// whose length is within kRunMatchLenRatio of the old run's. If several qualify, the one whose summit is nearest.
// -1 if none: the run is gone.
int matchRun(const ResortAnalysis &from, int runIdx, const ResortAnalysis &to);

// Every skier on the sand, and the spawn timers that make new ones. Plain C++: the app calls update once a frame;
// resort_test drives it with made-up frame times. All randomness (speed jitter, carve phase, character, spawn
// timing, seeding) comes from one generator seeded at construction, so a test run is the same every time.
class SkierSystem {
public:
	explicit SkierSystem(unsigned seed = 334) : rng(seed) {}

	// A new resort result, the moment it replaces the old one (when the app starts the runs' cross-fade). Each run of
	// the current result is looked up in the new one (matchRun):
	//  - still there: its skiers move onto the new run (result, runIdx), their distance scaled by the ratio of the
	//    lengths so they carry on from the same place, and the run keeps its spawn timer. Unchanged sand: nothing moves;
	//  - gone: its skiers stay on it (their shared_ptr keeps it alive) and fade out with it (see alphaOf), and are
	//    removed when the fade ends (see update).
	// The current result becomes the one fading out. A result that was still fading out (a second rebuild within the
	// fade) is dropped now, with any skiers still on it, as the app drops its run strips. Every new run that no old run
	// continues as is brand new: kSeedSkiersPerRun skiers partway down (see seed), fading in with it, and its own spawn
	// timer, started at a random wait so the runs don't spawn together. Spawning only ever happens on the new result.
	void onResultSwap(std::shared_ptr<const ResortAnalysis> result);

	// One frame, dtSec seconds of real time, clamped to 0 .. kMaxDtSec so a long hitch can't teleport skiers.
	// runFade is the runs' cross-fade, 0 -> 1 over kRunFadeSec after a swap (1 when no fade is running): the same value
	// the app fades the run strips by, so skiers fade exactly with their runs.
	//  1. move: sMm += speedMmS * dt, ageSec += dt;
	//  2. a skier at or past the end of its run (sMm >= lengthMm) reaches the base: onReachBase;
	//  3. once runFade reaches 1, the skiers left on vanished runs are removed, and the old result let go;
	//  4. each run of the current result counts down its timer; at 0 it spawns a skier at the top (unless the run
	//     has kMaxSkiersPerRun or the resort kMaxSkiers) and starts the next wait.
	void update(float dtSec, float runFade = 1.0f);

	// How visible a skier is, 0..1: skierAlpha times its run's fade. A skier on a run that vanished fades with it,
	// (1 - runFade); one on a brand-new run fades in with it, runFade; one on a run that carried over is unaffected.
	float alphaOf(const Skier &skier) const;

	// Put a skier on the sand as it is (the tests use it to place skiers by hand; spawning goes through it too)
	void add(const Skier &skier);

	const std::vector<Skier> &all() const { return skiers; }
	int countOnRun(int runIdx) const;	// Skiers on run runIdx of the current result
	int addedCount() const { return added; }			// Skiers ever added (spawned, seeded or by hand)
	int reachedBaseCount() const { return reachedBase; }	// Skiers ever removed by onReachBase
	int fadedOutCount() const { return fadedOut; }			// Skiers ever removed with a vanished run

private:
	// Skier i has reached the bottom of its run. For now it is simply removed; lifts will later replace this one
	// function with boarding the lift, so nothing else may remove a skier that reached its base.
	void onReachBase(size_t i);

	// A new skier on run runIdx of the current result, sMm along it, age 0 (so it fades in), with a random speed
	// (its grade's, +- kSpeedJitter), carve phase (0 .. 2 pi) and character (0 .. kSkierSpriteCount - 1)
	void spawn(int runIdx, float sMm);

	// kSeedSkiersPerRun skiers on a brand-new run, spaced apart: the run is cut into that many equal stretches, and
	// one skier goes at a random distance in the middle half of each. So two seeds are always at least half a stretch
	// apart, and at least a quarter of a stretch from the top (where spawns appear) and from the base. Skipped once
	// the resort has kMaxSkiers.
	void seed(int runIdx);

	float nextSpawnWait();	// kSpawnIntervalSec * (1 +- up to kSpawnJitter)

	std::vector<Skier> skiers;
	std::shared_ptr<const ResortAnalysis> current;	// The result new skiers spawn on (null before the first)
	std::shared_ptr<const ResortAnalysis> previous;	// The result fading out, while its vanished runs' skiers finish
	std::vector<float> spawnTimers;					// Seconds until each current run's next spawn
	std::vector<bool> runIsNew;						// Per current run: brand new at the last swap (fades in with runFade)
	float fade = 1.0f;								// runFade from the latest update
	std::mt19937 rng;
	int added = 0, reachedBase = 0, fadedOut = 0;
};

#endif
