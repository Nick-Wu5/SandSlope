#ifndef SKIERS_HPP
#define SKIERS_HPP

#include <glm/glm.hpp>
#include <memory>
#include <random>
#include <vector>
#include "analysis/resort.hpp"
#include "analysis/runs.hpp"

// Skiers: little figures that ski down the runs. They move every frame, so they live here, outside the immutable
// resort result. No GL, so resort_test can run them. Positions are sandbox mm, like Run::pts

// ---- Sampling a run -----------------------------------------------------------------------------

// Where a run is at one distance along it, and which way it goes there
struct RunSample {
	glm::vec2 point;	// The position, mm
	glm::vec2 tangent;	// Unit direction of travel (downhill along the run)
	glm::vec2 normal;	// Tangent turned 90 degrees CCW (-t.y, t.x): unit, to the left of travel; the carve's sideways
};

// The run at distance sMm along it (clamped to 0 .. lengthMm): point interpolated between the two run points around
// it, tangent from their segment. The segment is found with one division, since points are kResampleMm apart
RunSample sampleRun(const Run &run, float sMm);

// ---- Skiers and their motion --------------------------------------------------------------------

// One skier's state. Position and facing are derived when needed (skierPose), never stored, so they can't drift
struct Skier {
	// The result its run belongs to; holding it keeps a vanished run alive while the skier fades out with it
	std::shared_ptr<const ResortAnalysis> result;
	int runIdx;			// Index into result->runs
	float sMm;			// Distance along the run from its start, mm
	float speedMmS;		// From the run's grade, +- kSpeedJitter
	float carvePhase0;	// Random start phase, radians, so skiers on one run don't wiggle in lockstep
	float ageSec;		// Time since it appeared, for the spawn fade-in
	int spriteIdx;		// Which character image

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
// So it points most sideways crossing the center line and straight down the run at each swing's edge
SkierPose skierPose(const Skier &skier);

// A grade's speed (kSpeedGreenMmS, kSpeedBlueMmS, kSpeedBlackMmS), before each skier's jitter
float gradeSpeedMmS(Grade grade);

// A skier's own visibility, 0..1: linear fade-in over kSkierFadeInSec times fade-out over its last
// kSkierArriveFadeMm (SkierSystem::alphaOf adds the run's cross-fade)
float skierAlpha(const Skier &skier);

// Which run of `to` continues run runIdx of `from` after a rebuild (match rules: see kRunMatchMm); the nearest
// summit wins ties. -1 if the run is gone
int matchRun(const ResortAnalysis &from, int runIdx, const ResortAnalysis &to);

// Every skier on the sand, plus the spawn timers. The app calls update once a frame; resort_test uses made-up
// frame times. All randomness comes from one seeded generator, so test runs repeat exactly
class SkierSystem {
public:
	explicit SkierSystem(unsigned seed = 334) : rng(seed) {}

	// A new result replaces the current one (as the runs' cross-fade starts). For each current run (matchRun):
	//  - still there: its skiers move onto the new run at the same fraction of its length; it keeps its spawn timer
	//  - gone: its skiers stay on it and fade out with it, removed when the fade ends
	// A result still fading from an earlier swap is dropped now, with its skiers. Brand-new runs get seeded skiers
	// and a random first spawn wait
	void onResultSwap(std::shared_ptr<const ResortAnalysis> result);

	// One frame of dtSec (clamped to kMaxDtSec). runFade is the runs' cross-fade, 0 -> 1 after a swap (1 otherwise),
	// the same value the run strips use, so skiers fade with their runs:
	//  1. move: sMm += speedMmS * dt, ageSec += dt;
	//  2. a skier at or past the end of its run (sMm >= lengthMm) reaches the base: onReachBase;
	//  3. once runFade reaches 1, skiers on vanished runs are removed and the old result let go;
	//  4. each current run's timer counts down; at 0 it spawns at the top (unless capped) and restarts
	void update(float dtSec, float runFade = 1.0f);

	// Visibility 0..1: skierAlpha times its run's fade (vanished: 1 - runFade, brand new: runFade, carried over: 1)
	float alphaOf(const Skier &skier) const;

	// Put a skier on the sand as is (tests place skiers by hand; spawning uses it too)
	void add(const Skier &skier);

	const std::vector<Skier> &all() const { return skiers; }
	int countOnRun(int runIdx) const;	// Skiers on run runIdx of the current result
	int addedCount() const { return added; }			// Skiers ever added (spawned, seeded or by hand)
	int reachedBaseCount() const { return reachedBase; }	// Skiers ever removed by onReachBase
	int fadedOutCount() const { return fadedOut; }			// Skiers ever removed with a vanished run

private:
	// Skier i has reached the bottom of its run: remove it
	void onReachBase(size_t i);

	// A new skier sMm down current run runIdx, with random speed jitter, carve phase and character
	void spawn(int runIdx, float sMm);

	// kSeedSkiersPerRun skiers on a brand-new run: one at a random spot in the middle half of each equal stretch, so
	// they stay apart and clear of the top and base. Respects kMaxSkiers
	void seed(int runIdx);

	float nextSpawnWait();	// kSpawnIntervalSec * (1 +- up to kSpawnJitter)

	std::vector<Skier> skiers;
	std::shared_ptr<const ResortAnalysis> current;	// The result new skiers spawn on (null before the first)
	std::shared_ptr<const ResortAnalysis> previous;	// The result fading out, while its vanished runs' skiers finish
	std::vector<float> spawnTimers;					// Seconds until each current run's next spawn
	std::vector<bool> runIsNew;						// Per current run: brand new at the last swap
	float fade = 1.0f;								// runFade from the latest update
	std::mt19937 rng;
	int added = 0, reachedBase = 0, fadedOut = 0;
};

#endif
