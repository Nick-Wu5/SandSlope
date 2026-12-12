#include "sim/skiers.hpp"
#include <algorithm>
#include <cmath>
#include <glm/gtc/constants.hpp>

using namespace std;
using namespace glm;

RunSample sampleRun(const Run &run, float sMm) {
	const int n = (int)run.pts.size();
	// A finished run always has at least two points (a start and a base); these guards only keep a bad Run from
	// reading past the end. The direction is arbitrary but unit length, so callers never divide by zero.
	if (n == 0) return { vec2(0.0f), vec2(1.0f, 0.0f), vec2(0.0f, 1.0f) };
	if (n == 1) return { run.pts[0], vec2(1.0f, 0.0f), vec2(0.0f, 1.0f) };

	const float s = glm::clamp(sMm, 0.0f, run.lengthMm);

	// Which segment s falls on. Point k sits exactly k * kResampleMm along the run, for every point but the last
	// (resampleEvenly places them that way), so segment k covers k * kResampleMm .. (k + 1) * kResampleMm and its
	// number is s / kResampleMm, rounded down: no search. The last gap can be shorter than kResampleMm, so at the
	// very end the division can land one past the last segment; std::min keeps it on the last one.
	const int k = std::min(int(s / kResampleMm), n - 2);

	// How far along that segment, 0..1. From the points' own arc lengths rather than kResampleMm, so the short last
	// segment interpolates right too
	const float segLen = run.s[k + 1] - run.s[k];
	const float t = segLen > 0.0f ? glm::clamp((s - run.s[k]) / segLen, 0.0f, 1.0f) : 0.0f;
	const vec2 a = run.pts[k], b = run.pts[k + 1];

	// Consecutive run points are always distinct (each is at least part of a 2 mm step along the curve), so the
	// segment has a direction; the guard is for a malformed Run
	const vec2 d = b - a;
	const vec2 tangent = length(d) > 1e-6f ? d / length(d) : vec2(1.0f, 0.0f);
	return { mix(a, b, t), tangent, vec2(-tangent.y, tangent.x) };
}

SkierPose skierPose(const Skier &skier) {
	const RunSample here = sampleRun(skier.run(), skier.sMm);
	// The carve's phase advances with distance, not time: one full cycle every kCarveWavelengthMm down the run. A
	// faster skier carves the same shape, just sooner, as real skiers on one slope leave similar tracks
	const float phase = skier.carvePhase0 + 2.0f * pi<float>() * skier.sMm / kCarveWavelengthMm;
	const float offset = kCarveAmpMm * std::sin(phase);
	// cos where the offset has sin: the heading follows the offset's rate of change, which is the direction the
	// skier's center is actually moving. Largest (most sideways) where the offset crosses 0, back to straight down
	// the run where the offset peaks and the skier turns back
	const float heading = std::atan2(here.tangent.y, here.tangent.x) + radians(kCarveSwingDeg) * std::cos(phase);
	return { here.point + offset * here.normal, heading, offset };
}

float gradeSpeedMmS(Grade grade) {
	switch (grade) {
	case Grade::Green: return kSpeedGreenMmS;
	case Grade::Blue: return kSpeedBlueMmS;
	case Grade::Black: return kSpeedBlackMmS;
	}
	return kSpeedGreenMmS;	// Not reached: every grade is listed above
}

float skierAlpha(const Skier &skier) {
	const float fadeIn = glm::clamp(skier.ageSec / kSkierFadeInSec, 0.0f, 1.0f);
	const float arriveFade = glm::clamp((skier.run().lengthMm - skier.sMm) / kSkierArriveFadeMm, 0.0f, 1.0f);
	return fadeIn * arriveFade;
}

int matchRun(const ResortAnalysis &from, int runIdx, const ResortAnalysis &to) {
	const Run &old = from.runs[runIdx];
	const vec2 oldSummit(from.summits[old.summitIdx].xMm, from.summits[old.summitIdx].yMm);
	const vec2 oldBase = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(from.bases[old.baseId].centerIdx));
	int best = -1;
	float bestMm = kRunMatchMm;
	for (int r = 0; r < (int)to.runs.size(); r++) {
		const Run &run = to.runs[r];
		const float summitMm = distance(vec2(to.summits[run.summitIdx].xMm, to.summits[run.summitIdx].yMm), oldSummit);
		const float baseMm = distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(to.bases[run.baseId].centerIdx)), oldBase);
		const bool sameRun = run.slot == old.slot && summitMm <= kRunMatchMm && baseMm <= kBaseMatchRadiusMm &&
							 std::fabs(run.lengthMm / old.lengthMm - 1.0f) <= kRunMatchLenRatio;
		if (sameRun && summitMm <= bestMm) { best = r; bestMm = summitMm; }
	}
	return best;
}

void SkierSystem::onResultSwap(shared_ptr<const ResortAnalysis> result) {
	// What each current run continues as in the new result (-1: gone)
	vector<int> continuesAs(current ? current->runs.size() : 0, -1);
	if (current && result)
		for (int r = 0; r < (int)current->runs.size(); r++) continuesAs[r] = matchRun(*current, r, *result);

	for (size_t i = 0; i < skiers.size();) {
		Skier &skier = skiers[i];
		if (skier.result != current) {
			// Still on the result that was fading out: a second rebuild came before its fade ended. That result is
			// dropped now (the app drops its strips the same way), so its skiers go with it
			skiers.erase(skiers.begin() + i);
			fadedOut++;
			continue;
		}
		const int to = continuesAs[skier.runIdx];
		if (to >= 0) {
			// The same run in the new result: carry on from the same place. Scaled by the length ratio, so a skier
			// halfway down stays halfway down even if the run got a little longer or shorter
			skier.sMm *= result->runs[to].lengthMm / skier.run().lengthMm;
			skier.result = result;
			skier.runIdx = to;
		}
		// Otherwise it stays on its run in the old result, and fades out with it
		i++;
	}

	// Runs carried over keep their spawn timers, so their rhythm doesn't restart; every other new run is brand new
	const int n = result ? (int)result->runs.size() : 0;
	vector<float> timers(n, 0.0f);
	vector<bool> isNew(n, true);
	for (size_t r = 0; r < continuesAs.size(); r++)
		if (continuesAs[r] >= 0) {
			timers[continuesAs[r]] = spawnTimers[r];
			isNew[continuesAs[r]] = false;
		}
	previous = current;		// Fading out now; any older result is let go here (the last skiers on it were removed above)
	current = std::move(result);
	spawnTimers = std::move(timers);
	runIsNew = std::move(isNew);
	for (int r = 0; r < n; r++)
		if (runIsNew[r]) {
			// Each new run's first spawn after a random wait, like every later one: started at the same moment, the
			// runs would otherwise all spawn at once
			spawnTimers[r] = nextSpawnWait();
			seed(r);
		}
}

void SkierSystem::update(float dtSec, float runFade) {
	fade = glm::clamp(runFade, 0.0f, 1.0f);
	// Elapsed time, not frames: a skier covers speedMmS * dt each frame, so a second of frames at 30 fps or at 144 fps
	// adds up to the same distance. Clamped, so a hitch slows skiers for that frame instead of teleporting them
	const float dt = glm::clamp(dtSec, 0.0f, kMaxDtSec);
	for (Skier &skier : skiers) {
		skier.sMm += skier.speedMmS * dt;
		skier.ageSec += dt;
	}

	// Skiers that reached the bottom. Checked right after moving, so no skier is ever left past the end of its run
	for (size_t i = 0; i < skiers.size();) {
		if (skiers[i].sMm >= skiers[i].run().lengthMm) onReachBase(i);	// Removes skiers[i]: the next one moves into i
		else i++;
	}

	// The cross-fade is over: the vanished runs are gone from the sand, and so are the skiers still on them
	if (previous && fade >= 1.0f) {
		for (size_t i = 0; i < skiers.size();) {
			if (skiers[i].result == previous) {
				skiers.erase(skiers.begin() + i);
				fadedOut++;
			} else {
				i++;
			}
		}
		previous.reset();
	}

	// New skiers at the top of each current run
	for (int r = 0; r < (int)spawnTimers.size(); r++) {
		spawnTimers[r] -= dt;
		if (spawnTimers[r] > 0.0f) continue;
		// A full run (or resort) skips this spawn rather than saving it up: once skiers leave, spawning picks up at
		// the usual pace instead of releasing a burst
		if (countOnRun(r) < kMaxSkiersPerRun && (int)skiers.size() < kMaxSkiers) spawn(r, 0.0f);
		spawnTimers[r] = nextSpawnWait();
	}
}

float SkierSystem::alphaOf(const Skier &skier) const {
	float runAlpha = 1.0f;
	if (skier.result == current && runIsNew[skier.runIdx]) runAlpha = fade;	// A brand-new run fading in
	else if (skier.result == previous) runAlpha = 1.0f - fade;				// A vanished run fading out
	return skierAlpha(skier) * runAlpha;
}

void SkierSystem::add(const Skier &skier) {
	skiers.push_back(skier);
	added++;
}

int SkierSystem::countOnRun(int runIdx) const {
	int n = 0;
	for (const Skier &skier : skiers) n += skier.result == current && skier.runIdx == runIdx;
	return n;
}

void SkierSystem::onReachBase(size_t i) {
	skiers.erase(skiers.begin() + i);
	reachedBase++;
}

void SkierSystem::spawn(int runIdx, float sMm) {
	uniform_real_distribution<float> jitter(-kSpeedJitter, kSpeedJitter), phase(0.0f, 2.0f * pi<float>());
	uniform_int_distribution<int> sprite(0, kSkierSpriteCount - 1);
	const float speed = gradeSpeedMmS(current->runs[runIdx].grade) * (1.0f + jitter(rng));
	add(Skier{ current, runIdx, sMm, speed, phase(rng), 0.0f, sprite(rng) });
}

void SkierSystem::seed(int runIdx) {
	const float stretch = current->runs[runIdx].lengthMm / kSeedSkiersPerRun;
	uniform_real_distribution<float> withinMiddleHalf(0.25f * stretch, 0.75f * stretch);
	for (int k = 0; k < kSeedSkiersPerRun; k++)
		if ((int)skiers.size() < kMaxSkiers) spawn(runIdx, k * stretch + withinMiddleHalf(rng));	// Seeds obey the resort cap too
}

float SkierSystem::nextSpawnWait() {
	uniform_real_distribution<float> jitter(-kSpawnJitter, kSpawnJitter);
	return kSpawnIntervalSec * (1.0f + jitter(rng));
}
