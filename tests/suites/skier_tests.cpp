// Phase 6, skiers: sampling a run, and (later steps) skier motion, spawning and rebuilds.

#include "suites/suites.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/runs.hpp"
#include "render/sprite_sheet.hpp"
#include "sim/skiers.hpp"
#include <stb_image.h>
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;
using namespace glm;

// Direction of a vector in degrees, 0 = +x, counterclockwise (the start slots' convention)
static float angleDeg(vec2 v) { return degrees(atan2(v.y, v.x)); }

// A straight run from a to b, made the way smoothRun makes real ones (resampleEvenly), so its points have the same
// spacing: kResampleMm apart, then a shorter last gap
static Run straightRun(vec2 a, vec2 b) {
	Run run{};
	resampleEvenly({ a, b }, kResampleMm, run.pts, run.s);
	run.lengthMm = run.s.back();
	return run;
}

// The checks every sample must pass, on any run: unit tangent, unit normal, normal perpendicular to the tangent and
// on its left (counterclockwise from it: the 2D cross product tangent x normal is +1)
static bool wellFormed(const RunSample &p) {
	const float crossTN = p.tangent.x * p.normal.y - p.tangent.y * p.normal.x;
	return fabs(length(p.tangent) - 1.0f) < 1e-4f && fabs(length(p.normal) - 1.0f) < 1e-4f &&
		   fabs(dot(p.tangent, p.normal)) < 1e-4f && fabs(crossTN - 1.0f) < 1e-4f;
}

// Step 1, on a straight line: where every sample must land is known exactly (start + s along the direction)
static void testSampleStraight() {
	printf("=== sample: straight run ===\n");
	// 30 degrees, 101 mm long: 50 full 2 mm gaps and a last one of 1 mm, so the short last segment gets tested too
	const vec2 a(200.0f, 150.0f), dir(cos(radians(30.0f)), sin(radians(30.0f)));
	const float len = 101.0f;
	const Run run = straightRun(a, a + len * dir);
	printf("  %zu points, length %.2f mm, last gap %.2f mm\n", run.pts.size(), run.lengthMm,
		   run.s.back() - run.s[run.s.size() - 2]);

	bool pointsOk = true, tangentOk = true, formOk = true;
	float worstMm = 0.0f;
	// Every 0.1 mm, on points, between them, and inside the short last segment
	for (int step = 0; step <= 1010; step++) {
		const float s = 0.1f * step;
		const RunSample p = sampleRun(run, s);
		const float off = distance(p.point, a + s * dir);
		worstMm = std::max(worstMm, off);
		pointsOk = pointsOk && off < 1e-3f;
		tangentOk = tangentOk && distance(p.tangent, dir) < 1e-4f;
		formOk = formOk && wellFormed(p);
	}
	printf("  farthest any sample landed from where it should: %.6f mm\n", worstMm);
	check(pointsOk, "every sample (each 0.1 mm) lands at start + s along the run, within 0.001 mm");
	check(tangentOk, "the tangent is the run's direction (30 deg) everywhere");
	check(formOk, "tangent and normal are unit length, perpendicular, and the normal is on the left");

	const RunSample east = sampleRun(straightRun(vec2(100.0f, 100.0f), vec2(200.0f, 100.0f)), 50.0f);
	printf("  a run heading east (+x): tangent (%.0f, %.0f), normal (%.0f, %.0f)\n", east.tangent.x + 0.0f,
		   east.tangent.y + 0.0f, east.normal.x + 0.0f, east.normal.y + 0.0f);	// + 0: print -0 as 0
	check(distance(east.normal, vec2(0.0f, 1.0f)) < 1e-5f, "heading east, the normal points up the projection (+y): the skier's left");

	const RunSample before = sampleRun(run, -10.0f), after = sampleRun(run, len + 50.0f);
	check(distance(before.point, run.pts.front()) < 1e-5f, "s below 0 clamps to the start");
	check(distance(after.point, run.pts.back()) < 1e-5f, "s past lengthMm clamps to the end");
}

// Step 1, on the real runs Phase 5 builds on a terrain
static void testSampleReal(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		printf("unknown terrain '%s'\n", name.c_str());
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	printf("=== sample: %s ===  %zu run(s)\n", name.c_str(), result->runs.size());
	if (name == "cone") check(result->runs.size() == 3, "cone: Phase 5 gives it 3 runs to sample");
	printf("  run  slot  points  length mm  last gap  heading at start / middle / end (deg)\n");

	bool endsOk = true, onPointsOk = true, formOk = true, smoothOk = true;
	for (size_t r = 0; r < result->runs.size(); r++) {
		const Run &run = result->runs[r];
		const RunSample start = sampleRun(run, 0.0f), mid = sampleRun(run, 0.5f * run.lengthMm),
						end = sampleRun(run, run.lengthMm);
		printf("  %3zu  %4d  %6zu  %9.1f  %8.2f  %6.0f / %6.0f / %6.0f\n", r, run.slot, run.pts.size(), run.lengthMm,
			   run.s.back() - run.s[run.s.size() - 2], angleDeg(start.tangent), angleDeg(mid.tangent),
			   angleDeg(end.tangent));
		endsOk = endsOk && distance(start.point, run.pts.front()) < 1e-4f && distance(end.point, run.pts.back()) < 1e-4f;
		// At each point's own arc length, the sample is that point: the one-division lookup found the right segment
		for (size_t k = 0; k < run.pts.size(); k++) onPointsOk = onPointsOk && distance(sampleRun(run, run.s[k]).point, run.pts[k]) < 1e-3f;
		// Every 0.25 mm: well formed, and never farther from the last sample than the 0.25 mm walked (a wrong
		// segment would jump)
		vec2 prev = start.point;
		for (float s = 0.0f; s <= run.lengthMm; s += 0.25f) {
			const RunSample p = sampleRun(run, s);
			formOk = formOk && wellFormed(p);
			smoothOk = smoothOk && distance(p.point, prev) <= 0.25f + 1e-3f;
			prev = p.point;
		}
	}
	check(endsOk, "s = 0 gives each run's first point, s = lengthMm its last");
	check(onPointsOk, "at each point's arc length, the sample is that point");
	check(formOk, "every 0.25 mm: unit tangent, unit normal, perpendicular, normal on the left");
	check(smoothOk, "every 0.25 mm: the sample moves at most 0.25 mm (no jumps between segments)");
}

void testSampleRun(const string &name) {
	testSampleStraight();
	testSampleReal(name);
}

// ---- Step 2: skier state and motion -----------------------------------------------------------------

// A result holding just these runs, for skiers to point at (a skier reaches its run through its result)
static shared_ptr<const ResortAnalysis> resultWith(vector<Run> runs) {
	auto r = make_shared<ResortAnalysis>();
	r->runs = std::move(runs);
	return r;
}

// A skier at the start of run runIdx, with this speed and carve phase (the rest zero)
static Skier skierOn(shared_ptr<const ResortAnalysis> result, int runIdx, float speedMmS, float phase0) {
	return Skier{ std::move(result), runIdx, 0.0f, speedMmS, phase0, 0.0f, 0 };
}

// Distance from p to the nearest point of the run's center line (any segment, not just the one at the skier's s):
// measured from the geometry alone, so it checks skierPose's offset without repeating how skierPose computes it
static float distToCenterLine(const Run &run, vec2 p) {
	float best = 1e9f;
	for (size_t k = 0; k + 1 < run.pts.size(); k++) {
		const vec2 a = run.pts[k], ab = run.pts[k + 1] - a;
		const float t = glm::clamp(dot(p - a, ab) / dot(ab, ab), 0.0f, 1.0f);
		best = std::min(best, distance(p, a + t * ab));
	}
	return best;
}

// Simulate one skier for totalSec seconds with frame times from nextDt, then return how far it got
template <typename NextDt>
static float distanceAfter(shared_ptr<const ResortAnalysis> result, float totalSec, NextDt nextDt) {
	SkierSystem sys;
	sys.add(skierOn(std::move(result), 0, 30.0f, 0.0f));
	double elapsed = 0.0;
	while (elapsed < totalSec - 1e-9) {
		const float dt = (float)std::min<double>(nextDt(), totalSec - elapsed);	// The last frame ends exactly at totalSec
		sys.update(dt);
		elapsed += dt;
	}
	return sys.all()[0].sMm;
}

static void testMotionFrameRate() {
	printf("=== motion: frame-rate independence ===\n");
	// A straight run longer than 10 s of skiing, so nothing about the run's end gets in the way
	const auto result = resultWith({ straightRun(vec2(50.0f, 300.0f), vec2(700.0f, 300.0f)) });
	const float at30 = distanceAfter(result, 10.0f, [] { return 1.0 / 30.0; });
	const float at144 = distanceAfter(result, 10.0f, [] { return 1.0 / 144.0; });
	mt19937 rng(334);
	uniform_real_distribution<double> jitter(1.0 / 200.0, 1.0 / 20.0);	// 5 to 50 ms: uneven, but never past kMaxDtSec
	const float atRandom = distanceAfter(result, 10.0f, [&] { return jitter(rng); });
	printf("  10 s at 30 mm/s:  30 fps %.4f mm, 144 fps %.4f mm, random frame times %.4f mm (expected 300)\n", at30,
		   at144, atRandom);
	check(fabs(at30 - at144) < 0.1f && fabs(at30 - atRandom) < 0.1f && fabs(at144 - atRandom) < 0.1f,
		  "30 fps, 144 fps and random frame times all end within 0.1 mm of each other");
	check(fabs(at30 - 300.0f) < 0.1f, "and that distance is speed x time: 300 mm");

	// One 1 s frame (a hitch) only moves the skier kMaxDtSec worth
	SkierSystem sys;
	sys.add(skierOn(result, 0, 30.0f, 0.0f));
	sys.update(1.0f);
	printf("  one 1 s hitch: moved %.2f mm, aged %.2f s\n", sys.all()[0].sMm, sys.all()[0].ageSec);
	check(fabs(sys.all()[0].sMm - 30.0f * kMaxDtSec) < 1e-4f && fabs(sys.all()[0].ageSec - kMaxDtSec) < 1e-6f,
		  "a 1 s frame is cut to kMaxDtSec (0.1 s): 3 mm, not 30");
}

static void testMotionCarve() {
	vector<float> h;
	synth::byName("cone", h);
	const auto result = buildResortAnalysis(h, 0, nullptr);
	printf("=== motion: carving on the cone's %zu runs ===\n", result->runs.size());
	if (result->runs.empty()) { check(false, "cone has runs to carve on"); return; }

	// Every run, a few start phases, at 60 fps from top to bottom: how far the center ever gets from the center line
	float widest = 0.0f;
	for (int r = 0; r < (int)result->runs.size(); r++)
		for (float phase0 : { 0.0f, 1.0f, 2.5f, 4.0f }) {
			SkierSystem sys;
			sys.add(skierOn(result, r, 45.0f, phase0));
			while (sys.all()[0].sMm <= result->runs[r].lengthMm) {
				widest = std::max(widest, distToCenterLine(result->runs[r], skierPose(sys.all()[0]).posMm));
				sys.update(1.0f / 60.0f);
			}
		}
	printf("  farthest any skier's center got from its run's center line: %.3f mm (kCarveAmpMm %.1f)\n", widest, kCarveAmpMm);
	check(widest <= kCarveAmpMm + 1e-3f, "a skier's center never gets farther than kCarveAmpMm from the center line");
	check(widest >= 0.9f * kCarveAmpMm, "and it does swing out nearly that far (the carve is really there)");

	// Two skiers on one run, start phases 2 radians apart, compared at the same distances down the run
	const Run &run = result->runs[0];
	SkierSystem two;
	two.add(skierOn(result, 0, 30.0f, 0.0f));
	two.add(skierOn(result, 0, 30.0f, 2.0f));
	float apart = 0.0f;
	while (two.all()[0].sMm <= run.lengthMm) {
		apart = std::max(apart, distance(skierPose(two.all()[0]).posMm, skierPose(two.all()[1]).posMm));
		two.update(1.0f / 60.0f);
	}
	printf("  two skiers on run 0, start phases 0 and 2 rad: up to %.1f mm apart at the same distance down the run\n", apart);
	check(apart > kCarveAmpMm, "different start phases give visibly different wiggles (more than kCarveAmpMm apart)");

	// The trace: one skier through one full carve (60 mm), a line every 3 mm (30 mm/s, 0.1 s frames: kMaxDtSec, the
	// longest frame update takes whole)
	printf("  trace, run 0, phase 0: one full carve is %.0f mm\n", kCarveWavelengthMm);
	printf("     s mm  offset mm  swing deg  heading deg   (swing = heading - run direction; + = toward the run's left)\n");
	SkierSystem one;
	one.add(skierOn(result, 0, 30.0f, 0.0f));
	auto zeroed = [](float v) { return fabs(v) < 0.005f ? 0.0f : v; };	// Print rounding noise like -0.0 as 0
	for (int line = 0; line <= 20; line++) {
		const Skier &k = one.all()[0];
		const SkierPose pose = skierPose(k);
		const RunSample here = sampleRun(k.run(), k.sMm);
		float swing = degrees(pose.headingRad - atan2(here.tangent.y, here.tangent.x));
		swing = swing > 180.0f ? swing - 360.0f : swing < -180.0f ? swing + 360.0f : swing;	// Into -180..180
		printf("  %7.1f  %+9.2f  %+9.1f  %+11.1f   %s\n", k.sMm, zeroed(pose.offsetMm), zeroed(swing),
			   zeroed(degrees(pose.headingRad)), string(int(round(pose.offsetMm + kCarveAmpMm)) * 2, ' ').append("o").c_str());
		one.update(0.1f);
	}
}

void testMotion() {
	testMotionFrameRate();
	testMotionCarve();
}

// ---- Step 3: spawning and removal -------------------------------------------------------------------

// The cone's result, which every Step 3 check on real runs uses
static shared_ptr<const ResortAnalysis> coneResult() {
	vector<float> h;
	synth::byName("cone", h);
	return buildResortAnalysis(h, 0, nullptr);
}

// n straight green runs, side by side, each 650 mm long: about 22 s of skiing, so one run wants ~5 skiers at once
// and fills up past kMaxSkiersPerRun
static shared_ptr<const ResortAnalysis> longRuns(int n) {
	vector<Run> runs;
	for (int k = 0; k < n; k++) runs.push_back(straightRun(vec2(50.0f, 40.0f + 60.0f * k), vec2(700.0f, 40.0f + 60.0f * k)));
	return resultWith(runs);
}

static void testSpawnSeeding() {
	const auto cone = coneResult();
	printf("=== spawn: seeding the cone's %zu new runs ===\n", cone->runs.size());
	SkierSystem sys;
	sys.onResultSwap(cone);
	printf("  run  grade  length mm  seeded at (mm)       speeds (mm/s)\n");
	bool perRunOk = true, spacedOk = true, speedOk = true, spriteOk = true, fadeOk = true;
	for (int r = 0; r < (int)cone->runs.size(); r++) {
		const Run &run = cone->runs[r];
		vector<float> at, speeds;
		for (const Skier &k : sys.all())
			if (k.runIdx == r) {
				at.push_back(k.sMm);
				speeds.push_back(k.speedMmS);
				const float base = gradeSpeedMmS(run.grade);
				speedOk = speedOk && k.speedMmS >= base * (1.0f - kSpeedJitter) && k.speedMmS <= base * (1.0f + kSpeedJitter);
				spriteOk = spriteOk && k.spriteIdx >= 0 && k.spriteIdx < kSkierSpriteCount;
				fadeOk = fadeOk && skierAlpha(k) == 0.0f;
			}
		sort(at.begin(), at.end());
		perRunOk = perRunOk && (int)at.size() == kSeedSkiersPerRun;
		const float quarter = 0.25f * run.lengthMm / kSeedSkiersPerRun;	// A quarter of each seed's stretch
		for (size_t i = 0; i < at.size(); i++) {
			spacedOk = spacedOk && at[i] >= quarter && at[i] <= run.lengthMm - quarter;	// Clear of the top and base
			if (i > 0) spacedOk = spacedOk && at[i] - at[i - 1] >= 2.0f * quarter;		// Clear of each other
		}
		static const char *GRADE[3] = { "green", "blue", "black" };
		printf("  %3d  %-5s  %9.0f  %-19s  %s\n", r, GRADE[int(run.grade)], run.lengthMm,
			   (to_string(int(at[0])) + ", " + to_string(int(at[1]))).c_str(),
			   (to_string(int(speeds[0])) + ", " + to_string(int(speeds[1]))).c_str());
	}
	check(perRunOk, "each brand-new run gets kSeedSkiersPerRun (2) skiers at once");
	check(spacedOk, "seeds are spaced apart: half a stretch from each other, a quarter from the top and the base");
	check(speedOk, "each skier's speed is its grade's speed within +-kSpeedJitter (15%)");
	check(spriteOk, "each skier has a character 0 .. kSkierSpriteCount - 1");
	check(fadeOk, "seeds start invisible (age 0) and fade in");
}

static void testSpawnAlpha() {
	printf("=== spawn: fade in and arrival fade ===\n");
	const auto result = resultWith({ straightRun(vec2(100.0f, 100.0f), vec2(400.0f, 100.0f)) });	// 300 mm
	auto alphaAt = [&](float ageSec, float sMm) { return skierAlpha(Skier{ result, 0, sMm, 30.0f, 0.0f, ageSec, 0 }); };
	printf("  age 0 / 0.15 / 0.3 / 2 s, mid-run:   %.2f / %.2f / %.2f / %.2f\n", alphaAt(0, 150), alphaAt(0.15f, 150),
		   alphaAt(0.3f, 150), alphaAt(2, 150));
	printf("  15 / 7.5 / 0 mm before the base:      %.2f / %.2f / %.2f\n", alphaAt(2, 285), alphaAt(2, 292.5f), alphaAt(2, 300));
	check(alphaAt(0, 150) == 0.0f && fabs(alphaAt(0.15f, 150) - 0.5f) < 1e-5f && alphaAt(0.3f, 150) == 1.0f,
		  "fades in from 0 to 1 over kSkierFadeInSec (0.3 s): halfway at 0.15 s");
	check(alphaAt(2, 285) == 1.0f && fabs(alphaAt(2, 292.5f) - 0.5f) < 1e-4f && alphaAt(2, 300) == 0.0f,
		  "fades out over the last kSkierArriveFadeMm (15 mm): half at 7.5 mm, gone at the base");
	check(fabs(alphaAt(0.15f, 292.5f) - 0.25f) < 1e-4f, "the two multiply: half faded in and half arrived is 0.25");
}

// 60 s at 60 fps on these runs. Prints the skier count each second and returns the largest counts seen; checks
// every frame that no skier is past the end of its run and that every removal was onReachBase.
struct SpawnRun { int maxTotal = 0, maxPerRun = 0; vector<int> perSecond; vector<vector<float>> spawnTimes; };
static SpawnRun simulate60(shared_ptr<const ResortAnalysis> result, bool &pastEndOk, bool &removalsOk) {
	SpawnRun out;
	out.spawnTimes.resize(result->runs.size());
	SkierSystem sys;
	sys.onResultSwap(result);
	pastEndOk = removalsOk = true;
	for (int frame = 1; frame <= 60 * 60; frame++) {
		const int before = sys.addedCount();
		sys.update(1.0f / 60.0f);
		for (int k = before; k < sys.addedCount(); k++)	// New skiers go on the end of the list
			out.spawnTimes[sys.all()[sys.all().size() - (sys.addedCount() - k)].runIdx].push_back(frame / 60.0f);
		for (const Skier &k : sys.all()) pastEndOk = pastEndOk && k.sMm < k.run().lengthMm;
		removalsOk = removalsOk && sys.addedCount() - sys.reachedBaseCount() == (int)sys.all().size();
		out.maxTotal = std::max(out.maxTotal, (int)sys.all().size());
		for (int r = 0; r < (int)result->runs.size(); r++) out.maxPerRun = std::max(out.maxPerRun, sys.countOnRun(r));
		if (frame % 60 == 0) out.perSecond.push_back((int)sys.all().size());
	}
	printf("  skiers each second (+ = 10 or more): ");
	for (int n : out.perSecond) printf("%c", n < 10 ? char('0' + n) : '+');
	printf("\n  %d added, %d reached the base, %zu still skiing; most at once %d (on one run %d)\n", sys.addedCount(),
		   sys.reachedBaseCount(), sys.all().size(), out.maxTotal, out.maxPerRun);
	return out;
}

static void testSpawnCone() {
	const auto cone = coneResult();
	printf("=== spawn: 60 s on the cone's %zu runs ===\n", cone->runs.size());
	bool pastEndOk, removalsOk;
	const SpawnRun sim = simulate60(cone, pastEndOk, removalsOk);
	check(pastEndOk, "every frame: no skier is at or past the end of its run");
	check(removalsOk, "every frame: skiers added - skiers removed by onReachBase = skiers on the sand (no other removal)");
	check(sim.maxPerRun <= kMaxSkiersPerRun && sim.maxTotal <= kMaxSkiers, "under the caps: 4 per run, 24 in all");

	// Settled: the second 20 s and the last 20 s average about the same (no build-up), and never empty
	auto mean = [&](int from, int to) { float s = 0; for (int k = from; k < to; k++) s += sim.perSecond[k]; return s / (to - from); };
	const int fewest = *min_element(sim.perSecond.begin() + 10, sim.perSecond.end());
	printf("  average skiers 20-40 s: %.1f, 40-60 s: %.1f; fewest after 10 s: %d\n", mean(20, 40), mean(40, 60), fewest);
	check(fabs(mean(20, 40) - mean(40, 60)) < 1.5f && fewest >= 1, "the count settles: steady from 20 s on, never empty");

	// Spawn timing: every wait between spawns on a run is kSpawnIntervalSec +-40% (2.4 to 5.6 s), and they vary
	float shortest = 1e9f, longest = 0.0f;
	for (const vector<float> &times : sim.spawnTimes) {
		printf("  spawn waits on one run (s):");
		for (size_t k = 1; k < times.size(); k++) {
			const float wait = times[k] - times[k - 1];
			shortest = std::min(shortest, wait);
			longest = std::max(longest, wait);
			printf(" %.1f", wait);
		}
		printf("\n");
	}
	check(shortest >= kSpawnIntervalSec * (1 - kSpawnJitter) - 0.02f && longest <= kSpawnIntervalSec * (1 + kSpawnJitter) + 0.02f,
		  "every wait between spawns is within kSpawnIntervalSec +-40% (none skipped: no run filled up)");
	check(longest - shortest > 1.0f, "the waits vary (more than 1 s between the shortest and longest)");
}

static void testSpawnCaps() {
	printf("=== spawn: caps ===\n");
	bool pastEndOk, removalsOk;
	printf("  one long green run (wants ~5 skiers at once):\n");
	const SpawnRun one = simulate60(longRuns(1), pastEndOk, removalsOk);
	check(one.maxPerRun == kMaxSkiersPerRun, "one long run fills to kMaxSkiersPerRun (4) and no further");
	printf("  eight long green runs (would want 32 at 4 each):\n");
	const SpawnRun eight = simulate60(longRuns(8), pastEndOk, removalsOk);
	check(eight.maxTotal == kMaxSkiers && eight.maxPerRun <= kMaxSkiersPerRun,
		  "eight long runs fill the resort to kMaxSkiers (24) and no further");
	check(pastEndOk && removalsOk, "with the caps hit: still no skier past its end, still every removal onReachBase");
}

void testSpawn() {
	testSpawnSeeding();
	testSpawnAlpha();
	testSpawnCone();
	testSpawnCaps();
}

// ---- Step 4: rebuilds -------------------------------------------------------------------------------

// Heights of a named terrain, and the result Phase 5 builds on them (prev: the result before, for the hysteresis)
static shared_ptr<const ResortAnalysis> resultOf(const string &name, int version, shared_ptr<const ResortAnalysis> prev) {
	vector<float> h;
	synth::byName(name, h);
	return buildResortAnalysis(h, version, std::move(prev));
}

// The runs' cross-fade as the app runs it: 0 at a swap, rising to 1 over kRunFadeSec. Here it only drives the test;
// the rule being tested is how SkierSystem uses it.
struct FadeClock {
	float sinceSwap = 1e9f;
	void swapped() { sinceSwap = 0.0f; }
	float f() const { return std::min(sinceSwap / kRunFadeSec, 1.0f); }
};

// Run the skiers for sec seconds at 60 fps, the fade clock with them
static void runFor(SkierSystem &sys, FadeClock &clock, float sec) {
	for (int k = 0; k < int(round(sec * 60.0f)); k++) {
		clock.sinceSwap += 1.0f / 60.0f;
		sys.update(1.0f / 60.0f, clock.f());
	}
}

// Every frame's bookkeeping must add up: each skier that ever appeared is either still on the sand, or was removed
// at its base, or with its vanished run
static bool accountedFor(const SkierSystem &sys) {
	return sys.addedCount() - sys.reachedBaseCount() - sys.fadedOutCount() == (int)sys.all().size();
}

static int countOn(const SkierSystem &sys, const ResortAnalysis *r) {
	int n = 0;
	for (const Skier &k : sys.all()) n += k.result.get() == r;
	return n;
}

static void testMatchRules() {
	printf("=== rebuild: matchRun rules (hand-made results) ===\n");
	// One summit, two bases, one run from slot 2 to base 0, 200 mm long
	auto make = [](vec2 summit, vec2 base0, vec2 base1, int slot, float lengthMm, int baseId) {
		auto r = make_shared<ResortAnalysis>();
		r->summits.push_back(Summit{ cellAtMM(summit.x, summit.y), summit.x, summit.y, 200.0f, 90.0f });
		r->bases.push_back(Base{ cellAtMM(base0.x, base0.y), 1.0f, {} });
		r->bases.push_back(Base{ cellAtMM(base1.x, base1.y), 1.0f, {} });
		Run run = straightRun(summit, summit + vec2(lengthMm, 0.0f));
		run.summitIdx = 0;
		run.slot = slot;
		run.baseId = baseId;
		r->runs.push_back(run);
		return r;
	};
	const vec2 S(300.0f, 300.0f), B0(500.0f, 300.0f), B1(150.0f, 100.0f);
	const auto old = make(S, B0, B1, 2, 200.0f, 0);
	struct Case { const char *what; shared_ptr<ResortAnalysis> to; bool same; };
	const vector<Case> cases = {
		{ "identical", make(S, B0, B1, 2, 200.0f, 0), true },
		{ "summit 15 mm away", make(S + vec2(15.0f, 0.0f), B0, B1, 2, 200.0f, 0), true },
		{ "summit 25 mm away", make(S + vec2(25.0f, 0.0f), B0, B1, 2, 200.0f, 0), false },
		{ "another slot (3)", make(S, B0, B1, 3, 200.0f, 0), false },
		{ "base 50 mm away", make(S, B0 + vec2(0.0f, 50.0f), B1, 2, 200.0f, 0), true },
		{ "base 80 mm away", make(S, B0 + vec2(0.0f, 80.0f), B1, 2, 200.0f, 0), false },
		{ "the other base", make(S, B0, B1, 2, 200.0f, 1), false },
		{ "same base, numbered 1 now", make(S, B1, B0, 2, 200.0f, 1), true },
		{ "8% longer", make(S, B0, B1, 2, 216.0f, 0), true },
		{ "15% longer", make(S, B0, B1, 2, 230.0f, 0), false },
		{ "8% shorter", make(S, B0, B1, 2, 184.0f, 0), true },
	};
	bool allOk = true;
	for (const Case &c : cases) {
		const bool same = matchRun(*old, 0, *c.to) == 0;
		printf("  %-28s %-14s %s\n", c.what, same ? "same run" : "a different run", same == c.same ? "" : "<- WRONG");
		allOk = allOk && same == c.same;
	}
	check(allOk, "same slot, summit within 20 mm, base within 60 mm (by place, not number), length within 10%");
}

static void testRebuildUnchanged() {
	printf("=== rebuild: identical sand (cone, rebuilt) ===\n");
	SkierSystem sys;
	FadeClock clock;
	auto a = resultOf("cone", 0, nullptr);
	sys.onResultSwap(a);
	clock.swapped();
	runFor(sys, clock, 5.0f);

	vector<vec2> posBefore;
	vector<float> alphaBefore;
	for (const Skier &k : sys.all()) { posBefore.push_back(skierPose(k).posMm); alphaBefore.push_back(sys.alphaOf(k)); }
	const int countBefore = (int)sys.all().size();

	auto b = resultOf("cone", 1, a);	// The same heights again: what a rebuild of untouched sand gives
	sys.onResultSwap(b);
	clock.swapped();
	sys.update(0.0f, clock.f());	// Start of the fade (f = 0), nothing moved yet

	float moved = 0.0f, alphaChange = 0.0f;
	for (size_t i = 0; i < sys.all().size() && i < posBefore.size(); i++) {
		moved = std::max(moved, distance(skierPose(sys.all()[i]).posMm, posBefore[i]));
		alphaChange = std::max(alphaChange, fabs(sys.alphaOf(sys.all()[i]) - alphaBefore[i]));
	}
	printf("  %d skiers before, %zu after; on the new result: %d; farthest any moved: %.4f mm; largest alpha change %.4f\n",
		   countBefore, sys.all().size(), countOn(sys, b.get()), moved, alphaChange);
	check((int)sys.all().size() == countBefore && countOn(sys, b.get()) == countBefore,
		  "every skier is carried over onto the new result, and none are seeded (no run is new)");
	check(moved < 1.0f, "no skier moves more than 1 mm at the swap");
	check(alphaChange < 1e-6f, "no skier blinks: its alpha is the same right after the swap, at the fade's start");
	runFor(sys, clock, 2.0f);
	check(sys.fadedOutCount() == 0 && accountedFor(sys), "through the whole fade, no skier is removed with its run");
}

static void testRebuildChanged() {
	printf("=== rebuild: a changed pile (cone -> cliffcone, the cone cut by a cliff) ===\n");
	SkierSystem sys;
	FadeClock clock;
	auto a = resultOf("cone", 0, nullptr);
	sys.onResultSwap(a);
	clock.swapped();
	runFor(sys, clock, 5.0f);
	const weak_ptr<const ResortAnalysis> aWatch = a;

	auto b = resultOf("cliffcone", 1, a);
	printf("  old run  slot  base  ->  new run\n");
	for (int r = 0; r < (int)a->runs.size(); r++) {
		const int to = matchRun(*a, r, *b);
		printf("  %7d  %4d  %4d  ->  %s\n", r, a->runs[r].slot, a->runs[r].baseId,
			   to < 0 ? "gone" : ("run " + to_string(to) + " (slot " + to_string(b->runs[to].slot) + ", base " +
								  to_string(b->runs[to].baseId) + ")").c_str());
	}
	vector<bool> bRunIsNew(b->runs.size(), true);
	for (int r = 0; r < (int)a->runs.size(); r++) if (matchRun(*a, r, *b) >= 0) bRunIsNew[matchRun(*a, r, *b)] = false;

	sys.onResultSwap(b);
	clock.swapped();
	sys.update(0.0f, clock.f());
	const int leftBehind = countOn(sys, a.get());
	int seededOnNew = 0, newRuns = 0;
	for (int r = 0; r < (int)b->runs.size(); r++) {
		newRuns += bRunIsNew[r];
		if (bRunIsNew[r]) seededOnNew += sys.countOnRun(r);
	}
	printf("  after the swap: %d skier(s) left on vanished runs, %d carried over, %d seeded on %d new run(s)\n",
		   leftBehind, countOn(sys, b.get()) - seededOnNew, seededOnNew, newRuns);
	check(leftBehind > 0, "skiers on the vanished run stay on it (in the old result)");
	check(newRuns > 0 && seededOnNew == kSeedSkiersPerRun * newRuns, "each new run gets kSeedSkiersPerRun seeded skiers");

	// Halfway through the fade: the vanished run's skiers at half, the new run's at half of their own alpha
	runFor(sys, clock, 0.5f);
	bool oldHalf = true, newHalf = true, carriedFull = true;
	for (const Skier &k : sys.all()) {
		if (k.result == a) oldHalf = oldHalf && fabs(sys.alphaOf(k) - skierAlpha(k) * (1.0f - clock.f())) < 1e-5f;
		else if (bRunIsNew[k.runIdx]) newHalf = newHalf && fabs(sys.alphaOf(k) - skierAlpha(k) * clock.f()) < 1e-5f;
		else carriedFull = carriedFull && sys.alphaOf(k) == skierAlpha(k);
	}
	printf("  at f = %.2f: %d skier(s) still on the vanished run\n", clock.f(), countOn(sys, a.get()));
	check(oldHalf, "mid-fade, a vanished run's skiers are faded by its strip's fade, (1 - f)");
	check(newHalf, "mid-fade, a new run's seeded skiers fade in with it, f");
	check(carriedFull, "mid-fade, carried-over skiers are untouched by the fade");

	runFor(sys, clock, kRunFadeSec);	// Past the end of the fade
	a.reset();						// The test lets go of the old result: only skiers could still be holding it
	printf("  after the fade: %d removed with their run, %zu skiing, old result %s\n", sys.fadedOutCount(),
		   sys.all().size(), aWatch.expired() ? "released" : "STILL HELD");
	check(aWatch.expired(), "after kRunFadeSec the vanished run's skiers are gone, and nothing holds the old result");
	check(sys.fadedOutCount() > 0 && accountedFor(sys), "every skier is accounted for: on the sand, at a base, or faded out");
}

static void testRebuildTwice() {
	printf("=== rebuild: two rebuilds in a row (cone -> cliffcone -> steepgentle, 0.5 s apart) ===\n");
	SkierSystem sys;
	FadeClock clock;
	auto a = resultOf("cone", 0, nullptr);
	sys.onResultSwap(a);
	clock.swapped();
	runFor(sys, clock, 5.0f);
	auto b = resultOf("cliffcone", 1, a);
	sys.onResultSwap(b);
	clock.swapped();
	runFor(sys, clock, 0.5f);
	const int onABefore = countOn(sys, a.get());
	const weak_ptr<const ResortAnalysis> aWatch = a, bWatch = b;
	auto c = resultOf("steepgentle", 2, b);
	sys.onResultSwap(c);	// Mid-fade: a is dropped (the app drops its strips), b becomes the one fading out
	clock.swapped();
	a.reset();
	printf("  at the second swap: %d skier(s) were still fading on the first result\n", onABefore);
	check(aWatch.expired(), "the dropped result is released at once: no skier is left on it");
	check(accountedFor(sys), "every skier is accounted for after the second swap");
	runFor(sys, clock, 2.0f);
	b.reset();
	check(bWatch.expired(), "after the second fade the middle result is released too");
	bool onC = true;
	for (const Skier &k : sys.all()) onC = onC && k.result == c;
	printf("  2 s later: %zu skiers, all on the newest result: %s\n", sys.all().size(), onC ? "yes" : "no");
	check(onC && accountedFor(sys), "2 s later every skier is on the newest result, and all are accounted for");
}

void testRebuild() {
	testMatchRules();
	testRebuildUnchanged();
	testRebuildChanged();
	testRebuildTwice();
}

// ---- Step 6: character sprites ----------------------------------------------------------------------

void testSprites() {
	printf("=== sprites: the skier images as texture array layers ===\n");
	vector<string> paths;
	for (int k = 1; k <= kSkierSpriteCount; k++) paths.push_back(PROJECT_DIR "assets/skier" + to_string(k) + ".png");
	const SpriteLayers sp = loadSpriteLayers(paths);

	// The images as stored, to compare against (row 0 at the top, straight alpha)
	struct Png { int w, h; vector<unsigned char> px; };
	vector<Png> pngs;
	int largest = 0;
	for (const string &p : paths) {
		int w, h, n;
		unsigned char *d = stbi_load(p.c_str(), &w, &h, &n, 4);
		pngs.push_back({ w, h, d ? vector<unsigned char>(d, d + w * h * 4) : vector<unsigned char>() });
		stbi_image_free(d);
		largest = std::max({ largest, w, h });
		printf("  %-12s %d x %d\n", p.substr(p.rfind('/') + 1).c_str(), w, h);
	}
	const int padded = largest + 2 * kSpritePadPx, U = kSpriteUpscale;
	printf("  -> %d layers of %d x %d texels (%d image pixels + %d border each side, x %d); art spans %.3f of a layer\n",
		   sp.count, sp.size, sp.size, largest, kSpritePadPx, U, sp.artFraction);
	check(sp.count == kSkierSpriteCount && sp.size == padded * U, "one layer per image, all the size of the largest plus its border, x kSpriteUpscale");

	auto texel = [&](int k, int x, int row) { return &sp.rgba[((size_t(k) * sp.size + row) * sp.size + x) * 4]; };
	bool blocksOk = true, premulOk = true, borderOk = true, rowsOk = true;
	for (int k = 0; k < sp.count; k++) {
		for (int row = 0; row < sp.size; row++)
			for (int x = 0; x < sp.size; x++) {
				const unsigned char *t = texel(k, x, row), *corner = texel(k, x - x % U, row - row % U);
				blocksOk = blocksOk && equal(t, t + 4, corner);	// Same as the first texel of its block
				premulOk = premulOk && t[0] <= t[3] && t[1] <= t[3] && t[2] <= t[3];
				const bool inBorder = x < kSpritePadPx * U || x >= sp.size - kSpritePadPx * U ||
									  row < kSpritePadPx * U || row >= sp.size - kSpritePadPx * U;
				if (inBorder) borderOk = borderOk && t[3] == 0;
			}
		// Up is up: the PNG's rows, read from its top, have the same numbers of visible pixels as the layer's rows read
		// from its top (its highest rows). Flipped the wrong way, the ski tips and pole baskets would swap ends
		const Png &png = pngs[k];
		const int y0 = (padded - png.h) / 2;
		for (int y = 0; y < png.h; y++) {
			int inPng = 0, inLayer = 0;
			for (int x = 0; x < png.w; x++) inPng += png.px[(size_t(y) * png.w + x) * 4 + 3] > 0;
			const int layerRow = (padded - 1 - (y0 + y)) * U;	// That row's block, counted from the layer's bottom
			for (int x = 0; x < sp.size; x += U) inLayer += texel(k, x, layerRow)[3] > 0;
			rowsOk = rowsOk && inPng == inLayer;
		}
	}
	check(blocksOk, "every image pixel is a kSpriteUpscale x kSpriteUpscale block of identical texels (nearest upscale)");
	check(premulOk, "premultiplied: no texel's r, g or b is above its alpha");
	check(borderOk, "the border around every layer is fully transparent");
	check(rowsOk, "up is up: each layer's rows from the top match its image's rows from the top");

	// Layer 0 as text, top row first, one character per image pixel: '#' opaque, '.' transparent
	printf("  layer 0 (%s), top first, as drawn in the image (it faces down: kSpriteForwardDeg %.0f)\n", "skier1.png",
		   kSpriteForwardDeg);
	for (int y = padded - 1; y >= 0; y--) {
		printf("    ");
		for (int x = 0; x < padded; x++) printf("%c", texel(0, x * U, y * U)[3] > 0 ? '#' : '.');
		printf("\n");
	}
}
