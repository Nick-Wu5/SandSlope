// resort_test, Phase 5: runs. The run terrains with their bases and summits, the search outward from every base,
// the raw runs from each summit, and choosing which runs to keep.

#include "suites/suites.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <queue>
#include <string>
#include <utility>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/runs.hpp"
#include "analysis/summits.hpp"
#include "analysis/terrain_grid.hpp"
#include "support/ascii_view.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

// Where the run terrains' features are, as built in synth_terrain.cpp: pitcone's dent (125 mm south of the tip,
// 65 mm radius) and cliffcone's cut (a line 70 mm east of the tip)
static const glm::vec2 PIT_CENTER_MM(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM - 125.0f);
static const float PIT_RADIUS_MM = 65.0f;
// The first grid column whose cell centers are east of the cut: those cells are below it, the column before is above
static int cliffCutColumn() {
	int i = 0;
	while ((i + 0.5f) * CELL_W_MM <= 0.5f * PROJ_WIDTH_MM + 70.0f) i++;
	return i;
}

// How deep water would stand on each cell if it rained until every hollow overflowed: the filled level minus the
// ground. 0 where water drains away; > 0 in a closed hollow. A check on the synthetic pit terrain itself (does the
// dent really hold water?), not on any production code: plain Priority-Flood from the whole border, ties by index.
static vector<float> heldWaterMm(const vector<float> &h) {
	vector<float> level(h.size(), INFINITY);
	priority_queue<pair<float, int>, vector<pair<float, int>>, greater<>> pq;	// Lowest level first
	for (int idx = 0; idx < (int)h.size(); idx++) {		// Water drains away over every border cell
		const glm::ivec2 c = TerrainGrid::cellOf(idx);
		if (c.x == 0 || c.y == 0 || c.x == GRID_W - 1 || c.y == GRID_H - 1) { level[idx] = h[idx]; pq.push({ h[idx], idx }); }
	}
	vector<bool> done(h.size(), false);
	int nb[8];
	while (!pq.empty()) {
		const auto [z, c] = pq.top();
		pq.pop();
		if (done[c]) continue;
		done[c] = true;
		const int count = neighbors8(c, nb);
		for (int k = 0; k < count; k++) {
			// Water reaching a neighbor stands at least as high as the water it came from
			const float lv = max(h[nb[k]], z);
			if (lv < level[nb[k]]) { level[nb[k]] = lv; pq.push({ lv, nb[k] }); }
		}
	}
	vector<float> depth(h.size());
	for (size_t i = 0; i < h.size(); i++) depth[i] = level[i] - h[i];
	return depth;
}

// One run terrain through Phases 3-4: heights with base camps (1, 2) and summits (^) marked, the lists, and checks
// that the terrain is what its test needs (bases and summits where expected, plus each shape's own feature)
void showRunTerrain(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const vector<Base> &bases = result->bases;
	const vector<Summit> &summits = result->summits;
	printf("\n=== run terrain: %s ===  %zu base(s), %zu summit(s)\n", name.c_str(), bases.size(), summits.size());

	// Base camps first, summits last, so a summit's ^ wins a shared character
	vector<ascii::Marker> markers;
	for (size_t k = 0; k < bases.size(); k++)
		for (int idx : bases[k].cells) markers.push_back({ idx, char('1' + k) });
	for (const Summit &s : summits) markers.push_back({ s.idx, '^' });
	printHeights(h, markers);
	printf("markers: 1 / 2 base camps, ^ summits\n");

	for (size_t k = 0; k < bases.size(); k++) {
		const glm::ivec2 c = TerrainGrid::cellOf(bases[k].centerIdx);
		const glm::vec2 p = TerrainGrid::cellCenterMM(c);
		printf("  base %zu: camp centered on cell (%3d,%3d) at (%3.0f, %3.0f) mm, %7.1f cm^3 drains to it, %zu cells\n", k + 1,
			   c.x, c.y, p.x, p.y, bases[k].scoreCm3, bases[k].cells.size());
	}
	// The near-miss base (N in the Resort view), with its share of the best camp's drainage
	if (const int miss = nearMissBase(*result); miss >= 0) {
		const vector<int> &camps = result->debug.camps;
		const vector<float> &score = result->debug.campScores;
		const float best = *max_element(score.begin(), score.end());
		const float mine = score[find(camps.begin(), camps.end(), miss) - camps.begin()];
		const glm::vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(miss));
		printf("  near-miss base: camp at (%3.0f, %3.0f) mm, %7.1f cm^3 drains to it = %.0f%% of the best camp (a base needs %.0f%%)\n",
			   p.x, p.y, mine, 100.0f * mine / best, 100.0f * kBaseOnRatio);
	}
	for (size_t k = 0; k < summits.size(); k++) {
		const Summit &s = summits[k];
		const glm::ivec2 c = TerrainGrid::cellOf(s.idx);
		printf("  summit %zu: cell (%3d,%3d) at (%5.1f, %5.1f) mm   height %+6.1f mm   relief %5.1f mm\n", k + 1, c.x, c.y,
			   s.xMm, s.yMm, s.heightMm - TERRAIN_BASE_MM, s.reliefMm);
	}

	// Summit k is within 30 mm of designed peak p (same "near" as the summit tests)
	const vector<glm::vec2> peaks = designedPeaks(name);
	auto nearPeak = [&](size_t k, size_t p) {
		return k < summits.size() && p < peaks.size() &&
			   glm::distance(glm::vec2(summits[k].xMm, summits[k].yMm), peaks[p]) <= 30.0f;
	};
	if (name == "flat") {
		check(bases.empty() && summits.empty(), "flat: no bases and no summits, so no runs");
		return;
	}
	// Every other terrain needs both ends of a run
	check(!bases.empty() && !summits.empty(), name + ": at least one base and one summit (runs need both)");

	if (name == "cone" || name == "cliffcone" || name == "pitcone")
		check(summits.size() == 1 && nearPeak(0, 0), name + ": 1 summit, at the tip");
	if (name == "cone") check(bases.size() == 2, "cone: 2 bases (one on each long side)");
	if (name == "piles20")
		check(summits.size() == 2 && nearPeak(0, 0) && nearPeak(1, 1), "piles20: 2 summits, the taller pile listed first");
	if (name == "ridge") {
		bool split = bases.size() == 2;
		if (split) {
			const int x1 = TerrainGrid::cellOf(bases[0].centerIdx).x, x2 = TerrainGrid::cellOf(bases[1].centerIdx).x;
			split = (x1 < GRID_W / 2) != (x2 < GRID_W / 2);
		}
		check(split, "ridge: 2 bases, one on each side of the crest");
		printf("ridge: %zu summits along the crest (placed by noise; recorded, not checked)\n", summits.size());
	}

	if (name == "steepgentle") {
		check(summits.size() == 2 && nearPeak(0, 0) && nearPeak(1, 1),
			  "steepgentle: 2 summits, the steep (taller) pile listed first, then the gentle one");
		// Flank steepness halfway down each pile's outer side, with the production slope helper
		const float cx = 0.5f * PROJ_WIDTH_MM, cy = 0.5f * PROJ_HEIGHT_MM;
		const float steepDeg = slopeDeg(h, cellAtMM(cx - 175.0f - 82.0f, cy));
		const float gentleDeg = slopeDeg(h, cellAtMM(cx + 175.0f + 88.0f, cy));
		printf("flank slope halfway down: steep pile %.1f deg (shape 33.7), gentle pile %.1f deg (shape 27.0)\n",
			   steepDeg, gentleDeg);
		check(fabs(steepDeg - 33.7f) < 2.0f && fabs(gentleDeg - 27.0f) < 2.0f, "steepgentle: flanks ~34 and ~27 degrees");
	}

	if (name == "cliffcone") {
		// The drop across the cut on the middle row: the last cell west of the line against the first east of it.
		// About 40 mm, plus the cone's own fall over one cell (~3 mm).
		const int j = int(0.5f * PROJ_HEIGHT_MM / CELL_H_MM), i = cliffCutColumn();
		const float drop = h[j * GRID_W + i - 1] - h[j * GRID_W + i];
		printf("cut on row %d: cell %d %+.1f mm -> cell %d %+.1f mm: drop %.1f mm over %.1f mm = %.0f deg\n", j, i - 1,
			   h[j * GRID_W + i - 1] - TERRAIN_BASE_MM, i, h[j * GRID_W + i] - TERRAIN_BASE_MM, drop, CELL_W_MM,
			   glm::degrees(atan(drop / CELL_W_MM)));
		check(drop > 38.0f && drop < 46.0f, "cliffcone: ~40 mm vertical drop across the cut");
	}

	if (name == "pitcone") {
		const vector<float> water = heldWaterMm(h);
		const int deepest = int(max_element(water.begin(), water.end()) - water.begin());
		int overTol = 0;
		for (float w : water) overTol += w > kMaxClimbMm;
		const float fromCenter = glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(deepest)), PIT_CENTER_MM);
		printf("pit: holds water up to %.1f mm deep, %.0f mm from the dent's center; %d cells hold more than %.1f mm "
			   "(the climb tolerance)\n", water[deepest], fromCenter, overTol, kMaxClimbMm);
		// A few mm deeper than the tolerance: deep enough to test it, shallow enough to stay a "shallow" pit
		check(water[deepest] > kMaxClimbMm + 1.0f && water[deepest] < kMaxClimbMm + 6.0f && fromCenter < PIT_RADIUS_MM,
			  "pitcone: the dent holds water a few mm deeper than the climb tolerance (kMaxClimbMm)");
		check(overTol >= 30, "pitcone: a patch of cells (30+) holds more than the climb tolerance");
		// The pit faces south (it is 125 mm south of the tip), so runs down the south face meet it on the way to a base
		// to the south. A base south of the pit's center has the pit between it and the summit.
		bool southBase = false;
		for (const Base &b : bases) southBase = southBase || TerrainGrid::cellCenterMM(TerrainGrid::cellOf(b.centerIdx)).y < PIT_CENTER_MM.y;
		check(southBase, "pitcone: a base south of the pit, so the runs down the south face meet the pit on the way");
	}
}

// Step 2: the search outward from every base. Follows every reached cell's next pointers to the base they end at
// (with traceToBase, the walk the runs use), prints a map of which base each cell reaches, and checks
// the per-terrain expectations plus the properties every search must have (ends at a base, no loops, no cliff
// steps, same result twice).
void testSearch(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const vector<Base> &bases = result->bases;
	const int cells = GRID_W * GRID_H;

	const auto t0 = chrono::steady_clock::now();
	const RunSearch s = searchFromBases(h, bases);
	const double ms = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();

	// Which base each base cell belongs to
	vector<int> baseOfCell(cells, -1);
	for (size_t k = 0; k < bases.size(); k++)
		for (int c : bases[k].cells) baseOfCell[c] = int(k);

	// Walk every reached cell's pointers with the production walk (traceToBase, which gives up after
	// GRID_W * GRID_H steps: only a loop could take that long)
	vector<int> reachesBase(cells, -1);		// -1 = unreached
	bool noLoops = true, endsAtBase = true, noCliffSteps = true;
	float steepestStep = 0.0f;
	vector<int> path;
	for (int c = 0; c < cells; c++) {
		if (s.next[c] == kNextUnreached) continue;
		if (!traceToBase(s, c, path)) { noLoops = false; continue; }
		for (size_t k = 1; k < path.size(); k++) {
			const float slope = stepSlopeDeg(h, path[k - 1], path[k]);
			steepestStep = max(steepestStep, slope);
			if (slope >= kMaxRunSlopeDeg) noCliffSteps = false;
		}
		if (baseOfCell[path.back()] < 0) { endsAtBase = false; continue; }
		reachesBase[c] = baseOfCell[path.back()];
	}

	const int unreached = countUnreached(s);
	printf("\n=== search: %s ===  %zu base(s); %.2f ms\n", name.c_str(), bases.size(), ms);
	printf("A / B = reaches base 1 / 2 by following next; . = unreached\n");
	ascii::printLabels(reachesBase, GRID_W, GRID_H, [](int l) { return l < 0 ? '.' : char('A' + l); });
	int perBase[2] = { 0, 0 };
	for (int b : reachesBase) if (b >= 0) perBase[b]++;
	printf("unreached: %d cells;  base 1: %d cells", unreached, perBase[0]);
	if (bases.size() > 1) printf(";  base 2: %d cells", perBase[1]);
	printf(";  steepest pointer step %.1f deg (limit %.0f)\n", steepestStep, kMaxRunSlopeDeg);

	// Properties of every search
	check(noLoops, "no loops: every reached cell traces to a base within GRID_W * GRID_H steps");
	check(endsAtBase, "following next from every reached cell ends on a cell of a base camp");
	check(noCliffSteps, "no pointer step is a cliff (every step under kMaxRunSlopeDeg)");
	const RunSearch again = searchFromBases(h, bases);
	check(again.next == s.next && again.cost == s.cost, "searching twice gives identical next and cost arrays");

	// Per terrain
	const glm::ivec2 tip = TerrainGrid::cellOf(cellAtMM(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM));
	if (name == "flat") check(bases.empty() && unreached == cells, "flat: no bases, so nothing is reached");
	if (name == "cone" || name == "steepgentle" || name == "piles20" || name == "ridge" || name == "cliffcone")
		check(unreached == 0, name + ": every cell reached");
	if (name == "cone") {
		// Base 1 is on the bottom edge and base 2 on the top: straight below the tip goes to base 1, above to base 2
		bool split = bases.size() == 2;
		for (int j = 0; split && j < GRID_H; j++) {
			const int want = j < tip.y - 2 ? 0 : j > tip.y + 2 ? 1 : -1;	// Skip the cells right at the tip
			if (want >= 0 && reachesBase[j * GRID_W + tip.x] != want) split = false;
		}
		check(split && perBase[0] > 0 && perBase[1] > 0,
			  "cone: both bases get cells; the tip's column splits there (below -> base 1, above -> base 2)");
	}
	if (name == "ridge") {
		// Every cell west of the crest goes to the western base, every cell east to the eastern one: crossing the
		// crest means climbing it. Except right at the crest: a skier may climb kMaxClimbMm, which on the ridge's
		// flank (100 mm over 150 mm) is kMaxClimbMm / 0.67 of distance, so cells that close to the crest may go either
		// way. Plus 1 mm of height for the surface noise (+-0.5 mm on the cell and on the crest cell it climbs to).
		const float bandMm = (kMaxClimbMm + 1.0f) / (100.0f / 150.0f);
		const int west = TerrainGrid::cellOf(bases[0].centerIdx).x < GRID_W / 2 ? 0 : 1;
		bool split = bases.size() == 2;
		float furthestAcross = 0.0f;	// Furthest a cell that crossed the crest was from it
		for (int c = 0; split && c < cells; c++) {
			const float x = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)).x - 0.5f * PROJ_WIDTH_MM;	// From the crest
			const bool crossed = (x < 0) == (reachesBase[c] != west);
			if (crossed) furthestAcross = max(furthestAcross, fabs(x));
			if (crossed && fabs(x) > bandMm) split = false;
		}
		printf("ridge: cells that cross the crest are at most %.1f mm from it (allowed: %.1f mm, the climb tolerance)\n",
			   furthestAcross, bandMm);
		check(split, "ridge: two regions, split along the crest (west side -> western base, east side -> eastern)");
	}
	if (name == "cliffcone") {
		// The cut on the middle row: the last cell west of the line and the first cell east of it
		const int j = tip.y, i = cliffCutColumn();
		const int above = j * GRID_W + i - 1, below = j * GRID_W + i;
		const float cutDeg = stepSlopeDeg(h, above, below);
		printf("cut step (%d,%d) -> (%d,%d): %.1f deg\n", i - 1, j, i, j, cutDeg);
		check(cutDeg > 2.0f * kMaxRunSlopeDeg, "cliffcone: the step across the cut is far steeper than kMaxRunSlopeDeg");
		check(s.next[above] >= 0 && s.next[above] != below, "cliffcone: the cell above the cut is reached, not through the cut");
		// Its path goes around the cut: somewhere it gets further from the middle row than the cut's 80 mm half-length
		float widest = 0.0f;
		traceToBase(s, above, path);
		for (int c : path)
			widest = max(widest, fabs(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)).y - 0.5f * PROJ_HEIGHT_MM));
		printf("path from above the cut reaches %.0f mm from the middle row (the cut ends at 80 mm)\n", widest);
		check(widest >= 80.0f, "cliffcone: that path goes around an end of the cut");
	}
	if (name == "pitcone") {
		// The pit holds water: leaving it means climbing more than kMaxClimbMm, so its floor can't be reached
		const vector<float> water = heldWaterMm(h);
		// Every cell under more than kMaxClimbMm of water must be unreached: every way out of it climbs more than that.
		// (A few shallower cells near the rim may be unreached too: the search errs on the safe side.)
		int inPit = 0, deep = 0, deepReached = 0;
		for (int c = 0; c < cells; c++) {
			if (s.next[c] == kNextUnreached &&
				glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)), PIT_CENTER_MM) < PIT_RADIUS_MM) inPit++;
			if (water[c] > kMaxClimbMm) {
				deep++;
				deepReached += s.next[c] != kNextUnreached;
			}
		}
		printf("pit: %d unreached cells, %d of them inside the dent; %d cells hold more than %.1f mm of water, %d of "
			   "those reached\n", unreached, inPit, deep, kMaxClimbMm, deepReached);
		check(deep > 0 && deepReached == 0, "pitcone: every cell deeper than the climb tolerance is unreached");
		check(inPit == unreached, "pitcone: nothing outside the dent is unreached");
	}
}

// Letter for summit k's run in slot `slot` on the maps: summit 1 A-F, summit 2 a-f, summit 3 G-L, summit 4 g-l
static char runLetter(int summitIdx, int slot) {
	return char((summitIdx % 2 == 0 ? 'A' : 'a') + slot + 6 * (summitIdx / 2));
}

// Heights along a run's cells, in skiing order (what maxClimbMm reads)
static vector<float> heightsAlong(const vector<float> &h, const vector<int> &cells) {
	vector<float> z;
	for (int c : cells) z.push_back(h[c]);
	return z;
}

// Which way a run heads early on: the direction from its summit to the run's cell aMm along it, in degrees
// (0 = east, counterclockwise), and how far that is from the run's own slot angle (0 = straight down its own face)
static pair<float, float> headingAt(const RawRun &r, const Summit &sm, float aMm) {
	size_t k = 0;
	while (k + 1 < r.cells.size() && r.arcMm[k] < aMm) k++;
	const glm::vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(r.cells[k])) - glm::vec2(sm.xMm, sm.yMm);
	const float deg = fmod(glm::degrees(atan2(p.y, p.x)) + 360.0f, 360.0f);
	const float off = fabs(fmod(deg - 360.0f / kStartSlots * r.slot + 540.0f, 360.0f) - 180.0f);
	return { deg, off };
}

// Step 3: starts on the ring around each summit, and the raw runs: the fall line from each start, then the pointers
void testRawRuns(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const RunSearch s = searchFromBases(h, result->bases);
	const vector<RawRun> runs = traceRawRuns(h, s, result->summits, result->bases);

	printf("\n=== raw runs: %s ===  %zu summit(s), %zu raw run(s)\n", name.c_str(), result->summits.size(), runs.size());
	// Bases first, then runs (later summits' runs over earlier ones where they share a character), summits last
	vector<ascii::Marker> markers;
	for (size_t k = 0; k < result->bases.size(); k++)
		for (int c : result->bases[k].cells) markers.push_back({ c, char('1' + k) });
	for (const RawRun &r : runs) ascii::addPath(markers, r.cells, runLetter(r.summitIdx, r.slot));
	for (const Summit &sm : result->summits) markers.push_back({ sm.idx, '^' });
	printHeights(h, markers);
	printf("letters: one per run, slot 0-5 = A-F (summit 1), a-f (summit 2), G-L (summit 3); 1 / 2 base camps; ^ summits\n");
	printf("slot angle = 60 deg * slot, 0 = east (+x), counterclockwise\n");

	// Which summit slots produced no run, and why
	for (int si = 0; si < (int)result->summits.size(); si++)
		for (int slot = 0; slot < kStartSlots; slot++) {
			const int start = startCell(result->summits[si], slot);
			const bool has = any_of(runs.begin(), runs.end(), [&](const RawRun &r) { return r.summitIdx == si && r.slot == slot; });
			if (!has) printf("  summit %d slot %d: no run (%s)\n", si + 1, slot, start < 0 ? "start is off the grid" : "start is unreached");
		}

	printf("  summit slot  start      cells (fall line)  length    base  max climb  heading at %.0f mm (off its slot)\n",
		   kLeadInMm);
	bool allClimbOk = true, arcsOk = true, endsOk = true, stepsOk = true, noRevisits = true;
	float worstOff = 0.0f;
	for (const RawRun &r : runs) {
		const glm::ivec2 st = TerrainGrid::cellOf(r.cells.front());
		const float climb = maxClimbMm(heightsAlong(h, r.cells));
		const auto [deg, off] = headingAt(r, result->summits[r.summitIdx], kLeadInMm);
		worstOff = max(worstOff, off);
		printf("  %6d %4d  (%3d,%3d) %5zu  (%3d)     %6.1f mm  %4d  %5.2f mm   %4.0f deg (%3.0f)\n", r.summitIdx + 1, r.slot,
			   st.x, st.y, r.cells.size(), r.leadInCells, r.lengthMm(), r.baseId + 1, climb, deg, off);
		allClimbOk = allClimbOk && climb < kMaxClimbMm;
		// No cell twice: a run that came back to a cell would have a little loop in it
		vector<int> sorted = r.cells;
		sort(sorted.begin(), sorted.end());
		noRevisits = noRevisits && adjacent_find(sorted.begin(), sorted.end()) == sorted.end();
		// Every step goes to a neighbor (fall line and pointers join without a gap) and is never a cliff
		for (size_t k = 1; k < r.cells.size(); k++) {
			const glm::ivec2 d = TerrainGrid::cellOf(r.cells[k]) - TerrainGrid::cellOf(r.cells[k - 1]);
			const bool neighbor = abs(d.x) <= 1 && abs(d.y) <= 1 && (d.x != 0 || d.y != 0);
			stepsOk = stepsOk && neighbor && stepSlopeDeg(h, r.cells[k - 1], r.cells[k]) < kMaxRunSlopeDeg;
		}
		// Arc length starts at 0 and grows by exactly each step's length
		bool arc = r.arcMm.size() == r.cells.size() && r.arcMm[0] == 0.0f;
		for (size_t k = 1; arc && k < r.cells.size(); k++)
			arc = fabs(r.arcMm[k] - r.arcMm[k - 1] - stepDistMm(r.cells[k - 1], r.cells[k])) < 1e-3f;
		arcsOk = arcsOk && arc;
		endsOk = endsOk && r.baseId >= 0 && s.next[r.cells.back()] == kNextAtBase &&
				 r.cells.front() == startCell(result->summits[r.summitIdx], r.slot);
	}

	char climbMsg[80];
	snprintf(climbMsg, sizeof climbMsg, "max climb under %.1f mm (kMaxClimbMm) on every raw run", kMaxClimbMm);
	check(allClimbOk, climbMsg);
	check(stepsOk, "every step goes to a neighbor and is under kMaxRunSlopeDeg (fall line and pointers join cleanly)");
	check(noRevisits, "no run visits a cell twice");
	check(arcsOk, "arc length starts at 0 and adds each step's length");
	check(endsOk, "every run starts at its slot's start cell and ends on a base cell, with its base recorded");
	const vector<RawRun> again = traceRawRuns(h, s, result->summits, result->bases);
	bool same = again.size() == runs.size();
	for (size_t k = 0; same && k < runs.size(); k++) same = again[k].cells == runs[k].cells && again[k].slot == runs[k].slot;
	check(same, "tracing twice gives identical raw runs");

	if (name == "flat") check(runs.empty(), "flat: no summits, so no raw runs");
	if (name == "cone" || name == "cliffcone" || name == "pitcone") check(runs.size() == 6, name + ": 6 raw runs, one per slot");
	if (name == "cone") {
		// What the fall line is for: on a plain cone every run goes down its own face first
		printf("cone: worst heading %.0f deg off its slot, %.0f mm along\n", worstOff, kLeadInMm);
		check(worstOff <= 15.0f, "cone: every run heads down its own face (within 15 deg of its slot angle)");
	}
}

// Step 4 rules on hand-made raw runs, to pin down cases the terrains don't isolate. Each fake run is 20 cells of
// its own (cell ids are only compared, so they needn't be real cells), 5 mm apart; shareAt() makes two runs meet.
static RawRun fakeRun(int summitIdx, int slot) {
	RawRun r{ summitIdx, slot, {}, {}, 0, 1 };
	for (int k = 0; k < 20; k++) {
		r.cells.push_back(100000 * (summitIdx + 1) + 1000 * slot + k);	// Unique to this run
		r.arcMm.push_back(5.0f * k);
	}
	return r;
}
// Runs a and b meet at a's cell k (b's too): k * 5 mm from both starts
static void shareAt(RawRun &a, RawRun &b, int k) { b.cells[k] = a.cells[k]; }

// A run on real cells, for the overlap rules (which measure distances on the grid): count cells in a straight line
// from cell (i, j), stepping (di, dj) each time, with its true arc length
static RawRun lineRun(int summitIdx, int slot, int i, int j, int di, int dj, int count) {
	RawRun r{ summitIdx, slot, {}, {}, 0, 1 };
	for (int k = 0; k < count; k++) {
		r.cells.push_back(TerrainGrid::cellIndex(glm::ivec2(i + k * di, j + k * dj)));
		r.arcMm.push_back(k == 0 ? 0.0f : r.arcMm.back() + stepDistMm(r.cells[k - 1], r.cells[k]));
	}
	return r;
}

void testChooseRules() {
	cout << "\n=== choosing rules (join within " << kSameFaceJoinMm << " mm = same face; " << kMaxRunsPerSummit
		 << " per summit, " << kMaxRunsTotal << " in total) ===\n";
	auto slotsOf = [](const vector<RawRun> &raw, const vector<int> &idx) {
		vector<int> s;
		for (int k : idx) s.push_back(raw[k].slot);
		return s;
	};
	auto allSlots = [](int summitIdx) {
		vector<RawRun> raw;
		for (int slot = 0; slot < kStartSlots; slot++) raw.push_back(fakeRun(summitIdx, slot));
		return raw;
	};
	auto everyRun = [](const vector<RawRun> &raw) { vector<int> c(raw.size()); for (size_t k = 0; k < c.size(); k++) c[k] = int(k); return c; };

	check(smallestSlotGapDeg({ 0, 2, 4 }) == 120.0f && smallestSlotGapDeg({ 0, 1 }) == 60.0f &&
		  smallestSlotGapDeg({ 0, 5 }) == 60.0f && smallestSlotGapDeg({ 0, 3 }) == 180.0f && smallestSlotGapDeg({ 3 }) == 360.0f,
		  "smallest gap: {0,2,4} 120, {0,1} 60, {0,5} 60 (wraps round), {0,3} 180, one slot 360");

	// Meeting at 75 mm is the same face; at 85 mm it isn't; a shared cell counts from whichever run reaches it sooner
	vector<RawRun> p = { fakeRun(0, 0), fakeRun(0, 1) };
	shareAt(p[0], p[1], 15);	// 75 mm along both
	check(sameFace(p[0], p[1]) && joinDistanceMm(p[0], p[1]) == 75.0f, "runs meeting 75 mm from the start: same face");
	p = { fakeRun(0, 0), fakeRun(0, 1) };
	shareAt(p[0], p[1], 17);	// 85 mm
	check(!sameFace(p[0], p[1]), "runs meeting 85 mm from the start: different faces");
	p = { fakeRun(0, 0), fakeRun(0, 1) };
	p[1].cells[3] = p[0].cells[18];	// 90 mm along run a, but only 15 mm along run b
	check(sameFace(p[0], p[1]), "a shared cell 90 mm along one run but 15 mm along the other: same face (either run counts)");

	// No same-face pairs: widest spread with the lowest slots
	vector<RawRun> raw = allSlots(0);
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw))) == vector<int>({ 0, 2, 4 }),
		  "6 runs, no same-face pairs: slots 0, 2, 4 (120 deg apart; beats 1, 3, 5 on the lower slots)");
	// 2 and 4 on one face: 0, 2, 4 is out, and 1, 3, 5 is just as widely spread
	raw = allSlots(0);
	shareAt(raw[2], raw[4], 4);
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw))) == vector<int>({ 1, 3, 5 }),
		  "slots 2 and 4 on one face: slots 1, 3, 5 instead");
	// Every run on one face: one run, the lowest slot
	raw = allSlots(0);
	for (int k = 1; k < kStartSlots; k++) shareAt(raw[0], raw[k], 2);
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw))) == vector<int>({ 0 }), "all six on one face: one run, slot 0");
	// Only two runs left (a summit by a wall), on different faces: both
	raw = { fakeRun(0, 1), fakeRun(0, 2) };
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw))) == vector<int>({ 1, 2 }), "only slots 1 and 2 exist: both kept");
	raw.clear();
	check(pickSummitFaces(raw, {}).empty(), "no raw runs: none chosen");
	// Fewer places allowed: the best-spread set of that size, not the first few of the best three
	raw = allSlots(0);
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw), 2)) == vector<int>({ 0, 3 }),
		  "6 runs, room for 2: slots 0, 3 (opposite faces, 180 deg), not 0, 2");
	check(slotsOf(raw, pickSummitFaces(raw, everyRun(raw), 1)) == vector<int>({ 0 }), "6 runs, room for 1: slot 0");

	// The total cap: three summits with six free runs each give 3 + 3 + 0
	raw.clear();
	for (int si = 0; si < 3; si++) for (const RawRun &r : allSlots(si)) raw.push_back(r);
	vector<int> chosen = chooseResortRuns(raw, 3);
	int perSummit[3] = { 0, 0, 0 };
	for (int k : chosen) perSummit[raw[k].summitIdx]++;
	check(chosen.size() == 6 && perSummit[0] == 3 && perSummit[1] == 3 && perSummit[2] == 0,
		  "three summits, six free runs each: 3 + 3 + 0 (taller summits fill the cap)");
	// A summit with one face only frees a place: 1 + 3 + 2, and the third summit, with room for 2, gets its best
	// two (opposite faces 0 and 3), not the first two of its best three (0 and 2)
	for (int k = 1; k < kStartSlots; k++) shareAt(raw[0], raw[k], 2);
	chosen = chooseResortRuns(raw, 3);
	vector<int> third;
	for (int k : chosen) if (raw[k].summitIdx == 2) third.push_back(raw[k].slot);
	check(chosen.size() == 6 && third == vector<int>({ 0, 3 }),
		  "summit 1 has one face: 1 + 3 + 2, the third summit's best two (0, 3: opposite faces)");

	// Overlap: measured by distance, not shared cells. Long runs (140 cells along a row, 661 mm), so a strip's reach
	// (kRunStripWidthMm either side) is small next to their length. Rows are cells apart; the far row is placed just
	// beyond one strip width, so the case keeps its meaning whatever the width is tuned to.
	const int farRows = int(kRunStripWidthMm / CELL_H_MM) + 2;
	const RawRun row20 = lineRun(0, 0, 10, 20, 1, 0, 140);
	const RawRun row22 = lineRun(0, 1, 10, 22, 1, 0, 140);			// 2 rows up: 9.4 mm away, never a shared cell
	const RawRun rowFar = lineRun(0, 2, 10, 20 + farRows, 1, 0, 140);	// Just over a strip width away
	const RawRun cross = lineRun(0, 4, 80, 0, 0, 1, GRID_H);		// Crosses row 20 at right angles, at (80, 20)
	auto pct = [](float f) { return to_string(int(round(100.0f * f))) + "%"; };
	check(joinDistanceMm(row20, row22) == INFINITY && overlapFraction(row20, row22) > 0.95f && redundant(row20, row22),
		  "two runs 9.4 mm apart, side by side all the way: no shared cell, but overlap " + pct(overlapFraction(row20, row22)) +
		  ", redundant");
	char farMsg[120];
	snprintf(farMsg, sizeof farMsg, "two runs %.0f mm apart (just over a %.0f mm strip width): overlap 0%%, not redundant",
			 farRows * CELL_H_MM, kRunStripWidthMm);
	check(overlapFraction(row20, rowFar) == 0.0f && !redundant(row20, rowFar), farMsg);
	// Each strip covers kRunStripWidthMm either side of the crossing: a short stretch of each run
	const float x = overlapFraction(row20, cross);
	check(!sameFace(row20, cross) && x < kMaxRunOverlap && !redundant(row20, cross),
		  "crossing at right angles, far from the starts: they share a cell, but overlap only " + pct(x) + ", not redundant");

	// Across summits: summit 2's run lying along summit 1's is dropped, and its other run takes the place
	raw = { lineRun(0, 0, 20, 20, 1, 0, 40), lineRun(1, 0, 20, 22, 1, 0, 40), lineRun(1, 3, 20, 60, 1, 0, 40) };
	chosen = chooseResortRuns(raw, 2);
	check(chosen == vector<int>({ 0, 2 }),
		  "summit 2's run alongside summit 1's is dropped; summit 2's other run (slot 3) is kept instead");
}

// Step 4 on a terrain: each summit's same-face pairs and chosen slots, then the chosen runs on a map
void testChoose(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const RunSearch s = searchFromBases(h, result->bases);
	const vector<RawRun> raw = traceRawRuns(h, s, result->summits, result->bases);
	const vector<int> chosen = chooseResortRuns(raw, (int)result->summits.size());

	printf("\n=== choose: %s ===  %zu summit(s), %zu raw run(s), %zu chosen\n", name.c_str(), result->summits.size(),
		   raw.size(), chosen.size());
	bool perSummitOk = true, noSameFace = true;
	vector<vector<int>> chosenSlots(result->summits.size());
	for (int k : chosen) chosenSlots[raw[k].summitIdx].push_back(raw[k].slot);
	for (int si = 0; si < (int)result->summits.size(); si++) {
		// Same-face pairs among this summit's raw runs, with where they meet
		printf("  summit %d: raw slots", si + 1);
		vector<int> mine;
		for (int k = 0; k < (int)raw.size(); k++) if (raw[k].summitIdx == si) { mine.push_back(k); printf(" %d", raw[k].slot); }
		printf("; same-face pairs:");
		int pairs = 0;
		for (size_t a = 0; a < mine.size(); a++)
			for (size_t b = a + 1; b < mine.size(); b++)
				if (sameFace(raw[mine[a]], raw[mine[b]])) {
					printf(" %d+%d (meet %.0f mm)", raw[mine[a]].slot, raw[mine[b]].slot, joinDistanceMm(raw[mine[a]], raw[mine[b]]));
					pairs++;
				}
		if (pairs == 0) printf(" none");
		// Overlapping pairs within the summit (redundant even if on different faces)
		printf("; overlapping pairs:");
		int overlaps = 0;
		for (size_t a = 0; a < mine.size(); a++)
			for (size_t b = a + 1; b < mine.size(); b++) {
				const float f = overlapFraction(raw[mine[a]], raw[mine[b]]);
				if (f > kMaxRunOverlap) { printf(" %d+%d (%.0f%%)", raw[mine[a]].slot, raw[mine[b]].slot, 100 * f); overlaps++; }
			}
		if (overlaps == 0) printf(" none");
		// This summit's runs that lie along a run a taller summit already kept
		for (int k : mine)
			for (int kept : chosen)
				if (raw[kept].summitIdx < si && overlapFraction(raw[k], raw[kept]) > kMaxRunOverlap) {
					printf("\n            slot %d dropped: overlaps %c (summit %d) by %.0f%%", raw[k].slot,
						   runLetter(raw[kept].summitIdx, raw[kept].slot), raw[kept].summitIdx + 1,
						   100 * overlapFraction(raw[k], raw[kept]));
					break;
				}
		printf("\n            chosen slots:");
		for (int sl : chosenSlots[si]) printf(" %d", sl);
		if (chosenSlots[si].empty()) printf(" none (cap reached)");
		else printf("  (smallest gap %.0f deg)", smallestSlotGapDeg(chosenSlots[si]));
		printf("\n");
		perSummitOk = perSummitOk && (int)chosenSlots[si].size() <= kMaxRunsPerSummit;
	}
	float keptOverlap = 0.0f;	// Highest overlap between any two kept runs (merging near a base is normal)
	for (size_t a = 0; a < chosen.size(); a++)
		for (size_t b = a + 1; b < chosen.size(); b++) {
			if (raw[chosen[a]].summitIdx == raw[chosen[b]].summitIdx && sameFace(raw[chosen[a]], raw[chosen[b]])) noSameFace = false;
			keptOverlap = max(keptOverlap, overlapFraction(raw[chosen[a]], raw[chosen[b]]));
		}
	printf("  highest overlap between kept runs: %.0f%% (limit %.0f%%)\n", 100 * keptOverlap, 100 * kMaxRunOverlap);

	// Map of the chosen runs only, lettered like the raw-run maps
	vector<ascii::Marker> markers;
	for (size_t k = 0; k < result->bases.size(); k++)
		for (int c : result->bases[k].cells) markers.push_back({ c, char('1' + k) });
	for (int k : chosen) ascii::addPath(markers, raw[k].cells, runLetter(raw[k].summitIdx, raw[k].slot));
	for (const Summit &sm : result->summits) markers.push_back({ sm.idx, '^' });
	printHeights(h, markers);
	printf("chosen runs only; letters as in rawruns (summit 1 A-F, summit 2 a-f, summit 3 G-L)\n");
	for (int k : chosen)
		printf("  %c: summit %d slot %d -> base %d, %.0f mm\n", runLetter(raw[k].summitIdx, raw[k].slot), raw[k].summitIdx + 1,
			   raw[k].slot, raw[k].baseId + 1, raw[k].lengthMm());

	check(perSummitOk, "no summit has more than " + to_string(kMaxRunsPerSummit) + " runs");
	check((int)chosen.size() <= kMaxRunsTotal, "at most " + to_string(kMaxRunsTotal) + " runs in total");
	check(noSameFace, "no two chosen runs from one summit are on the same face");
	check(keptOverlap <= kMaxRunOverlap, "no two chosen runs (any summits) overlap more than kMaxRunOverlap");
	check(chooseResortRuns(raw, (int)result->summits.size()) == chosen, "choosing twice gives the same runs");
	// Step 5: the result carries these same runs (it's what the Resort view draws and the app logs)
	bool sameAsResult = result->debug.chosenRuns == chosen && result->debug.rawRuns.size() == raw.size();
	for (size_t k = 0; sameAsResult && k < raw.size(); k++) sameAsResult = result->debug.rawRuns[k].cells == raw[k].cells;
	check(sameAsResult, "buildResortAnalysis carries the same raw and chosen runs");

	if (name == "flat") check(chosen.empty(), "flat: no runs");
	if (name == "cone") check(chosenSlots[0] == vector<int>({ 0, 2, 4 }), "cone: slots 0, 2, 4 (120 deg apart)");
	if (name == "steepgentle")
		check(chosenSlots.size() == 2 && chosenSlots[0].size() == 3 && chosenSlots[1].size() == 3,
			  name + ": each pile keeps 3, 6 in total");
	// piles20's smaller pile sits in the taller one's shadow: its runs fall into a north group and a south group whose
	// strips would overlap, so with 60 mm strips it keeps only 2 (the handoff expected 3 + 3, with narrower strips)
	if (name == "piles20")
		check(chosenSlots.size() == 2 && chosenSlots[0].size() == 3 && chosenSlots[1].size() >= 2,
			  name + ": the taller pile keeps 3, the shorter at least 2 (one north, one south)");
	if (name == "ridge") {
		bool toBase[2] = { false, false };
		for (int k : chosen) toBase[raw[k].baseId] = true;
		check(toBase[0] && toBase[1], "ridge: chosen runs go down both sides, to both bases");
	}
}

