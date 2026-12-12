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
	// strips overlap the taller pile's runs. With 40 mm strips it keeps 3 (slots 0, 4, 5); wider strips (60 mm) left it
	// only 2, so the check asks for at least 2
	if (name == "piles20")
		check(chosenSlots.size() == 2 && chosenSlots[0].size() == 3 && chosenSlots[1].size() >= 2,
			  name + ": the taller pile keeps 3, the shorter at least 2 (one north, one south)");
	if (name == "ridge") {
		bool toBase[2] = { false, false };
		for (int k : chosen) toBase[raw[k].baseId] = true;
		check(toBase[0] && toBase[1], "ridge: chosen runs go down both sides, to both bases");
	}
}


// ---- Step 6: smoothing ------------------------------------------------------------------------

// Distance (mm) from p to the nearest point of the polyline through the centers of cells: how far smoothing moved
// a run off its raw path
static float distToCellPath(glm::vec2 p, const vector<int> &cells) {
	float best = INFINITY;
	for (size_t k = 0; k < cells.size(); k++) {
		const glm::vec2 a = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(cells[k]));
		const glm::vec2 b = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(cells[min(k + 1, cells.size() - 1)]));
		const glm::vec2 ab = b - a;
		const float t = glm::dot(ab, ab) > 0.0f ? glm::clamp(glm::dot(p - a, ab) / glm::dot(ab, ab), 0.0f, 1.0f) : 0.0f;
		best = min(best, glm::length(p - (a + t * ab)));
	}
	return best;
}

// The smoothing pieces on hand-made polylines and heights, where the right answer is known exactly
void testSmoothRules() {
	cout << "\n=== smoothing rules (every " << kKeepEveryNthCell << "th cell, " << kChaikinRounds << " Chaikin rounds, points every "
		 << kResampleMm << " mm) ===\n";
	using glm::vec2;
	auto near = [](float a, float b) { return fabs(a - b) < 1e-3f; };
	auto nearPt = [](vec2 a, vec2 b) { return glm::length(a - b) < 1e-3f; };

	// heightAtMm: a cell center gets the cell's own height; on a plane z = 2x + 3y (mm) bilinear is exact anywhere
	vector<float> h(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++) {
			const vec2 c = TerrainGrid::cellCenterMM(glm::ivec2(i, j));
			h[TerrainGrid::cellIndex(glm::ivec2(i, j))] = 0.2f * c.x + 0.3f * c.y;
		}
	const vec2 c37 = TerrainGrid::cellCenterMM(glm::ivec2(3, 7));
	check(near(heightAtMm(h, c37), h[TerrainGrid::cellIndex(glm::ivec2(3, 7))]), "height at a cell center: that cell's height");
	const vec2 q(123.4f, 56.7f);
	check(near(heightAtMm(h, q), 0.2f * q.x + 0.3f * q.y), "height between cell centers, on a plane: exact (bilinear)");
	const vec2 c00 = TerrainGrid::cellCenterMM(glm::ivec2(0, 0));
	check(near(heightAtMm(h, vec2(0.5f, 0.5f)), h[0]) && near(heightAtMm(h, c00), h[0]),
		  "height in the corner, outside every cell center: the corner cell's height (no extrapolation)");

	// downsampleCells: cells 0..9 keep 0, 4, 8 and the last, 9
	vector<int> cells;
	for (int i = 0; i < 10; i++) cells.push_back(TerrainGrid::cellIndex(glm::ivec2(10 + i, 20)));
	const vector<vec2> ds = downsampleCells(cells, 4);
	check(ds.size() == 4 && nearPt(ds[0], TerrainGrid::cellCenterMM(glm::ivec2(10, 20))) &&
			  nearPt(ds[2], TerrainGrid::cellCenterMM(glm::ivec2(18, 20))) && nearPt(ds[3], TerrainGrid::cellCenterMM(glm::ivec2(19, 20))),
		  "10 cells, every 4th: cells 0, 4, 8, and the last one (9)");
	cells.resize(9);	// Now the last cell, 8, is also a 4th one: kept once
	check(downsampleCells(cells, 4).size() == 3, "9 cells, every 4th: 0, 4, 8 (the last is already one of them)");

	// chaikin: one corner, (0,0) -> (10,0) -> (10,10). One pass: 3 points -> 6, ends fixed, the corner cut
	const vector<vec2> corner = { vec2(0, 0), vec2(10, 0), vec2(10, 10) };
	const vector<vec2> c1 = chaikin(corner, 1);
	check(c1.size() == 6 && nearPt(c1[0], vec2(0, 0)) && nearPt(c1[1], vec2(2.5f, 0)) && nearPt(c1[2], vec2(7.5f, 0)) &&
			  nearPt(c1[3], vec2(10, 2.5f)) && nearPt(c1[4], vec2(10, 7.5f)) && nearPt(c1.back(), vec2(10, 10)),
		  "one Chaikin pass on a right angle: (0,0) (2.5,0) (7.5,0) (10,2.5) (10,7.5) (10,10), the corner is gone");
	auto polyLen = [](const vector<vec2> &p) { float L = 0; for (size_t k = 1; k < p.size(); k++) L += glm::length(p[k] - p[k - 1]); return L; };
	const vector<vec2> c2 = chaikin(corner, 2);
	check(c2.size() == 12 && polyLen(c2) < polyLen(c1) && polyLen(c1) < polyLen(corner),
		  "two passes: 12 points, each pass shorter (corners cut): " + to_string(polyLen(corner)).substr(0, 5) + " -> " +
			  to_string(polyLen(c1)).substr(0, 5) + " -> " + to_string(polyLen(c2)).substr(0, 5) + " mm");
	check(chaikin({ vec2(0, 0), vec2(5, 5) }, 2).size() == 2, "a straight two-point line: unchanged (no corner to cut)");

	// resampleEvenly: a 9 mm line at 2 mm gives 0, 2, 4, 6, 8 and the end, 9
	vector<vec2> pts;
	vector<float> s, z;
	const vector<float> zIn = { 10.0f, 1.0f };
	resampleEvenly({ vec2(0, 0), vec2(9, 0) }, 2.0f, pts, s, &zIn, &z);
	check(s == vector<float>({ 0, 2, 4, 6, 8, 9 }) && nearPt(pts[2], vec2(4, 0)) && nearPt(pts.back(), vec2(9, 0)),
		  "a 9 mm line every 2 mm: arc lengths 0 2 4 6 8 9 (the last gap shorter), points on the line");
	check(near(z[1], 8.0f) && near(z.back(), 1.0f), "values interpolated along the line: 10 at the start, 8 at 2 mm, 1 at the end");
	// Around the corner: arc length runs along the polyline, and points land on it, not on a shortcut
	resampleEvenly(corner, 2.0f, pts, s);
	check(s.size() == 11 && near(s.back(), 20.0f) && nearPt(pts[5], vec2(10, 0)) && nearPt(pts[6], vec2(10, 2)),
		  "around a right angle (20 mm): 11 points, the 6th on the corner, the 7th 2 mm up the second leg");
	resampleEvenly({ vec2(0, 0), vec2(4, 0) }, 2.0f, pts, s);
	check(s == vector<float>({ 0, 2, 4 }), "a 4 mm line every 2 mm: 0 2 4 (the end isn't placed twice)");
	resampleEvenly({ vec2(3, 3) }, 2.0f, pts, s);
	check(pts.size() == 1 && s == vector<float>({ 0 }), "a single point: just that point, arc length 0");
}

// Step 6 on a terrain: each chosen run smoothed, with its point count, lengths, climb, and how far smoothing moved
// it. With svgPath, also writes a plot of every chosen run: raw cell path, kept cells, smoothed points.
void testSmooth(const string &name, const string &svgPath) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const vector<RawRun> &raw = result->debug.rawRuns;
	const vector<int> &chosen = result->debug.chosenRuns;
	printf("\n=== smooth: %s ===  %zu chosen run(s)\n", name.c_str(), chosen.size());
	printf("  run  summit slot  raw cells  points   raw mm  final mm  raw climb  final climb  moved (max)  fell back\n");

	bool climbOk = true, spacingOk = true, endsOk = true, notLonger = true, sameTwice = true;
	int fellBack = 0;
	vector<SmoothRun> smooth;
	for (int k : chosen) {
		const RawRun &r = raw[k];
		const SmoothRun sr = smoothRun(h, r);
		smooth.push_back(sr);
		vector<float> rawZ;
		for (int c : r.cells) rawZ.push_back(h[c]);
		float moved = 0.0f;
		for (const glm::vec2 &p : sr.pts) moved = max(moved, distToCellPath(p, r.cells));
		const float climb = maxClimbMm(sr.zMm);
		printf("  %c    %4d  %4d  %9zu  %6zu  %7.0f  %8.0f  %9.1f  %11.1f  %8.1f mm  %s\n", runLetter(r.summitIdx, r.slot),
			   r.summitIdx + 1, r.slot, r.cells.size(), sr.pts.size(), r.lengthMm(), sr.lengthMm(), maxClimbMm(rawZ), climb,
			   moved, sr.fellBack ? ("YES: smoothed climbed " + to_string(sr.smoothClimbMm).substr(0, 4) + " mm").c_str() : "no");

		climbOk = climbOk && climb <= kMaxClimbMm;
		fellBack += sr.fellBack;
		// Every gap kResampleMm, except the last, which may be shorter
		for (size_t i = 1; i < sr.s.size(); i++) {
			const float gap = glm::length(sr.pts[i] - sr.pts[i - 1]);
			const bool last = i + 1 == sr.s.size();
			// Points sit on a curve, so a gap's straight line is a hair shorter than its arc length
			spacingOk = spacingOk && (last ? sr.s[i] - sr.s[i - 1] <= kResampleMm + 1e-3f
										   : fabs(sr.s[i] - sr.s[i - 1] - kResampleMm) < 1e-3f && gap <= kResampleMm + 1e-3f);
		}
		const glm::vec2 first = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(r.cells.front()));
		const glm::vec2 last = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(r.cells.back()));
		endsOk = endsOk && glm::length(sr.pts.front() - first) < 1e-3f && glm::length(sr.pts.back() - last) < 1e-3f;
		notLonger = notLonger && sr.lengthMm() <= r.lengthMm() + 1e-2f;
		const SmoothRun again = smoothRun(h, r);
		sameTwice = sameTwice && again.pts == sr.pts && again.zMm == sr.zMm && again.s == sr.s;
	}
	printf("  moved = farthest any final point lies from the raw path through the cell centers (0 for a fallback)\n");
	if (fellBack) printf("  %d run(s) fell back to the raw cell path: smoothing made them climb more than %.1f mm\n", fellBack, kMaxClimbMm);

	check(climbOk, "every final run climbs at most kMaxClimbMm (" + to_string(kMaxClimbMm).substr(0, 3) + " mm)");
	check(spacingOk, "points are kResampleMm apart along the run (the last gap may be shorter)");
	check(endsOk, "each run still starts at its start cell and ends at its base cell");
	check(notLonger, "smoothing never makes a run longer (it only cuts corners)");
	check(sameTwice, "smoothing the same run twice gives identical points, heights and arc lengths");
	// What the Resort view draws: the result's smoothed runs, one per chosen run, in the same order
	bool inResult = result->debug.smoothRuns.size() == chosen.size();
	for (size_t n = 0; inResult && n < chosen.size(); n++) inResult = result->debug.smoothRuns[n].pts == smooth[n].pts;
	check(inResult, "buildResortAnalysis carries the same smoothed runs, one per chosen run");
	// The cliff cone's cut is a 40 mm wall: a run along its foot or top can have a corner cut over the edge, which
	// is what the fallback is for. Every other synthetic terrain is smooth sand and should need none.
	if (name == "cliffcone")
		check(fellBack <= 1, name + ": at most one run falls back, the one along the cut (" + to_string(fellBack) + " did)");
	else if (name.find(".txt") == string::npos)
		check(fellBack == 0, name + ": no run falls back (" + to_string(fellBack) + " did)");

	if (svgPath.empty()) return;
	// The plot: sandbox mm, y up (SVG's y runs down, so it's flipped), 2 px per mm, base cells shaded
	FILE *f = fopen(svgPath.c_str(), "w");
	if (!f) { printf("  couldn't write %s\n", svgPath.c_str()); return; }
	const float px = 2.0f;
	auto X = [&](float x) { return x * px; };
	auto Y = [&](float y) { return (PROJ_HEIGHT_MM - y) * px; };
	fprintf(f, "<svg xmlns='http://www.w3.org/2000/svg' width='%.0f' height='%.0f' style='background:#f4f4f4'>\n",
			PROJ_WIDTH_MM * px, PROJ_HEIGHT_MM * px);
	for (const Base &b : result->bases)
		for (int c : b.cells) {
			const glm::vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c));
			fprintf(f, "<rect x='%.1f' y='%.1f' width='%.1f' height='%.1f' fill='#cfe0ff'/>\n", X(p.x - 0.5f * CELL_W_MM),
					Y(p.y + 0.5f * CELL_H_MM), CELL_W_MM * px, CELL_H_MM * px);
		}
	const char *colors[] = { "#d62728", "#1f77b4", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b" };
	for (size_t n = 0; n < chosen.size(); n++) {
		const RawRun &r = raw[chosen[n]];
		fprintf(f, "<polyline fill='none' stroke='#999' stroke-width='1' points='");
		for (int c : r.cells) { const glm::vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)); fprintf(f, "%.1f,%.1f ", X(p.x), Y(p.y)); }
		fprintf(f, "'/>\n");
		for (const glm::vec2 &p : downsampleCells(r.cells))
			fprintf(f, "<circle cx='%.1f' cy='%.1f' r='2.5' fill='none' stroke='#555'/>\n", X(p.x), Y(p.y));
		fprintf(f, "<polyline fill='none' stroke='%s' stroke-width='2' points='", colors[n % 6]);
		for (const glm::vec2 &p : smooth[n].pts) fprintf(f, "%.1f,%.1f ", X(p.x), Y(p.y));
		fprintf(f, "'/>\n<text x='%.1f' y='%.1f' font-family='monospace' font-size='14' fill='%s'>%c</text>\n",
				X(smooth[n].pts.front().x) + 4, Y(smooth[n].pts.front().y) - 4, colors[n % 6], runLetter(r.summitIdx, r.slot));
	}
	for (const Summit &sm : result->summits)
		fprintf(f, "<circle cx='%.1f' cy='%.1f' r='4' fill='magenta'/>\n", X(sm.xMm), Y(sm.yMm));
	fprintf(f, "<text x='8' y='18' font-family='monospace' font-size='13'>%s: gray = raw cell path, circles = kept "
			   "cells (every %d), color = smoothed run; blue = base cells</text>\n</svg>\n", name.c_str(), kKeepEveryNthCell);
	fclose(f);
	printf("  plot: %s (open it in a browser)\n", svgPath.c_str());
}

// ---- Step 7: grading --------------------------------------------------------------------------

static const char *gradeName(Grade g) { return g == Grade::Green ? "green" : g == Grade::Blue ? "blue" : "black"; }

// The grading pieces on hand-made runs, where the right answer is known exactly
void testGradeRules() {
	cout << "\n=== grading rules (steepest " << kGradeWindowMm << " mm stretch; thirds by rank, ties share a grade) ===\n";
	// A straight run, a point every kResampleMm, with the height given per point
	auto line = [](const vector<float> &z) {
		SmoothRun r;
		for (size_t k = 0; k < z.size(); k++) {
			r.pts.push_back(glm::vec2(kResampleMm * k, 0.0f));
			r.s.push_back(kResampleMm * k);
			r.zMm.push_back(z[k]);
		}
		return r;
	};
	auto near = [](float a, float b) { return fabs(a - b) < 1e-4f; };
	const int w = int(lround(kGradeWindowMm / kResampleMm));	// Points per window

	// An even slope, 0.25 mm down per 2 mm (ratio 0.125) for 200 mm: every window gives the same
	vector<float> z;
	for (int k = 0; k <= 100; k++) z.push_back(100.0f - 0.25f * k);
	check(near(runSteepness(line(z)), 0.125f), "an even slope of 0.125 (7.1 deg): steepness 0.125");
	// The same run with one steep pitch: 10 points dropping 2 mm each (20 mm over 20 mm), in the middle
	z.clear();
	float zk = 100.0f;
	for (int k = 0; k <= 100; k++) { z.push_back(zk); zk -= (k >= 40 && k < 50) ? 2.0f : 0.25f; }
	// The steepest window holds the whole pitch: 20 mm, plus 0.25 mm for each of its other w - 10 steps
	const float pitch = (20.0f + 0.25f * (w - 10)) / kGradeWindowMm;
	check(near(runSteepness(line(z)), pitch), "an easy run with one steep 20 mm pitch: the window holding it, " +
		  to_string(steepnessDeg(pitch)).substr(0, 4) + " deg (the average slope would say " +
		  to_string(steepnessDeg((z.front() - z.back()) / 200.0f)).substr(0, 4) + ")");
	// A rise doesn't count as steep: a run that only climbs has steepness 0
	z.clear();
	for (int k = 0; k <= 50; k++) z.push_back(0.1f * k);
	check(runSteepness(line(z)) == 0.0f, "a run that only rises: steepness 0 (rises aren't drops)");
	// Shorter than one window: its whole length. 10 points, 18 mm, dropping 9 mm
	z.clear();
	for (int k = 0; k < 10; k++) z.push_back(50.0f - 1.0f * k);
	check(near(runSteepness(line(z)), 9.0f / 18.0f), "a run shorter than one window (18 mm): its whole drop over its length, 0.5");
	check(runSteepness(line({ 5.0f })) == 0.0f, "a single point: steepness 0");
	check(near(steepnessDeg(1.0f), 45.0f), "steepness 1 is 45 deg");

	// Thirds by rank: 6 runs give 2 + 2 + 2; 4 runs give ranks 0 1 2 3 -> green green blue black
	auto run = [](int summitIdx, int slot, float steep) { return Run{ summitIdx, slot, 0, {}, {}, 0.0f, steep, Grade::Green }; };
	vector<Run> runs = { run(0, 0, 0.6f), run(0, 2, 0.1f), run(0, 4, 0.5f), run(1, 0, 0.2f), run(1, 2, 0.4f), run(1, 4, 0.3f) };
	gradeRuns(runs);
	vector<Grade> g;
	for (const Run &r : runs) g.push_back(r.grade);
	check(g == vector<Grade>({ Grade::Black, Grade::Green, Grade::Black, Grade::Green, Grade::Blue, Grade::Blue }),
		  "6 runs: the 2 gentlest green, the next 2 blue, the 2 steepest black (runs keep their order)");
	runs = { run(0, 0, 0.1f), run(0, 1, 0.2f), run(0, 2, 0.3f), run(0, 3, 0.4f) };
	gradeRuns(runs);
	check(runs[0].grade == Grade::Green && runs[1].grade == Grade::Green && runs[2].grade == Grade::Blue &&
			  runs[3].grade == Grade::Black, "4 runs: green, green, blue, black (floor(3r / 4) for r = 0..3)");
	runs = { run(0, 0, 0.3f) };
	gradeRuns(runs);
	check(runs[0].grade == Grade::Green, "a single run: green (the gentlest third of one run)");
	// Equal steepness: the lower summit index ranks gentler, then the lower slot
	runs = { run(1, 0, 0.3f), run(0, 4, 0.3f), run(0, 2, 0.3f) };
	gradeRuns(runs);
	check(runs[0].grade == Grade::Green && runs[1].grade == Grade::Green && runs[2].grade == Grade::Green,
		  "3 equally steep runs (a round pile): one tie group, all green");
	// A tie group takes the grade of its first rank: ranks 0 1 2 3 4 5, with ranks 1-3 tied, give
	// green (0), green green green (all as rank 1), black (4), black (5)
	runs = { run(0, 0, 0.1f), run(0, 1, 0.3f), run(0, 2, 0.3f), run(0, 3, 0.3f), run(0, 4, 0.5f), run(0, 5, 0.6f) };
	gradeRuns(runs);
	vector<Grade> tied;
	for (const Run &r : runs) tied.push_back(r.grade);
	check(tied == vector<Grade>({ Grade::Green, Grade::Green, Grade::Green, Grade::Green, Grade::Black, Grade::Black }),
		  "6 runs, ranks 1-3 tied: the tie group takes rank 1's grade (green), so no run is blue");
	// Ties at the top: two steepest runs tied at ranks 4 and 5 are both black (rank 4's grade)
	runs = { run(0, 0, 0.1f), run(0, 1, 0.2f), run(0, 2, 0.3f), run(0, 3, 0.4f), run(0, 4, 0.6f), run(0, 5, 0.6f) };
	gradeRuns(runs);
	check(runs[4].grade == Grade::Black && runs[5].grade == Grade::Black && runs[3].grade == Grade::Blue,
		  "two steepest tied: both black; the rest by rank as usual");
	runs.clear();
	gradeRuns(runs);
	check(runs.empty(), "no runs: nothing to grade");

	// sameRun (Step 9's cross-fade): drawn identically = same points and same grade
	Run a = run(0, 0, 0.3f);
	a.pts = { glm::vec2(0, 0), glm::vec2(2, 0), glm::vec2(4, 0) };
	Run b = a;
	check(sameRun(a, b), "sameRun: a copy of a run is the same run");
	b.pts[1].y = 0.5f;
	check(!sameRun(a, b), "sameRun: one point moved half a mm: not the same (it would be drawn differently)");
	b = a;
	b.grade = Grade::Blue;
	check(!sameRun(a, b), "sameRun: same points, different grade: not the same (a different color)");
}

// Step 7 on a terrain: the table of finished runs, with steepness and grade
void testGrade(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const auto result = buildResortAnalysis(h, 0, nullptr);
	const vector<Run> &runs = result->runs;
	printf("\n=== grade: %s ===  %zu run(s); Phase 5 took %.1f ms (search, trace, choose, smooth, grade)\n", name.c_str(),
		   runs.size(), result->debug.runsMs);
	// The table in rank order, gentlest first, so the grades can be read straight down
	vector<int> order(runs.size());
	for (size_t k = 0; k < order.size(); k++) order[k] = int(k);
	stable_sort(order.begin(), order.end(), [&](int a, int b) { return runs[a].steepness < runs[b].steepness; });
	printf("  rank  run  summit  slot  base  length mm  steepest %.0f mm  grade\n", kGradeWindowMm);
	for (size_t r = 0; r < order.size(); r++) {
		const Run &run = runs[order[r]];
		printf("  %4zu   %c   %6d  %4d  %4d  %9.0f  %8.3f = %4.1f deg  %s\n", r + 1, runLetter(run.summitIdx, run.slot),
			   run.summitIdx + 1, run.slot, run.baseId + 1, run.lengthMm, run.steepness, steepnessDeg(run.steepness),
			   gradeName(run.grade));
	}

	// Grades follow steepness exactly: no run is graded harder than a steeper one
	bool ordered = true;
	for (const Run &a : runs)
		for (const Run &b : runs)
			if (a.steepness < b.steepness && int(a.grade) > int(b.grade)) ordered = false;
	check(ordered, "grades follow the steepness order (a steeper run is never graded easier)");
	// Each finished run is its chosen run, smoothed: same summit, slot, base and points
	bool matches = runs.size() == result->debug.chosenRuns.size();
	for (size_t n = 0; matches && n < runs.size(); n++) {
		const RawRun &r = result->debug.rawRuns[result->debug.chosenRuns[n]];
		matches = runs[n].summitIdx == r.summitIdx && runs[n].slot == r.slot && runs[n].baseId == r.baseId &&
				  runs[n].pts == result->debug.smoothRuns[n].pts;
	}
	check(matches, "each finished run is its chosen run, smoothed (same summit, slot, base, points)");
	// The same sand again: an identical table and identical points
	const auto again = buildResortAnalysis(h, 0, nullptr);
	bool same = again->runs.size() == runs.size();
	for (size_t n = 0; same && n < runs.size(); n++)
		same = again->runs[n].pts == runs[n].pts && again->runs[n].s == runs[n].s &&
			   again->runs[n].steepness == runs[n].steepness && again->runs[n].grade == runs[n].grade;
	check(same, "the same sand twice: identical runs, points, steepness and grades");
	// What the cross-fade checks: each run of the rebuild counts as the same run, so nothing fades or dims
	bool sameForFade = again->runs.size() == runs.size();
	for (size_t n = 0; sameForFade && n < runs.size(); n++) sameForFade = sameRun(again->runs[n], runs[n]);
	check(sameForFade, "the same sand twice: every run is sameRun, so the cross-fade draws them unchanged");

	if (name == "steepgentle") {
		// Summit 1 is the steep pile (taller, so listed first), summit 2 the gentle one
		float steepestGentle = 0.0f, gentlestSteep = INFINITY;
		for (const Run &r : runs)
			if (r.summitIdx == 0) gentlestSteep = min(gentlestSteep, r.steepness);
			else steepestGentle = max(steepestGentle, r.steepness);
		check(steepestGentle < gentlestSteep, "steepgentle: every gentle-pile run (steepest " + to_string(steepnessDeg(steepestGentle)).substr(0, 4) +
			  " deg) is gentler than every steep-pile run (gentlest " + to_string(steepnessDeg(gentlestSteep)).substr(0, 4) + " deg)");
		bool greensGentle = true, blacksSteep = true;
		for (const Run &r : runs) {
			if (r.grade == Grade::Green) greensGentle = greensGentle && r.summitIdx == 1;
			if (r.grade == Grade::Black) blacksSteep = blacksSteep && r.summitIdx == 0;
		}
		check(runs.size() == 6 && greensGentle && blacksSteep,
			  "steepgentle: 6 runs; the green ones on the gentle pile, the black ones on the steep pile");
	}
	if (name == "cone") check(result->debug.runsMs < 50.0, "cone: all of Phase 5 well under 50 ms");
	if (name == "flat") check(runs.empty(), "flat: no runs");
}
