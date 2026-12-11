// resort_test, Phase 4: summits. The circular neighborhoods, the candidate search (checked against a slow
// reference), relief, and the merge.

#include "suites/suites.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <string>
#include <utility>
#include <vector>
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/summits.hpp"
#include "analysis/terrain_grid.hpp"
#include "support/ascii_view.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

// Circular neighborhoods for the summit search: sizes, order, symmetry, and a picture of the small one
void testDisks() {
	const float PI = 3.14159265f;
	const float cellArea = CELL_W_MM * CELL_H_MM;

	// Both lists the summit search uses, built exactly as it builds them
	const vector<Offset> disk40 = diskOffsets(kSummitPeakRadiusMm, CELL_W_MM, CELL_H_MM, false);
	const vector<Offset> disk150 = diskOffsets(kSummitReliefRadiusMm, CELL_W_MM, CELL_H_MM, true);

	cout << "\n=== disk offsets (cell " << CELL_W_MM << " x " << CELL_H_MM << " mm) ===\n";
	struct Row { const char *name; const vector<Offset> &list; float r; bool center; };
	for (Row row : { Row{ "candidate disk", disk40, kSummitPeakRadiusMm, false },
					 Row{ "relief disk", disk150, kSummitReliefRadiusMm, true } }) {
		// Expected size: the circle's area in cells (minus one without the center). The square window of the
		// same radius, for comparison: what a plain (2r+1) x (2r+1) loop would have visited.
		const float expected = PI * row.r * row.r / cellArea - (row.center ? 0.0f : 1.0f);
		const int squareCells = (2 * (int)ceil(row.r / CELL_W_MM) + 1) * (2 * (int)ceil(row.r / CELL_H_MM) + 1);
		printf("%-15s r = %3.0f mm, center %-8s %5zu offsets  (pi r^2 / cell area = %6.1f; square window %d cells)\n",
			   row.name, row.r, row.center ? "included" : "left out", row.list.size(), expected, squareCells);

		set<pair<int, int>> all;
		for (const Offset &o : row.list) all.insert({ o.di, o.dj });
		bool symmetric = true, sorted = true, inside = true;
		for (size_t k = 0; k < row.list.size(); k++) {
			const Offset &o = row.list[k];
			if (!all.count({ -o.di, -o.dj })) symmetric = false;
			if (k > 0 && o.distMm < row.list[k - 1].distMm) sorted = false;
			if (o.distMm > row.r) inside = false;
		}
		const string tag = string(row.name) + ": ";
		check(fabs(row.list.size() - expected) <= 0.03f * expected, tag + "size within 3% of pi r^2 / cell area");
		check(symmetric, tag + "symmetric: every (di, dj) has its (-di, -dj)");
		check(sorted, tag + "distances never decrease along the list");
		check(inside, tag + "every offset is within the radius");
		check(all.count({ 0, 0 }) == (row.center ? 1u : 0u), tag + "center " + (row.center ? "included" : "left out"));
	}

	cout << "\nfirst 12 offsets of the candidate disk (di, dj, mm):\n ";
	for (size_t k = 0; k < 12 && k < disk40.size(); k++)
		printf(" (%d,%d,%.2f)", disk40[k].di, disk40[k].dj, disk40[k].distMm);
	cout << '\n';
	bool firstEightAdjacent = disk40.size() >= 8;
	for (size_t k = 0; firstEightAdjacent && k < 8; k++)
		firstEightAdjacent = abs(disk40[k].di) <= 1 && abs(disk40[k].dj) <= 1;
	check(firstEightAdjacent, "candidate disk: the first 8 offsets are the 8 adjacent cells");
	check(disk40.size() + 1 == diskOffsets(kSummitPeakRadiusMm, CELL_W_MM, CELL_H_MM, true).size(),
		  "candidate disk: leaving out the center removes exactly one offset");

	// One cell = two characters wide, so the circle prints round (terminal characters are ~2x tall).
	// Rows top-down (dj from + to -), like the box maps.
	const int R = (int)ceil(kSummitPeakRadiusMm / CELL_H_MM);
	set<pair<int, int>> in;
	for (const Offset &o : disk40) in.insert({ o.di, o.dj });
	printf("\ncandidate disk, one cell per '[]': [] in the disk, () the center, .. outside the circle but inside the square\n");
	for (int dj = R; dj >= -R; dj--) {
		string line = "  ";
		for (int di = -R; di <= R; di++)
			line += (di == 0 && dj == 0) ? "()" : in.count({ di, dj }) ? "[]" : "..";
		cout << line << '\n';
	}
}

// The candidate rule checked the slow, obvious way: the whole disk, in plain row-by-row order, with no early
// return. If findCandidates (nearest first, early return) ever disagrees with this, the speed-up changed the answer.
static vector<int> candidatesReference(const vector<float> &h, const vector<Offset> &disk) {
	vector<Offset> scan = disk;
	sort(scan.begin(), scan.end(), [](const Offset &a, const Offset &b) { return a.dj != b.dj ? a.dj < b.dj : a.di < b.di; });
	vector<int> out;
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++) {
			const int c = j * GRID_W + i;
			bool beaten = false;
			for (const Offset &o : scan) {
				const int ni = i + o.di, nj = j + o.dj;
				if (ni < 0 || ni >= GRID_W || nj < 0 || nj >= GRID_H) continue;
				if (beats(nj * GRID_W + ni, c, h)) beaten = true;	// Keep going: no early return
			}
			if (!beaten) out.push_back(c);
		}
	return out;
}

// An exactly flat top: what the tie-break is for. Real sand never ties exactly (see Step 0), so this cuts the
// noisy plateau flat at 139 mm by hand: every cell above that becomes the very same float. Then compares the
// real rule against the two rules without a tie-break, counting candidates on the flat top.
static void testExactTies(vector<float> h, const vector<Offset> &disk40) {
	const float cut = TERRAIN_BASE_MM + 139.0f;
	int tied = 0, lowestTied = -1;
	for (int idx = 0; idx < (int)h.size(); idx++)
		if (h[idx] >= cut) {
			h[idx] = cut;
			tied++;
			if (lowestTied < 0) lowestTied = idx;	// Index order: the first one found is the lowest index
		}

	// Candidates on the flat top under a given "n beats c" rule (full disk; only top cells are counted)
	auto topCandidates = [&](auto rule) {
		vector<int> out;
		for (int c = 0; c < (int)h.size(); c++) {
			if (h[c] != cut) continue;
			const glm::ivec2 p = TerrainGrid::cellOf(c);
			bool beaten = false;
			for (const Offset &o : disk40) {
				const glm::ivec2 n = p + glm::ivec2(o.di, o.dj);
				if (TerrainGrid::inGrid(n) && rule(TerrainGrid::cellIndex(n), c)) { beaten = true; break; }
			}
			if (!beaten) out.push_back(c);
		}
		return out;
	};
	const vector<int> withTieBreak = topCandidates([&](int n, int c) { return beats(n, c, h); });
	const vector<int> strictOnly = topCandidates([&](int n, int c) { return h[n] > h[c]; });
	const vector<int> equalBeats = topCandidates([&](int n, int c) { return h[n] >= h[c]; });

	const glm::ivec2 w = withTieBreak.empty() ? glm::ivec2(-1) : TerrainGrid::cellOf(withTieBreak[0]);
	const glm::ivec2 lo = TerrainGrid::cellOf(lowestTied);
	printf("\n--- exact ties: plateau cut flat at 139 mm, %d cells of exactly equal height ---\n", tied);
	printf("candidates on the flat top:  tie-break (real rule) %zu at (%d,%d)  |  '>' only %zu  |  '>=' %zu\n",
		   withTieBreak.size(), w.x, w.y, strictOnly.size(), equalBeats.size());
	printf("lowest-index flat cell: (%d,%d) (bottom row of the top, leftmost)\n", lo.x, lo.y);
	check(withTieBreak.size() == 1 && withTieBreak[0] == lowestTied,
		  "exact ties: the tie-break leaves exactly 1 candidate, the lowest-index flat cell");
	check((int)strictOnly.size() == tied, "exact ties: without the tie-break ('>' only) every flat cell is a candidate");
	check(equalBeats.empty(), "exact ties: with '>=' no flat cell is a candidate (the pile would get no summit)");
	check(findCandidates(h, GRID_W, GRID_H, disk40) == candidatesReference(h, disk40),
		  "exact ties: early return and nearest-first order give the same candidates as the reference");
}

// Same candidates, in the same order, with the same numbers
static bool sameCandidates(const vector<SummitCandidate> &a, const vector<SummitCandidate> &b) {
	if (a.size() != b.size()) return false;
	for (size_t k = 0; k < a.size(); k++)
		if (a[k].idx != b[k].idx || a[k].heightMm != b[k].heightMm || a[k].reliefMm != b[k].reliefMm) return false;
	return true;
}

// The expected summits per terrain (the handoff's table, plus edgepile and shoulder), checked on a list of summit
// cells, highest first. via names the code that produced the list, so a failure says which path broke.
static void checkSummitTable(const string &name, const vector<int> &summitIdx, const string &via) {
	const vector<glm::vec2> peaks = designedPeaks(name);
	auto nearPeak = [&](size_t s, int k) {
		return glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(summitIdx[s])), peaks[k]) <= 30.0f;
	};
	const size_t n = summitIdx.size();
	const string tag = "[" + via + "] " + name + ": ";
	if (name == "flat") check(n == 0, tag + "0 summits");
	if (name == "bump") check(n == 0, tag + "0 summits");
	if (name == "cone") check(n == 1 && nearPeak(0, 0), tag + "1 summit, at the tip");
	if (name == "plateau") check(n == 1 && nearPeak(0, 0), tag + "1 summit, on the flat top");
	if (name == "edgepile") check(n == 1 && nearPeak(0, 0), tag + "1 summit, on the wall");
	if (name == "piles20") check(n == 2 && nearPeak(0, 0) && nearPeak(1, 1), tag + "2 summits, the 110 mm one listed first");
	if (name == "piles10") check(n == 1 && nearPeak(0, 0), tag + "1 summit, the 110 mm peak");
	if (name == "shoulder")
		check(n == 1 && nearPeak(0, 0), tag + "1 summit, at the tip (the flank bump, 140 mm out, merges into it)");
	if (name == "ridge") {
		printf("%s%zu summit(s) along the crest (recorded, not checked); spacing:", tag.c_str(), n);
		vector<int> rows;
		for (int idx : summitIdx) rows.push_back(TerrainGrid::cellOf(idx).y);
		sort(rows.begin(), rows.end());
		for (size_t k = 1; k < rows.size(); k++) printf(" %.0f", (rows[k] - rows[k - 1]) * CELL_H_MM);
		printf(" mm\n");
	}
}

// The summit search on one terrain, step by step (Step 3: candidates; Step 4: relief; Step 5: merge), then
// through findSummits and the full result (Step 6)
void testSummits(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const vector<Offset> disk40 = diskOffsets(kSummitPeakRadiusMm, CELL_W_MM, CELL_H_MM, false);

	long long comparisons = 0;
	const auto start = chrono::steady_clock::now();
	const vector<int> cand = findCandidates(h, GRID_W, GRID_H, disk40, &comparisons);
	const double ms = chrono::duration<double, milli>(chrono::steady_clock::now() - start).count();

	// Two kinds of candidate: noise bumps on the floor (relief ~1 mm; Step 4 drops them), and peaks of the
	// shapes. 5 mm is far above the noise and far below any shape. Anything in between would be a bug.
	const float SHAPE_MM = 5.0f, FLOOR_MM = 1.0f;
	vector<int> onShape;
	int onFloor = 0, between = 0;
	vector<ascii::Marker> markers;
	for (int c : cand) {
		const float above = h[c] - TERRAIN_BASE_MM;
		if (above > SHAPE_MM) onShape.push_back(c);
		else if (fabs(above) <= FLOOR_MM) { onFloor++; markers.push_back({ c, 'o' }); }
		else between++;
	}
	for (int c : onShape) markers.push_back({ c, '^' });	// Last, so they win a shared character

	printf("\n=== summits: %s ===  ^ candidate on the shape, o candidate on the floor (noise)\n", name.c_str());
	printHeights(h, markers);
	const int cells = GRID_W * GRID_H;
	printf("%zu candidates: %zu on the shape, %d on the floor, %d in between\n", cand.size(), onShape.size(), onFloor, between);
	printf("comparisons: %lld (%.1f per cell, of up to %zu; brute force without early return ~%.1f M), %.2f ms\n",
		   comparisons, double(comparisons) / cells, disk40.size(), cells * disk40.size() / 1e6, ms);

	// Each candidate on the shape, with how far it is from the nearest peak the generator built
	const vector<glm::vec2> peaks = designedPeaks(name);
	for (int c : onShape) {
		const glm::ivec2 p = TerrainGrid::cellOf(c);
		float nearest = 1e9f;
		for (glm::vec2 d : peaks) nearest = min(nearest, glm::distance(TerrainGrid::cellCenterMM(p), d));
		printf("  candidate (%3d,%3d)  %+6.1f mm", p.x, p.y, h[c] - TERRAIN_BASE_MM);
		if (!peaks.empty()) printf("   %5.1f mm from the nearest designed peak", nearest);
		printf("\n");
	}

	check(between == 0, "every candidate is on the floor (within 1 mm of base sand) or on the shape (> 5 mm up)");
	if (name == "ridge") {
		// No expected count: a level crest is a row of near-ties, so the noise picks the candidates. Recorded only.
		printf("ridge: %zu candidates along the crest (recorded, not checked)\n", onShape.size());
	} else {
		// Each designed peak has exactly one candidate near it, and there are no others. Near = within 30 mm:
		// a cell or two on a pointed peak; anywhere on the plateau's ~26 mm-radius flat top.
		const float NEAR_MM = 30.0f;
		bool eachPeakOne = true;
		for (glm::vec2 d : peaks) {
			int near = 0;
			for (int c : onShape) near += glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)), d) <= NEAR_MM;
			eachPeakOne = eachPeakOne && near == 1;
		}
		check(onShape.size() == peaks.size() && eachPeakOne,
			  "exactly " + to_string(peaks.size()) + " candidate(s) on the shape, one at each designed peak");
	}
	check(cand == candidatesReference(h, disk40), "same candidates as the reference (whole disk, row order, no early return)");
	check(cand == findCandidates(h, GRID_W, GRID_H, disk40), "running it twice gives identical candidates");
	check(double(comparisons) / cells < 20.0, "a handful of comparisons per cell, not ~220 (early return works)");

	// ---- Step 4: relief ----
	const vector<Offset> disk150 = diskOffsets(kSummitReliefRadiusMm, CELL_W_MM, CELL_H_MM, true);
	vector<SummitCandidate> qualifying, rejected;
	splitByRelief(cand, h, disk150, GRID_W, GRID_H, qualifying, rejected);
	// Look up what the split decided for a candidate: its entry, and whether it qualified
	auto verdict = [&](int c) -> pair<SummitCandidate, bool> {
		for (const SummitCandidate &q : qualifying) if (q.idx == c) return { q, true };
		for (const SummitCandidate &r : rejected) if (r.idx == c) return { r, false };
		return { { c, h[c], -1.0f }, false };	// Missing from both lists: caught by the coverage check below
	};
	// An independent cross-check of reliefAt: the same minimum found the slow way, every cell in the box
	// kept if its center is within the radius
	auto reliefReference = [&](int c) {
		const glm::vec2 here = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c));
		float lowest = h[c];
		for (int idx = 0; idx < cells; idx++)
			if (glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx)), here) <= kSummitReliefRadiusMm)
				lowest = min(lowest, h[idx]);
		return h[c] - lowest;
	};

	printf("\n--- relief: height above the lowest cell within %.0f mm; kept if >= %.0f mm ---\n",
		   kSummitReliefRadiusMm, kSummitMinReliefMm);
	int keptOnShape = 0;
	bool matchesReference = true;
	float coneRelief = -1.0f, bumpRelief = -1.0f;
	for (int c : onShape) {
		const glm::ivec2 p = TerrainGrid::cellOf(c);
		const auto [sc, kept] = verdict(c);
		const float r = sc.reliefMm;
		keptOnShape += kept;
		matchesReference = matchesReference && r == reliefReference(c);
		if (name == "cone") coneRelief = r;
		if (name == "bump") bumpRelief = r;
		printf("  candidate (%3d,%3d)  height %+6.1f mm   lowest nearby %+6.1f mm   relief %5.1f mm   %s\n", p.x, p.y,
			   h[c] - TERRAIN_BASE_MM, h[c] - r - TERRAIN_BASE_MM, r, kept ? "KEPT" : "rejected");
	}
	float floorWorst = 0.0f;
	int keptOnFloor = 0;
	for (int c : cand) {
		if (h[c] - TERRAIN_BASE_MM > SHAPE_MM) continue;
		const auto [sc, kept] = verdict(c);
		floorWorst = max(floorWorst, sc.reliefMm);
		keptOnFloor += kept;
	}
	printf("  floor candidates: %zu, all with relief <= %.1f mm; %d kept\n", cand.size() - onShape.size(), floorWorst, keptOnFloor);
	printf("  split: %zu qualifying, %zu rejected\n", qualifying.size(), rejected.size());

	// The split's contract: every candidate lands in exactly one list, in the candidates' order
	vector<int> covered;
	for (const SummitCandidate &q : qualifying) covered.push_back(q.idx);
	for (const SummitCandidate &r : rejected) covered.push_back(r.idx);
	sort(covered.begin(), covered.end());
	check(covered == cand, "split: every candidate is in exactly one list (qualifying or rejected)");
	check(keptOnFloor == 0, "every floor (noise) candidate is rejected");
	check(matchesReference, "relief matches the slow version (every cell in the box within the radius)");
	if (name == "cone")
		check(coneRelief > 80.0f && coneRelief < 95.0f,
			  "cone: relief ~90 mm, not 120 (the 200 mm cone is wider than the 150 mm look-around)");
	if (name == "bump") check(bumpRelief > 45.0f && bumpRelief < 52.0f, "bump: relief ~50 mm, rejected");
	// Summits expected after the relief test, per terrain. Ridge: recorded only. Shoulder: 2 is the known
	// limitation (the flank bump passes relief); Step 5's merge then removes it.
	const vector<pair<string, int>> keptExpected = { { "flat", 0 }, { "cone", 1 }, { "bump", 0 }, { "piles20", 2 },
		{ "piles10", 2 }, { "plateau", 1 }, { "edgepile", 1 }, { "shoulder", 2 } };
	for (const auto &[terrain, expected] : keptExpected)
		if (name == terrain)
			check(keptOnShape == expected, to_string(expected) + " candidate(s) kept" +
										   (name == "shoulder" ? " (known limitation: the flank bump passes; Step 5's merge removes it)" : "") +
										   (name == "piles10" ? " (both pass; Step 5's merge removes the shorter)" : ""));
	if (name == "ridge") printf("ridge: %d of %zu crest candidates kept (recorded, not checked)\n", keptOnShape, onShape.size());

	// ---- Step 5: merge ----
	vector<SummitCandidate> summits, merged;
	mergeNearby(qualifying, GRID_W, CELL_W_MM, CELL_H_MM, summits, merged);
	auto mmBetween = [](int a, int b) {
		return glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(a)), TerrainGrid::cellCenterMM(TerrainGrid::cellOf(b)));
	};

	printf("\n--- merge: summits closer than %.0f mm merge into the higher ---\n", kSummitMergeRadiusMm);
	printf("^ summit, x merged into a higher summit, o rejected for low relief\n");
	vector<ascii::Marker> finalMarkers;
	for (const SummitCandidate &r : rejected) finalMarkers.push_back({ r.idx, 'o' });
	for (const SummitCandidate &m : merged) finalMarkers.push_back({ m.idx, 'x' });
	for (const SummitCandidate &s : summits) finalMarkers.push_back({ s.idx, '^' });
	printHeights(h, finalMarkers);
	for (size_t k = 0; k < summits.size(); k++) {
		const glm::ivec2 p = TerrainGrid::cellOf(summits[k].idx);
		printf("  summit %zu: (%3d,%3d)  height %+6.1f mm   relief %5.1f mm\n", k + 1, p.x, p.y,
			   summits[k].heightMm - TERRAIN_BASE_MM, summits[k].reliefMm);
	}
	for (const SummitCandidate &m : merged) {
		// Which kept summit absorbed it: the nearest one (it is within the merge radius of at least one)
		size_t by = 0;
		for (size_t k = 1; k < summits.size(); k++)
			if (mmBetween(m.idx, summits[k].idx) < mmBetween(m.idx, summits[by].idx)) by = k;
		const glm::ivec2 p = TerrainGrid::cellOf(m.idx);
		printf("  merged:   (%3d,%3d)  height %+6.1f mm   relief %5.1f mm   -> %.0f mm from summit %zu\n", p.x, p.y,
			   m.heightMm - TERRAIN_BASE_MM, m.reliefMm, mmBetween(m.idx, summits[by].idx), by + 1);
	}

	// Output contract: highest first, and no two summits closer than the merge radius
	bool highestFirst = true, spread = true;
	for (size_t a = 0; a < summits.size(); a++)
		for (size_t b = a + 1; b < summits.size(); b++) {
			if (summits[b].heightMm > summits[a].heightMm) highestFirst = false;
			if (mmBetween(summits[a].idx, summits[b].idx) < kSummitMergeRadiusMm) spread = false;
		}
	check(highestFirst, "summits are listed highest first");
	check(spread, "no two summits are closer than the merge radius");

	vector<int> stepIdx;
	for (const SummitCandidate &s : summits) stepIdx.push_back(s.idx);
	checkSummitTable(name, stepIdx, "step by step");

	// The whole pipeline again from scratch: same summits, same order
	vector<SummitCandidate> q2, r2, s2, m2;
	splitByRelief(findCandidates(h, GRID_W, GRID_H, disk40), h, disk150, GRID_W, GRID_H, q2, r2);
	mergeNearby(q2, GRID_W, CELL_W_MM, CELL_H_MM, s2, m2);
	check(sameCandidates(s2, summits), "running the whole search twice gives identical summits, in the same order");

	// ---- Step 6: findSummits, and summits in the full result ----
	SummitDebug dbg;
	auto t0 = chrono::steady_clock::now();
	const vector<Summit> found = findSummits(h, GRID_W, GRID_H, CELL_W_MM, CELL_H_MM, &dbg);
	const double findMs = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();
	t0 = chrono::steady_clock::now();
	const shared_ptr<const ResortAnalysis> result = buildResortAnalysis(h, 0, nullptr);
	const double buildMs = chrono::duration<double, milli>(chrono::steady_clock::now() - t0).count();

	printf("\n--- through findSummits and buildResortAnalysis ---\n");
	printf("time: findSummits (Phase 4 alone) %.2f ms; buildResortAnalysis (Phases 3 to 5) %.2f ms\n", findMs, buildMs);
	for (size_t k = 0; k < result->summits.size(); k++) {
		const Summit &s = result->summits[k];
		const glm::ivec2 p = TerrainGrid::cellOf(s.idx);
		printf("  result summit %zu: cell (%3d,%3d) at (%5.1f, %5.1f) mm   height %+6.1f mm   relief %5.1f mm\n", k + 1,
			   p.x, p.y, s.xMm, s.yMm, s.heightMm - TERRAIN_BASE_MM, s.reliefMm);
	}
	printf("  result debug: %zu rejected for low relief, %zu merged\n", result->debug.summits.lowRelief.size(),
		   result->debug.summits.merged.size());

	// findSummits must be exactly Steps 3-5 chained: same summits (as Summit) and same leftovers
	auto sameSummits = [](const vector<Summit> &a, const vector<SummitCandidate> &b) {
		if (a.size() != b.size()) return false;
		for (size_t k = 0; k < a.size(); k++)
			if (a[k].idx != b[k].idx || a[k].heightMm != b[k].heightMm || a[k].reliefMm != b[k].reliefMm) return false;
		return true;
	};
	check(sameSummits(found, summits), "findSummits gives the same summits, in the same order, as Steps 3-5 one by one");
	check(sameCandidates(dbg.lowRelief, rejected) && sameCandidates(dbg.merged, merged),
		  "findSummits' debug lists are the step-by-step low-relief and merged candidates");
	bool positions = true;
	for (const Summit &s : found) {
		const glm::vec2 c = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(s.idx));
		positions = positions && s.xMm == c.x && s.yMm == c.y;
	}
	check(positions, "each summit's (xMm, yMm) is its cell's center (TerrainGrid::cellCenterMM)");

	// And through the full entry point the app calls: the same table, checked on the result itself
	vector<int> resultIdx;
	for (const Summit &s : result->summits) resultIdx.push_back(s.idx);
	checkSummitTable(name, resultIdx, "buildResortAnalysis");
	check(sameSummits(result->summits, summits) && sameCandidates(result->debug.summits.lowRelief, rejected) &&
		  sameCandidates(result->debug.summits.merged, merged),
		  "buildResortAnalysis carries findSummits' summits and debug lists unchanged");
	const shared_ptr<const ResortAnalysis> again = buildResortAnalysis(h, 0, nullptr);
	check(sameSummits(again->summits, summits), "building the result twice gives identical summits");
	// ~3-5 ms in the (unoptimized) Debug build. The bound has headroom so a busy machine doesn't fail it at random;
	// it is there to catch an accidental slowdown of 10x, not to measure speed.
	if (name == "cone") check(findMs < 10.0, "cone: Phase 4 takes a few ms at most (here " + to_string(findMs) + " ms)");

	if (name == "plateau") testExactTies(h, disk40);
}

// The merge on hand-made candidates, to pin down its ordering rules on cases the terrains don't isolate
void testMerge() {
	cout << "\n=== merge rules (radius " << kSummitMergeRadiusMm << " mm) ===\n";
	auto at = [](int i, int j, float heightAbove) {
		return SummitCandidate{ TerrainGrid::cellIndex(glm::ivec2(i, j)), TERRAIN_BASE_MM + heightAbove, 99.0f };
	};
	auto run = [](const vector<SummitCandidate> &in, vector<SummitCandidate> &kept, vector<SummitCandidate> &merged) {
		mergeNearby(in, GRID_W, CELL_W_MM, CELL_H_MM, kept, merged);
	};
	vector<SummitCandidate> kept, merged;

	// A close pair (10 cells = 47 mm), given lower one first: the higher survives anyway
	const SummitCandidate A = at(50, 64, 100), B = at(60, 64, 95);
	run({ B, A }, kept, merged);
	check(kept.size() == 1 && kept[0].idx == A.idx && merged.size() == 1 && merged[0].idx == B.idx,
		  "close pair, lower one listed first: the higher one is kept");

	// A chain: P - Q 21 cells (99 mm), Q - R 99 mm, P - R 198 mm. Q is merged into P; R is NOT merged into Q,
	// because Q was dropped and dropped candidates don't block anything. So P and R both stay.
	const SummitCandidate P = at(40, 64, 100), Q = at(61, 64, 95), R = at(82, 64, 90);
	run({ R, Q, P }, kept, merged);
	check(kept.size() == 2 && kept[0].idx == P.idx && kept[1].idx == R.idx && merged.size() == 1 && merged[0].idx == Q.idx,
		  "chain P > Q > R, 99 mm apart each: P and R kept (R is 198 mm from P; dropped Q blocks nothing)");

	// Exact height ties: the lower index wins a close pair, and far-apart ties come out in index order
	const SummitCandidate T1 = at(50, 64, 100), T2 = at(55, 64, 100);		// 24 mm apart, T1 has the lower index
	run({ T2, T1 }, kept, merged);
	check(kept.size() == 1 && kept[0].idx == T1.idx, "close exact tie: the lower index is kept, whatever the input order");
	const SummitCandidate F1 = at(20, 30, 100), F2 = at(140, 100, 100);	// Far apart, same height
	run({ F2, F1 }, kept, merged);
	check(kept.size() == 2 && kept[0].idx == F1.idx && kept[1].idx == F2.idx,
		  "far-apart exact tie: both kept, listed by index (output order never depends on input order)");

	run({}, kept, merged);
	check(kept.empty() && merged.empty(), "no qualifying candidates: no summits");
}
