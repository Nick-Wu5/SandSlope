// resort_test, Phase 3: bases. The drainage flood from the border, the edge outlet scores, choosing bases
// (hysteresis, matching, result swap), and the base regions.

#include "suites/suites.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <string>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/terrain_grid.hpp"
#include "support/ascii_view.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

void testFlood(const string &name, bool withPrint) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	if (withPrint) synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);

	const vector<int> label = floodFromBorder(h);
	const vector<int> again = floodFromBorder(h);

	printf("\n=== flood: %s%s ===  (letter = side of the box each cell drains out of)\n", name.c_str(),
		   withPrint ? " + fingerprint" : "");
	ascii::printLabels(label, GRID_W, GRID_H, [](int b) { return b < 0 ? '?' : ringSide(b); });

	int perSide[4] = { 0, 0, 0, 0 }, unlabeled = 0;
	for (int b : label) {
		if (b < 0) { unlabeled++; continue; }
		perSide[string("LTRB").find(ringSide(b))]++;
	}
	printf("cells per side: L %d  T %d  R %d  B %d\n", perSide[0], perSide[1], perSide[2], perSide[3]);
	check(unlabeled == 0, "every cell has a label");
	check(label == again, "running the flood twice gives an identical label array");

	using glm::ivec2;
	auto sideAt = [&](int i, int j) { return ringSide(label[TerrainGrid::cellIndex(ivec2(i, j))]); };

	if (name == "cone") {
		// Grow a square around the peak until it contains all four sides: that's how far from the peak
		// the four drainage regions meet. On a cone they should meet at the tip. Water runs to one of the
		// 8 neighbors, so region borders are staircases and the meeting point is blurred by a few cells.
		const int peak = int(max_element(h.begin(), h.end()) - h.begin());
		const ivec2 p = TerrainGrid::cellOf(peak);
		int r = 0;
		for (; r < GRID_H; r++) {
			set<char> sides;
			for (int j = max(0, p.y - r); j <= min(GRID_H - 1, p.y + r); j++)
				for (int i = max(0, p.x - r); i <= min(GRID_W - 1, p.x + r); i++)
					sides.insert(sideAt(i, j));
			if (sides.size() == 4) break;
		}
		printf("peak at cell (%d,%d); all four sides appear within %d cells (%.0f mm) of it\n", p.x, p.y, r, r * CELL_W_MM);
		check(r <= 5, "cone: the four drainage regions meet at the peak (within 5 cells, ~24 mm)");
	}
	if (name == "ridge") {
		// The crest is the box's center line, between cells 79 and 80. Water on a flank runs down to the
		// flat apron at its foot, and the apron (flat, so its noise decides) may carry it to the left/right edge
		// or along to the top/bottom edge. Either way it must leave the box on its own side of the crest:
		// no ridge cell may have an outlet on the far side. Cells within a cell of the crest may go either way.
		const int crestLeft = GRID_W / 2 - 1, crestRight = GRID_W / 2;
		const vector<int> ring = perimeterRing();
		int ridgeCells = 0, crossed = 0;
		for (int idx = 0; idx < GRID_W * GRID_H; idx++) {
			if (h[idx] < TERRAIN_BASE_MM + 5.0f) continue;		// Only cells on the ridge itself
			const int x = TerrainGrid::cellOf(idx).x;
			if (x >= crestLeft && x <= crestRight) continue;	// On the crest: either side is fine
			const int outletX = TerrainGrid::cellOf(ring[label[idx]]).x;
			ridgeCells++;
			const bool leftCellOutletRight = x < crestLeft && outletX > crestRight;
			const bool rightCellOutletLeft = x > crestRight && outletX < crestLeft;
			if (leftCellOutletRight || rightCellOutletLeft) crossed++;
		}
		printf("%d ridge cells off the crest; %d of them drain out on the far side of the crest\n", ridgeCells, crossed);
		check(ridgeCells > 0 && crossed == 0, "ridge: the divide runs along the crest (no cell drains across it)");
	}
	if (name == "crater") {
		// Cells well inside the rim (crest at 130 mm) are in the bowl. The bowl fills like a lake and spills
		// over its rim. This rim is level to within the flood tolerance all the way round, so the lake spills
		// at many points and its cells split among many outlets; that's fine, as bowls never become bases.
		// What must hold: every bowl cell drains out somewhere (the crater only checks nothing breaks).
		const float BOWL_RADIUS_MM = 100.0f;
		set<int> bowlLabels;
		for (int idx = 0; idx < GRID_W * GRID_H; idx++) {
			ivec2 c = TerrainGrid::cellOf(idx);
			float dx = (c.x + 0.5f) * CELL_W_MM - 0.5f * PROJ_WIDTH_MM, dy = (c.y + 0.5f) * CELL_H_MM - 0.5f * PROJ_HEIGHT_MM;
			if (hypot(dx, dy) < BOWL_RADIUS_MM) bowlLabels.insert(label[idx]);
		}
		const int b = *bowlLabels.begin();
		const ivec2 outlet = TerrainGrid::cellOf(perimeterRing()[b]);
		printf("bowl cells carry %zu label(s); first: ring cell %d = cell (%d,%d) on side %c\n",
			   bowlLabels.size(), b, outlet.x, outlet.y, ringSide(b));
		check(b >= 0, "crater: every bowl cell drains out over the box edge");
	}
}

// Score of every window center along the ring, one line per side, one character per 4 ring cells,
// shaded relative to the best score: shows where along the border the sand drains out
static void printScoreProfile(const vector<float> &score) {
	const string shades = " .:-=+*#%@";
	const float best = *max_element(score.begin(), score.end());
	const int sideStart[5] = { 0, GRID_H, GRID_H + GRID_W - 1, 2 * GRID_H + GRID_W - 2, (int)score.size() };
	const char *sideName[4] = { "L (bottom->top)", "T (left->right)", "R (top->bottom)", "B (right->left)" };
	printf("window score along the ring (shade relative to the best, %.0f cm^3):\n", best);
	for (int s = 0; s < 4; s++) {
		string line;
		for (int c = sideStart[s]; c < sideStart[s + 1]; c += 4) {
			float top = 0.0f;
			for (int k = c; k < min(c + 4, sideStart[s + 1]); k++) top = max(top, score[k]);
			int level = best > 0.0f ? int(top / best * (shades.size() - 1) + 0.5f) : 0;
			line += shades[level];
		}
		printf("  %-16s |%s|\n", sideName[s], line.c_str());
	}
}

void testScore(const string &name, bool withPrint) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	if (withPrint) synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);

	const vector<int> label = floodFromBorder(h);
	const vector<int> ring = perimeterRing();
	const vector<OutletCandidate> cand = scoreOutlets(h, label);

	printf("\n=== outlet scores: %s%s ===\n", name.c_str(), withPrint ? " + fingerprint" : "");
	printScoreProfile(windowScores(h, label));
	for (int k = 0; k < (int)cand.size(); k++) {
		const OutletCandidate &c = cand[k];
		const glm::ivec2 o = TerrainGrid::cellOf(c.outletIdx);
		const int ringIdx = int(find(ring.begin(), ring.end(), c.outletIdx) - ring.begin());
		printf("candidate %d: %8.1f cm^3   outlet cell (%3d,%3d) side %c, %.1f mm above base   window ring %d..%d\n",
			   k + 1, c.scoreCm3, o.x, o.y, ringSide(ringIdx), h[c.outletIdx] - TERRAIN_BASE_MM, c.windowStart, c.windowEnd);
	}
	printf("second / first = %.2f\n", cand[1].scoreCm3 / cand[0].scoreCm3);

	// Same input, same candidates: the base must not jump between rebuilds of an unchanged sandbox
	const vector<OutletCandidate> again = scoreOutlets(h, floodFromBorder(h));
	check(again[0].outletIdx == cand[0].outletIdx && again[1].outletIdx == cand[1].outletIdx &&
		  again[0].scoreCm3 == cand[0].scoreCm3 && again[1].scoreCm3 == cand[1].scoreCm3,
		  "rerunning gives the same candidates and scores");

	const glm::ivec2 o1 = TerrainGrid::cellOf(cand[0].outletIdx), o2 = TerrainGrid::cellOf(cand[1].outletIdx);
	if (name == "flat") {
		// Only noise stands above the outlets: ~1 mm over ~2000 cells is tens of cm^3, against ~1200 for the cone
		check(cand[0].scoreCm3 < 100.0f, "flat: every score is near 0 (best under 100 cm^3)");
	}
	if (name == "cone") {
		// A centered pile drains about equally to the top and bottom edges (the long sides), so both
		// candidates are strong and sit on opposite edges. Base 2 for a central pile is expected (Step 5).
		const bool opposite = (o1.y == 0 && o2.y == GRID_H - 1) || (o1.y == GRID_H - 1 && o2.y == 0);
		check(opposite && cand[0].scoreCm3 > 1000.0f, "cone: strong candidates on the top and bottom edges");
	}
	if (name == "ridge") {
		// One candidate on each side of the crest (between cells 79 and 80), both strong
		const bool split = (o1.x < GRID_W / 2 - 1 && o2.x > GRID_W / 2) || (o2.x < GRID_W / 2 - 1 && o1.x > GRID_W / 2);
		check(split && cand[1].scoreCm3 >= 0.5f * cand[0].scoreCm3,
			  "ridge: two strong candidates, one on each side of the crest");
	}
}

// Base choice: the hysteresis rule on its own, the "same base" match, each terrain, and the result swap
void testBases() {
	cout << "\n=== keepBase2 (score1 = 100) ===\n";
	struct Row { float score2; bool wasPresent; bool expected; };
	for (Row r : { Row{ 50, false, true }, Row{ 35, false, false }, Row{ 35, true, true }, Row{ 20, true, false } }) {
		bool got = keepBase2(100.0f, r.score2, r.wasPresent);
		check(got == r.expected, "score2 " + to_string(int(r.score2)) + ", wasPresent " + (r.wasPresent ? "true " : "false") +
								 " -> " + (got ? "true" : "false"));
	}

	cout << "\n=== hadBaseNear (match radius " << kBaseMatchRadiusMm << " mm) ===\n";
	auto cell = [](int x, int y) { return TerrainGrid::cellIndex(glm::ivec2(x, y)); };
	ResortAnalysis prev;
	prev.bases.push_back({ cell(0, 64), 500.0f, {} });
	check(!hadBaseNear(nullptr, cell(0, 64)), "no previous result: nothing was there");
	check(hadBaseNear(&prev.bases, cell(0, 70)), "6 cells (28 mm) from last rebuild's base: same base");
	check(!hadBaseNear(&prev.bases, cell(0, 80)), "16 cells (75 mm) from last rebuild's base: a new one");

	// Build a terrain's result from scratch (no previous result) and describe its bases
	const vector<int> ring = perimeterRing();
	auto build = [&](const string &name, bool withPrint) {
		vector<float> h;
		synth::byName(name, h);
		if (withPrint) {
			// One print on the east face (drains right, away from both bases) and one on the south face,
			// which drains into base 1's window, so the print really lands in sand that gets scored
			synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);
			synth::addFingerprint(h, 0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM - 100.0f);
		}
		auto result = buildResortAnalysis(h, 0, nullptr);
		printf("\n=== bases: %s%s ===  %zu base(s)\n", name.c_str(), withPrint ? " + 2 fingerprints" : "", result->bases.size());
		for (size_t k = 0; k < result->bases.size(); k++) {
			const Base &b = result->bases[k];
			const glm::ivec2 o = TerrainGrid::cellOf(b.outletIdx);
			const int ringIdx = int(find(ring.begin(), ring.end(), b.outletIdx) - ring.begin());
			printf("  base %zu: outlet (%3d,%3d) side %c, %7.1f cm^3", k + 1, o.x, o.y, ringSide(ringIdx), b.scoreCm3);
			if (k == 1) printf("   (%.0f%% of base 1)", 100.0f * b.scoreCm3 / result->bases[0].scoreCm3);
			printf("\n");
		}
		return result;
	};
	auto onBorder = [](int idx) { glm::ivec2 c = TerrainGrid::cellOf(idx); return c.x == 0 || c.y == 0 || c.x == GRID_W - 1 || c.y == GRID_H - 1; };

	auto flat = build("flat", false);
	check(flat->bases.empty(), "flat: no bases");

	auto cone = build("cone", false);
	check(!cone->bases.empty() && cone->bases.size() <= 2 && onBorder(cone->bases[0].outletIdx),
		  "cone: 1-2 bases, on edges (a central pile may get one on each long side)");

	auto ridge = build("ridge", false);
	bool split = ridge->bases.size() == 2;
	if (split) {
		int x1 = TerrainGrid::cellOf(ridge->bases[0].outletIdx).x, x2 = TerrainGrid::cellOf(ridge->bases[1].outletIdx).x;
		split = (x1 < GRID_W / 2 - 1 && x2 > GRID_W / 2) || (x2 < GRID_W / 2 - 1 && x1 > GRID_W / 2);
	}
	check(split, "ridge: 2 bases, on opposite sides of the crest");

	auto printed = build("cone", true);
	bool same = printed->bases.size() == cone->bases.size();
	for (size_t k = 0; same && k < cone->bases.size(); k++)
		same = printed->bases[k].outletIdx == cone->bases[k].outletIdx &&
			   fabs(printed->bases[k].scoreCm3 - cone->bases[k].scoreCm3) <= 0.02f * cone->bases[k].scoreCm3;
	check(same, "cone + fingerprint: same outlet cells as the cone, scores within 2%");

	auto crater = build("crater", false);
	bool edgesOnly = !crater->bases.empty() && crater->bases.size() <= 2;
	for (const Base &b : crater->bases) edgesOnly = edgesOnly && onBorder(b.outletIdx);
	check(edgesOnly, "crater: 1-2 bases, all on edges (none inside the bowl)");

	cout << "\n=== result swap ===\n";
	// The holder replaces its pointer in one assignment; a reader holding the old result keeps it alive
	vector<float> h;
	synth::byName("ridge", h);
	shared_ptr<const ResortAnalysis> current = buildResortAnalysis(h, 1, nullptr);
	shared_ptr<const ResortAnalysis> reader = current;			// e.g. a skier still on the old runs
	current = buildResortAnalysis(h, 2, current);				// Rebuild with the previous result
	check(reader->version == 1 && current->version == 2, "old result still readable after the swap");
	bool sameBases = reader->bases.size() == current->bases.size();
	for (size_t k = 0; sameBases && k < reader->bases.size(); k++)
		sameBases = reader->bases[k].outletIdx == current->bases[k].outletIdx;
	check(sameBases, "rebuilding unchanged sand gives the same bases");
}

// Base regions: the full box with regions marked, a full-resolution close-up of each base, and checks
void testRegion(const string &name, bool withPrint) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	if (withPrint) synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);
	auto result = buildResortAnalysis(h, 0, nullptr);
	const vector<int> &label = result->debug.label;
	const vector<OutletCandidate> cand = scoreOutlets(h, label);	// For each base's window

	printf("\n=== base regions: %s%s ===  %zu base(s); region cells shown as the base number\n", name.c_str(),
		   withPrint ? " + fingerprint" : "", result->bases.size());
	vector<int> code(h.size(), 0);		// 0 = no base, k = in base k's region
	for (size_t k = 0; k < result->bases.size(); k++)
		for (int idx : result->bases[k].cells) code[idx] = int(k) + 1;
	const string shades = " .:-=+*#%@";
	vector<int> show(h.size());			// Base number, or (negative) the height shade underneath
	for (size_t idx = 0; idx < h.size(); idx++) {
		int level = int((h[idx] - (TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM)) / (TERRAIN_MAX_HEIGHT_MM - TERRAIN_BASE_MM + TERRAIN_DIG_DEPTH_MM) * 10);
		show[idx] = code[idx] ? code[idx] : -1 - clamp(level, 0, 9);
	}
	ascii::printLabels(show, GRID_W, GRID_H, [&](int v) { return v > 0 ? char('0' + v) : shades[-1 - v]; });

	for (size_t k = 0; k < result->bases.size(); k++) {
		const Base &b = result->bases[k];
		const OutletCandidate &c = cand[0].outletIdx == b.outletIdx ? cand[0] : cand[1];
		const glm::ivec2 o = TerrainGrid::cellOf(b.outletIdx);
		const glm::vec2 oMM = TerrainGrid::cellCenterMM(o);

		// Close-up, one character per cell, top row first
		const glm::vec2 center = regionCenterMM(b.cells);
		const int centerIdx = cellAtMM(center.x, center.y);	// The cell the Resort view's dot sits on
		printf("\nbase %zu close-up around outlet (%d,%d): O outlet, # region, C center (the view's dot), and inside the\n"
			   "  %.0f mm radius but left out:\n"
			   "  s too steep (>= %.0f deg, beyond %.0f mm of the wall), w drains outside this base's window, + qualifies but cut off;\n"
			   "  . beyond the radius\n",
			   k + 1, o.x, o.y, kBaseRadiusMm, kBaseMaxSlopeDeg, kBaseEdgeSlackMm);
		for (int y = min(GRID_H - 1, o.y + 15); y >= max(0, o.y - 15); y--) {
			string line = "  ";
			for (int x = max(0, o.x - 25); x <= min(GRID_W - 1, o.x + 25); x++) {
				const int idx = TerrainGrid::cellIndex(glm::ivec2(x, y));
				char ch = '.';
				if (idx == centerIdx) ch = 'C';
				else if (idx == b.outletIdx) ch = 'O';
				else if (code[idx] == int(k) + 1) ch = '#';
				else if (glm::distance(TerrainGrid::cellCenterMM(glm::ivec2(x, y)), oMM) <= kBaseRadiusMm) {
					if (!baseSlopeOk(h, idx)) ch = 's';
					else if (!inRingWindow(label[idx], c.windowStart, c.windowEnd)) ch = 'w';
					else ch = '+';
				}
				line += ch;
			}
			cout << line << '\n';
		}

		// Every region cell obeys the rules (the outlet is exempt from the slope limit)
		bool rules = !b.cells.empty() && b.cells[0] == b.outletIdx;
		int edgeLow = INT32_MAX, edgeHigh = INT32_MIN;	// Extent along the outlet's edge, in cells
		for (int idx : b.cells) {
			const glm::ivec2 p = TerrainGrid::cellOf(idx);
			rules = rules && glm::distance(TerrainGrid::cellCenterMM(p), oMM) <= kBaseRadiusMm &&
					inRingWindow(label[idx], c.windowStart, c.windowEnd) &&
					(idx == b.outletIdx || baseSlopeOk(h, idx));
			const bool sameEdge = (o.y == 0 || o.y == GRID_H - 1) ? p.y == o.y : p.x == o.x;
			const int along = (o.y == 0 || o.y == GRID_H - 1) ? p.x : p.y;
			if (sameEdge) { edgeLow = min(edgeLow, along); edgeHigh = max(edgeHigh, along); }
		}
		const float edgeSpanMM = (edgeHigh - edgeLow + 1) * ((o.y == 0 || o.y == GRID_H - 1) ? CELL_W_MM : CELL_H_MM);
		printf("base %zu: %zu cells (%.0f cm^2), runs %.0f mm along the edge; center (%.0f, %.0f) mm, %.0f mm from the outlet\n",
			   k + 1, b.cells.size(), b.cells.size() * CELL_W_MM * CELL_H_MM / 100.0f, edgeSpanMM, center.x, center.y,
			   glm::distance(center, oMM));
		check(rules, "base " + to_string(k + 1) + ": region starts at the outlet; every cell passes the slope test (or is by the wall), within radius, in the window");
		check(edgeSpanMM >= kBaseRadiusMm, "base " + to_string(k + 1) + ": region is an apron along the edge (spans >= the radius)");
		check(code[centerIdx] == int(k) + 1, "base " + to_string(k + 1) + ": center (the view's dot) lies on the region");
	}
}
