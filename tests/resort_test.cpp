// Standalone tests for the resort analysis (Phase 3+), on synthetic terrain: no Kinect, GL or window.
//
//   ./build/resort_test terrain <flat|cone|ridge|crater|all> [+print]   show synthetic terrains
//   ./build/resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>
//                                                                       summit test terrains (summits = all of them)
//   ./build/resort_test disk                                            circular neighborhoods for the summit search
//   ./build/resort_test summits <name|all>                              summit search on a summit terrain (all = every one)
//   ./build/resort_test merge                                           summit merge rules on hand-made candidates
//   ./build/resort_test labels                                          orientation check for the label printer
//   ./build/resort_test flood <flat|cone|ridge|crater|all> [+print]     drainage labels from the border flood
//   ./build/resort_test score <flat|cone|ridge|crater|all> [+print]     edge outlet candidates and window scores
//   ./build/resort_test bases                                           choosing bases, hysteresis, result swap
//   ./build/resort_test region <flat|cone|ridge|crater|all> [+print]    base regions (aprons at the outlets)
//   ./build/resort_test slope                                           slope helper on known flank angles
//   ./build/resort_test pq                                              min-priority queue order and tie-break
//   ./build/resort_test grid                                            8-neighbor and perimeter ring helpers
//
// Each check prints PASS or FAIL; the exit code is the number of failures.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>
#include "ascii_view.hpp"
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/summits.hpp"
#include "synth_terrain.hpp"
#include "analysis/terrain_grid.hpp"

using namespace std;

static int failures = 0;

static void check(bool ok, const string &what) {
	cout << (ok ? "  PASS  " : "  FAIL  ") << what << '\n';
	if (!ok) failures++;
}

// Same height range the terrain shader displays: deepest dig .. tallest pile
static void printHeights(const vector<float> &h, const vector<ascii::Marker> &markers = {}) {
	ascii::printHeights(h, GRID_W, GRID_H, TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM, TERRAIN_MAX_HEIGHT_MM, markers);
}

// The terrains the summit tests (Phase 4) run on, in the order "terrain summits" shows them
static const vector<string> SUMMIT_TERRAINS = { "flat", "cone", "bump", "piles20", "piles10", "plateau",
												"ridge", "edgepile", "shoulder" };

// Cell containing the point (xMM, yMM), measured from the bottom-left corner of the box
static int cellAtMM(float xMM, float yMM) {
	return TerrainGrid::cellIndex(glm::ivec2(int(xMM / CELL_W_MM), int(yMM / CELL_H_MM)));
}

// Where each synthetic terrain's peaks were placed by its generator (mm from the bottom-left corner), so the
// tests can compare what they find against what was built. Must match synth_terrain.cpp. None for flat, ridge
// (its crest is a line) and crater (a ring).
static vector<glm::vec2> designedPeaks(const string &name) {
	const float cx = 0.5f * PROJ_WIDTH_MM, cy = 0.5f * PROJ_HEIGHT_MM;
	if (name == "cone" || name == "bump" || name == "plateau") return { { cx, cy } };
	if (name == "piles20") return { { cx - 100.0f, cy }, { cx + 100.0f, cy } };	// Tall, short
	if (name == "piles10") return { { cx - 50.0f, cy }, { cx + 50.0f, cy } };
	if (name == "edgepile") return { { 0.0f, cy } };
	if (name == "shoulder") return { { cx, cy }, { cx + 140.0f, cy } };			// Cone tip, flank bump
	return {};
}

// Heights along the middle row, every 10th cell, to read exact numbers off a cross-section
static void printMiddleRow(const vector<float> &h) {
	const int j = GRID_H / 2;
	printf("middle row (j = %d), height above base sand in mm, every 10th cell:\n  ", j);
	for (int i = 0; i < GRID_W; i += 10) printf("%6d", i);
	printf("   <- cell i\n  ");
	for (int i = 0; i < GRID_W; i += 10) printf("%6.1f", h[j * GRID_W + i] - TERRAIN_BASE_MM);
	printf("\n");
}

// Where the fingerprint goes with +print: on the cone's (or ridge's) east flank, on the middle row
static const float PRINT_X_MM = 0.5f * PROJ_WIDTH_MM + 100.0f;
static const float PRINT_Y_MM = 0.5f * PROJ_HEIGHT_MM;

static void showTerrain(const string &name, bool withPrint) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	if (withPrint) synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);

	auto [lo, hi] = minmax_element(h.begin(), h.end());
	const float lowAbove = *lo - TERRAIN_BASE_MM, highAbove = *hi - TERRAIN_BASE_MM;
	printf("\n=== %s%s ===  (%dx%d cells, %.3f x %.3f mm each)\n", name.c_str(), withPrint ? " + fingerprint" : "",
		   GRID_W, GRID_H, CELL_W_MM, CELL_H_MM);
	printf("relative to base sand (%.0f mm): lowest %+.1f mm, highest %+.1f mm\n", TERRAIN_BASE_MM, lowAbove, highAbove);

	// Markers: o where the generator put each peak, ^ on the highest cell. ^ comes last, so it wins where
	// the two share a character (on a single peak they should)
	const int highest = int(hi - h.begin());
	const glm::ivec2 hc = TerrainGrid::cellOf(highest);
	vector<ascii::Marker> markers;
	for (glm::vec2 p : designedPeaks(name)) markers.push_back({ cellAtMM(p.x, p.y), 'o' });
	markers.push_back({ highest, '^' });
	printHeights(h, markers);
	printf("markers: ^ highest cell (%d,%d) at %+.1f mm", hc.x, hc.y, highAbove);
	for (glm::vec2 p : designedPeaks(name)) {
		const glm::ivec2 c = TerrainGrid::cellOf(cellAtMM(p.x, p.y));
		printf(";  o designed peak (%d,%d) at %+.1f mm", c.x, c.y, h[cellAtMM(p.x, p.y)] - TERRAIN_BASE_MM);
	}
	printf("\n");
	printMiddleRow(h);

	// Sanity checks on the shape sizes. Cell centers never land exactly on the box center (the grid has an
	// even number of cells), so peaks come out slightly under their nominal height; NOISE allows for the
	// +-0.5 mm surface noise on the shapes.
	const float NOISE = 0.5f;
	if (name == "flat")
		check(lowAbove >= -1.0f && highAbove <= 1.0f, "flat stays within +-1 mm of base sand");
	if (name == "cone")
		check(highAbove > 115.0f && highAbove <= 120.0f + NOISE, "cone peak is ~120 mm");
	if (name == "ridge") {
		float bottomMax = *max_element(h.begin(), h.begin() + GRID_W);
		float topMax = *max_element(h.end() - GRID_W, h.end());
		check(highAbove > 95.0f && highAbove <= 100.0f + NOISE, "ridge crest is ~100 mm");
		check(*hi - bottomMax <= 2 * NOISE && *hi - topMax <= 2 * NOISE, "ridge crest reaches both the bottom and top edges");
	}
	if (name == "crater") {
		check(lowAbove < -25.0f && lowAbove >= -30.0f - NOISE, "crater bowl bottom is ~30 mm below base sand");
		check(highAbove > 95.0f && highAbove <= 100.0f + NOISE, "crater rim is ~100 mm");
	}

	// Summit terrains. The steep piles (up to ~0.9 mm of height per mm) lose up to ~3 mm at the cell
	// nearest their tip, which sits up to ~3 mm from the true tip; hence "nominal - 5" as the lower bound.
	auto aboveAt = [&](glm::vec2 p) { return h[cellAtMM(p.x, p.y)] - TERRAIN_BASE_MM; };
	const vector<glm::vec2> peaks = designedPeaks(name);
	if (name == "bump")
		check(highAbove > 45.0f && highAbove <= 50.0f + NOISE, "bump peak is ~50 mm");
	if (name == "piles20" || name == "piles10") {
		const float tall = aboveAt(peaks[0]), shortPile = aboveAt(peaks[1]);
		check(highAbove > 105.0f && highAbove <= 110.0f + NOISE, "tall pile is ~110 mm");
		check(TerrainGrid::cellOf(highest).x < GRID_W / 2, "highest cell is on the left (tall) pile");
		check(tall > 105.0f && tall <= 110.0f + NOISE, "tall pile's designed tip is ~110 mm (here " + to_string(tall) + ")");
		check(shortPile > 90.0f && shortPile <= 95.0f + NOISE,
			  "short pile's designed tip is ~95 mm (here " + to_string(shortPile) + ")");
	}
	if (name == "plateau") {
		// The flat top: every cell within 1 mm of the cut height. Area ~ pi * 26^2 / cell area ~ 95 cells.
		int top = 0;
		for (float z : h) if (z - TERRAIN_BASE_MM >= 140.0f - 2 * NOISE) top++;
		printf("flat top: %d cells within 1 mm of 140 mm (a disc ~50 mm across is ~95 cells)\n", top);
		check(highAbove > 140.0f - NOISE && highAbove <= 140.0f + NOISE, "plateau top is 140 mm, +-0.5 mm noise");
		check(top >= 70 && top <= 120, "plateau has a flat top of ~95 cells");
	}
	if (name == "edgepile")
		check(TerrainGrid::cellOf(highest).x == 0 && highAbove > 115.0f, "edge pile's peak is ~120 mm, in column 0 (on the wall)");
	if (name == "shoulder") {
		const float bumpTop = aboveAt(peaks[1]);
		check(highAbove > 115.0f && highAbove <= 120.0f + NOISE, "shoulder: main cone is ~120 mm");
		check(bumpTop > 80.0f && bumpTop <= 86.0f + NOISE, "shoulder: flank bump top is ~86 mm (here " + to_string(bumpTop) + ")");
	}
	if (withPrint) {
		int i = int(PRINT_X_MM / CELL_W_MM), j = int(PRINT_Y_MM / CELL_H_MM);
		vector<float> clean;
		synth::byName(name, clean);
		float dent = clean[j * GRID_W + i] - h[j * GRID_W + i];
		check(dent > 5.0f && dent <= 10.0f, "fingerprint dents the sand by up to 10 mm (here " + to_string(dent) + ")");
	}
}

// Label printer orientation check: quadrant labels, A = bottom-left, B = bottom-right, C = top-left,
// D = top-right of the box. The terminal should show C|D on top and A|B below.
static void showQuadrantLabels() {
	vector<int> label(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++)
			label[j * GRID_W + i] = (i >= GRID_W / 2 ? 1 : 0) + (j >= GRID_H / 2 ? 2 : 0);
	cout << "\n=== quadrant labels (expect C D on top, A B on the bottom) ===\n";
	ascii::printLabels(label, GRID_W, GRID_H, [](int l) { return char('A' + l); });
	check(label[0] == 0 && label[GRID_W * GRID_H - 1] == 3, "cell (0,0) is bottom-left (A), last cell is top-right (D)");
}

// Push shuffled heights (with duplicates) and check they pop lowest first, equal heights in push order
static void testPriorityQueue() {
	cout << "\n=== min-priority queue ===\n";

	// For contrast: the default std::priority_queue is a max-heap, biggest value on top
	priority_queue<float> maxHeap;
	for (float z : { 3.0f, 1.0f, 2.0f }) maxHeap.push(z);
	cout << "default priority_queue<float>, pushed 3 1 2, pops: ";
	while (!maxHeap.empty()) { cout << maxHeap.top() << ' '; maxHeap.pop(); }
	cout << "(largest first)\n";

	// Several heights appear 3 times, so the tie-break has something to do. Shuffled with a fixed seed.
	vector<float> heights = { 5, 2, 9, 2, 7, 5, 1, 9, 2, 0, 7, 5, 3, 8, 1, 4 };
	shuffle(heights.begin(), heights.end(), mt19937(7));

	MinPQ pq;
	uint32_t nextOrder = 0;
	cout << "pushed (z, order): ";
	for (int k = 0; k < (int)heights.size(); k++) {
		PQCell c{ heights[k], nextOrder++, k };
		pq.push(c);
		cout << '(' << c.z << ',' << c.order << ") ";
	}
	cout << "\npopped (z, order): ";

	bool ascending = true, fifo = true;
	PQCell prev{ -1.0f, 0, -1 };
	for (int k = 0; !pq.empty(); k++) {
		PQCell c = pq.top();
		pq.pop();
		cout << '(' << c.z << ',' << c.order << ") ";
		if (k > 0) {
			if (c.z < prev.z) ascending = false;
			if (c.z == prev.z && c.order < prev.order) fifo = false;
		}
		prev = c;
	}
	cout << '\n';
	check(ascending, "heights pop in ascending order");
	check(fifo, "equal heights pop in push order (FIFO)");
}

static void testGridHelpers() {
	using glm::ivec2;
	auto idx = [](int x, int y) { return TerrainGrid::cellIndex(ivec2(x, y)); };
	auto cellName = [](int i) {
		ivec2 c = TerrainGrid::cellOf(i);
		return "(" + to_string(c.x) + "," + to_string(c.y) + ")";
	};

	cout << "\n=== 8-neighbors ===\n";
	int nb[8];
	int nCorner = neighbors8(idx(0, 0), nb);
	int nEdge = neighbors8(idx(5, 0), nb);
	int nInterior = neighbors8(idx(80, 64), nb);
	cout << "corner (0,0): " << nCorner << ", bottom edge (5,0): " << nEdge << ", interior (80,64): " << nInterior << '\n';
	check(nCorner == 3 && nEdge == 5 && nInterior == 8, "corner 3, edge 5, interior 8 neighbors");

	cout << "\n=== perimeter ring ===\n";
	const vector<int> ring = perimeterRing();
	const int expected = 2 * (GRID_W + GRID_H) - 4;
	auto onBorder = [](ivec2 c) { return c.x == 0 || c.x == GRID_W - 1 || c.y == 0 || c.y == GRID_H - 1; };
	auto isCorner = [](ivec2 c) { return (c.x == 0 || c.x == GRID_W - 1) && (c.y == 0 || c.y == GRID_H - 1); };

	cout << "size " << ring.size() << " (expected " << expected << ")\n";
	cout << "corners at ring index:";
	for (int k = 0; k < (int)ring.size(); k++)
		if (isCorner(TerrainGrid::cellOf(ring[k]))) cout << "  " << k << ' ' << cellName(ring[k]);
	cout << "\nfirst three: " << cellName(ring[0]) << ' ' << cellName(ring[1]) << ' ' << cellName(ring[2])
		 << "   last: " << cellName(ring.back()) << '\n';

	// Every entry is a border cell, none repeats, and each one touches the next (wrapping at the end)
	set<int> unique(ring.begin(), ring.end());
	bool allBorder = true, allAdjacent = true;
	for (int k = 0; k < (int)ring.size(); k++) {
		ivec2 c = TerrainGrid::cellOf(ring[k]);
		ivec2 next = TerrainGrid::cellOf(ring[(k + 1) % ring.size()]);
		ivec2 step = glm::abs(next - c);
		if (!onBorder(c)) allBorder = false;
		if (glm::max(step.x, step.y) != 1) allAdjacent = false;	// Neighbors differ by at most 1 in x and y
	}
	check((int)ring.size() == expected, "ring has 2*(W+H)-4 = " + to_string(expected) + " cells");
	check((int)unique.size() == expected, "every ring cell is unique (each corner listed once)");
	check(allBorder, "every ring cell is on the border");
	check(allAdjacent, "consecutive ring cells are neighbors, including last -> first");
	check(ring[1] == idx(0, 1), "clockwise: second cell is (0,1), going up the left side");
}

// Which side of the box ring cell b is on, as a letter. Matches perimeterRing()'s order:
// left side (both left corners), top (incl. top-right corner), right (incl. bottom-right), bottom.
static char ringSide(int b) {
	if (b < GRID_H) return 'L';
	if (b < GRID_H + GRID_W - 1) return 'T';
	if (b < 2 * GRID_H + GRID_W - 2) return 'R';
	return 'B';
}

static void testFlood(const string &name, bool withPrint) {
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

static void testScore(const string &name, bool withPrint) {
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
static void testBases() {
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

// The slope helper against the synthetic shapes' known flank angles
static void testSlope() {
	cout << "\n=== slope ===\n";
	auto cellAt = [](float xMM, float yMM) { return TerrainGrid::cellIndex(glm::ivec2(int(xMM / CELL_W_MM), int(yMM / CELL_H_MM))); };
	const float cx = 0.5f * PROJ_WIDTH_MM, cy = 0.5f * PROJ_HEIGHT_MM;
	const float PI = 3.14159265f;
	vector<float> h;

	synth::byName("cone", h);
	const float coneDeg = slopeDeg(h, cellAt(cx + 100.0f, cy));		// Halfway down the east flank
	printf("cone flank:  %5.1f deg  (shape: atan(120/200) = %.1f)\n", coneDeg, atan(120.0f / 200.0f) * 180.0f / PI);
	check(fabs(coneDeg - 31.0f) < 2.0f, "cone flank slope ~31 degrees");

	synth::byName("ridge", h);
	const float ridgeDeg = slopeDeg(h, cellAt(cx - 75.0f, cy));		// Halfway down the west flank
	const glm::vec2 g = heightGradient(h, cellAt(cx - 75.0f, cy));
	printf("ridge flank: %5.1f deg  (shape: atan(100/150) = %.1f), gradient (%.2f, %.2f)\n", ridgeDeg,
		   atan(100.0f / 150.0f) * 180.0f / PI, g.x, g.y);
	check(fabs(ridgeDeg - 33.7f) < 2.0f, "ridge flank slope ~34 degrees");
	check(g.x > 0.6f && fabs(g.y) < 0.1f, "west flank gradient points east (uphill, toward the crest)");

	// On flat sand the slope is pure noise: how steep does noise alone look?
	for (const char *name : { "flat", "cone" }) {
		synth::byName(name, h);
		float sum = 0.0f, worst = 0.0f;
		int n = 0;
		for (int j = 0; j < 10; j++)		// Bottom strip of the box: flat in both terrains
			for (int i = 0; i < GRID_W; i++) {
				float s = slopeDeg(h, TerrainGrid::cellIndex(glm::ivec2(i, j)));
				sum += s; worst = max(worst, s); n++;
			}
		printf("%-5s base sand (noise %s): mean %.1f deg, worst %.1f deg\n", name,
			   string(name) == "flat" ? "+-1 mm" : "+-0.5 mm", sum / n, worst);
	}
}

// Circular neighborhoods for the summit search: sizes, order, symmetry, and a picture of the small one
static void testDisks() {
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
		check(n == 2 && nearPeak(0, 0) && nearPeak(1, 1), tag + "2 summits, tip first (known limitation: the flank bump should not be one)");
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
static void testSummits(const string &name) {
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
	// limitation (the flank bump passes), not the right answer.
	const vector<pair<string, int>> keptExpected = { { "flat", 0 }, { "cone", 1 }, { "bump", 0 }, { "piles20", 2 },
		{ "piles10", 2 }, { "plateau", 1 }, { "edgepile", 1 }, { "shoulder", 2 } };
	for (const auto &[terrain, expected] : keptExpected)
		if (name == terrain)
			check(keptOnShape == expected, to_string(expected) + " candidate(s) kept" +
										   (name == "shoulder" ? " (known limitation: the flank bump passes)" : "") +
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
	printf("time: findSummits (Phase 4 alone) %.2f ms; buildResortAnalysis (Phases 3 + 4) %.2f ms\n", findMs, buildMs);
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
static void testMerge() {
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

// Base regions: the full box with regions marked, a full-resolution close-up of each base, and checks
static void testRegion(const string &name, bool withPrint) {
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
		printf("\nbase %zu close-up around outlet (%d,%d): O outlet, # region, and inside the %.0f mm radius but left out:\n"
			   "  s too steep (>= %.0f deg), w drains outside this base's window, + qualifies but cut off; . beyond the radius\n",
			   k + 1, o.x, o.y, kBaseRadiusMm, kBaseMaxSlopeDeg);
		for (int y = min(GRID_H - 1, o.y + 15); y >= max(0, o.y - 15); y--) {
			string line = "  ";
			for (int x = max(0, o.x - 25); x <= min(GRID_W - 1, o.x + 25); x++) {
				const int idx = TerrainGrid::cellIndex(glm::ivec2(x, y));
				char ch = '.';
				if (idx == b.outletIdx) ch = 'O';
				else if (code[idx] == int(k) + 1) ch = '#';
				else if (glm::distance(TerrainGrid::cellCenterMM(glm::ivec2(x, y)), oMM) <= kBaseRadiusMm) {
					if (slopeDeg(h, idx) >= kBaseMaxSlopeDeg) ch = 's';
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
					(idx == b.outletIdx || slopeDeg(h, idx) < kBaseMaxSlopeDeg);
			const bool sameEdge = (o.y == 0 || o.y == GRID_H - 1) ? p.y == o.y : p.x == o.x;
			const int along = (o.y == 0 || o.y == GRID_H - 1) ? p.x : p.y;
			if (sameEdge) { edgeLow = min(edgeLow, along); edgeHigh = max(edgeHigh, along); }
		}
		const float edgeSpanMM = (edgeHigh - edgeLow + 1) * ((o.y == 0 || o.y == GRID_H - 1) ? CELL_W_MM : CELL_H_MM);
		printf("base %zu: %zu cells (%.0f cm^2), runs %.0f mm along the edge\n", k + 1, b.cells.size(),
			   b.cells.size() * CELL_W_MM * CELL_H_MM / 100.0f, edgeSpanMM);
		check(rules, "base " + to_string(k + 1) + ": region starts at the outlet; every cell gentle, within radius, in the window");
		check(edgeSpanMM >= kBaseRadiusMm, "base " + to_string(k + 1) + ": region is an apron along the edge (spans >= the radius)");
	}
}

int main(int argc, char **argv) {
	const string cmd = argc > 1 ? argv[1] : "";
	if (cmd == "terrain" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) showTerrain(name, withPrint);
		else if (which == "summits")
			for (const string &name : SUMMIT_TERRAINS) showTerrain(name, withPrint);
		else
			showTerrain(which, withPrint);
	} else if (cmd == "flood" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testFlood(name, withPrint);
		else
			testFlood(which, withPrint);
	} else if (cmd == "score" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testScore(name, withPrint);
		else
			testScore(which, withPrint);
	} else if (cmd == "region" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testRegion(name, withPrint);
		else
			testRegion(which, withPrint);
	} else if (cmd == "summits" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : SUMMIT_TERRAINS) testSummits(name);
		else
			testSummits(which);
	} else if (cmd == "disk") {
		testDisks();
	} else if (cmd == "merge") {
		testMerge();
	} else if (cmd == "slope") {
		testSlope();
	} else if (cmd == "bases") {
		testBases();
	} else if (cmd == "labels") {
		showQuadrantLabels();
	} else if (cmd == "pq") {
		testPriorityQueue();
	} else if (cmd == "grid") {
		testGridHelpers();
	} else {
		cout << "usage: resort_test terrain|flood|score|region <flat|cone|ridge|crater|all> [+print]\n"
				"       resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>\n"
				"       resort_test summits <flat|cone|bump|piles20|piles10|plateau|ridge|edgepile|shoulder|all>\n"
				"       resort_test bases | disk | merge | slope | labels | pq | grid\n";
		return 1;
	}
	cout << '\n' << (failures ? to_string(failures) + " check(s) FAILED" : "all checks passed") << '\n';
	return failures;
}
