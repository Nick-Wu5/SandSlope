// Standalone tests for the resort analysis (Phase 3+), on synthetic terrain: no Kinect, GL or window.
//
//   ./build/resort_test terrain <flat|cone|ridge|crater|all> [+print]   show synthetic terrains
//   ./build/resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>
//                                                                       summit test terrains (summits = all of them)
//   ./build/resort_test disk                                            circular neighborhoods for the summit search
//   ./build/resort_test summits <name|all>                              summit search on a summit terrain (all = every one)
//   ./build/resort_test merge                                           summit merge rules on hand-made candidates
//   ./build/resort_test terrain <steepgentle|cliffcone|pitcone|runs>    run test terrains with bases and summits
//                                                                       (runs = all seven run terrains)
//   ./build/resort_test search <run terrain|all>                        Phase 5 search outward from every base
//   ./build/resort_test rawruns <run terrain|all>                       starts around each summit and the raw runs
//   ./build/resort_test choose <run terrain|rules|all>                  same faces and the runs kept (rules: hand-made)
//   ./build/resort_test labels                                          orientation check for the label printer
//   ./build/resort_test paths                                           orientation check for the path printer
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
#include "analysis/runs.hpp"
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
	if (name == "cone" || name == "bump" || name == "plateau" || name == "cliffcone" || name == "pitcone")
		return { { cx, cy } };
	if (name == "steepgentle") return { { cx - 175.0f, cy }, { cx + 175.0f, cy } };	// Steep (taller), gentle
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

// ---- Phase 5: runs ------------------------------------------------------------------------------

// The terrains the run tests use, in the order "terrain runs" shows them
static const vector<string> RUN_TERRAINS = { "cone", "steepgentle", "piles20", "ridge", "cliffcone", "pitcone", "flat" };

// Where the run terrains' features are, as built in synth_terrain.cpp: pitcone's dent (130 mm south of the tip,
// 95 mm radius) and cliffcone's cut (a line 70 mm east of the tip)
static const glm::vec2 PIT_CENTER_MM(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM - 130.0f);
static const float PIT_RADIUS_MM = 95.0f;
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
	for (int idx : perimeterRing()) { level[idx] = h[idx]; pq.push({ h[idx], idx }); }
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

// One run terrain through Phases 3-4: heights with base regions (1, 2) and summits (^) marked, the lists, and checks
// that the terrain is what its test needs (bases and summits where expected, plus each shape's own feature)
static void showRunTerrain(const string &name) {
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

	// Base regions first, summits last, so a summit's ^ wins a shared character
	vector<ascii::Marker> markers;
	for (size_t k = 0; k < bases.size(); k++)
		for (int idx : bases[k].cells) markers.push_back({ idx, char('1' + k) });
	for (const Summit &s : summits) markers.push_back({ s.idx, '^' });
	printHeights(h, markers);
	printf("markers: 1 / 2 base regions, ^ summits\n");

	const vector<int> ring = perimeterRing();
	for (size_t k = 0; k < bases.size(); k++) {
		const glm::ivec2 o = TerrainGrid::cellOf(bases[k].outletIdx);
		const int ringIdx = int(find(ring.begin(), ring.end(), bases[k].outletIdx) - ring.begin());
		printf("  base %zu: outlet (%3d,%3d) side %c, %7.1f cm^3, region %zu cells\n", k + 1, o.x, o.y, ringSide(ringIdx),
			   bases[k].scoreCm3, bases[k].cells.size());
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
			const int x1 = TerrainGrid::cellOf(bases[0].outletIdx).x, x2 = TerrainGrid::cellOf(bases[1].outletIdx).x;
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
		bool bottomBase = false;
		for (const Base &b : bases) bottomBase = bottomBase || TerrainGrid::cellOf(b.outletIdx).y == 0;
		check(bottomBase, "pitcone: a base on the bottom edge, the side the pit faces");
	}
}

// Path printer check: three straight paths out of the cone's tip, A straight down to the bottom edge, B straight
// right to the right edge, C diagonally up and left. The terminal should show them leaving the ^ in those directions.
static void showPaths() {
	vector<float> h = synth::cone();
	const glm::ivec2 tip = TerrainGrid::cellOf(cellAtMM(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM));
	auto line = [&](glm::ivec2 step) {
		vector<int> cells;
		for (glm::ivec2 c = tip + step; TerrainGrid::inGrid(c); c += step) cells.push_back(TerrainGrid::cellIndex(c));
		return cells;
	};
	const vector<int> A = line({ 0, -1 }), B = line({ 1, 0 }), C = line({ -1, 1 });
	vector<ascii::Marker> markers;
	ascii::addPath(markers, A, 'A');
	ascii::addPath(markers, B, 'B');
	ascii::addPath(markers, C, 'C');
	markers.push_back({ TerrainGrid::cellIndex(tip), '^' });
	cout << "\n=== path printer (expect A straight down, B straight right, C up and to the left, from ^) ===\n";
	printHeights(h, markers);
	check(markers.size() == A.size() + B.size() + C.size() + 1, "one marker per path cell (plus the tip)");
	check(TerrainGrid::cellOf(A.back()).y == 0 && TerrainGrid::cellOf(B.back()).x == GRID_W - 1,
		  "A ends on the bottom edge, B on the right edge");
}

// Step 2: the search outward from every base. Follows every reached cell's next pointers to the base they end at
// (with traceToBase, the walk the runs use), prints a map of which base each cell reaches, and checks
// the per-terrain expectations plus the properties every search must have (ends at a base, no loops, no cliff
// steps, same result twice).
static void testSearch(const string &name) {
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
	check(endsAtBase, "following next from every reached cell ends on a cell of a base region");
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
		const int west = TerrainGrid::cellOf(bases[0].outletIdx).x < GRID_W / 2 ? 0 : 1;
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
static void testRawRuns(const string &name) {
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
	printf("letters: one per run, slot 0-5 = A-F (summit 1), a-f (summit 2), G-L (summit 3); 1 / 2 base regions; ^ summits\n");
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

static void testChooseRules() {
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
static void testChoose(const string &name) {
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

int main(int argc, char **argv) {
	const string cmd = argc > 1 ? argv[1] : "";
	if (cmd == "terrain" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) showTerrain(name, withPrint);
		else if (which == "summits")
			for (const string &name : SUMMIT_TERRAINS) showTerrain(name, withPrint);
		else if (which == "runs")
			for (const string &name : RUN_TERRAINS) showRunTerrain(name);
		else if (which == "steepgentle" || which == "cliffcone" || which == "pitcone")
			showRunTerrain(which);	// The new Phase 5 terrains show with their bases and summits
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
	} else if (cmd == "search" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testSearch(name);
		else
			testSearch(which);
	} else if (cmd == "rawruns" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testRawRuns(name);
		else
			testRawRuns(which);
	} else if (cmd == "choose" && argc > 2) {
		const string which = argv[2];
		if (which == "rules")
			testChooseRules();
		else if (which == "all") {
			testChooseRules();
			for (const string &name : RUN_TERRAINS) testChoose(name);
		} else
			testChoose(which);
	} else if (cmd == "disk") {
		testDisks();
	} else if (cmd == "merge") {
		testMerge();
	} else if (cmd == "slope") {
		testSlope();
	} else if (cmd == "bases") {
		testBases();
	} else if (cmd == "paths") {
		showPaths();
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
				"       resort_test terrain <steepgentle|cliffcone|pitcone|runs>\n"
				"       resort_test search|rawruns|choose <cone|steepgentle|piles20|ridge|cliffcone|pitcone|flat|all>\n"
				"       resort_test choose rules\n"
				"       resort_test bases | disk | merge | slope | labels | paths | pq | grid\n";
		return 1;
	}
	cout << '\n' << (failures ? to_string(failures) + " check(s) FAILED" : "all checks passed") << '\n';
	return failures;
}
