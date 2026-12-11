// resort_test: the synthetic terrains themselves, and orientation checks for the text printers (ascii_view).
// The Phase 5 run terrains are shown with their bases and summits by showRunTerrain, in run_tests.cpp.

#include "suites/suites.hpp"
#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>
#include "analysis/terrain_grid.hpp"
#include "support/ascii_view.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

// Heights along the middle row, every 10th cell, to read exact numbers off a cross-section
static void printMiddleRow(const vector<float> &h) {
	const int j = GRID_H / 2;
	printf("middle row (j = %d), height above base sand in mm, every 10th cell:\n  ", j);
	for (int i = 0; i < GRID_W; i += 10) printf("%6d", i);
	printf("   <- cell i\n  ");
	for (int i = 0; i < GRID_W; i += 10) printf("%6.1f", h[j * GRID_W + i] - TERRAIN_BASE_MM);
	printf("\n");
}

void showTerrain(const string &name, bool withPrint) {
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
void showQuadrantLabels() {
	vector<int> label(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++)
			label[j * GRID_W + i] = (i >= GRID_W / 2 ? 1 : 0) + (j >= GRID_H / 2 ? 2 : 0);
	cout << "\n=== quadrant labels (expect C D on top, A B on the bottom) ===\n";
	ascii::printLabels(label, GRID_W, GRID_H, [](int l) { return char('A' + l); });
	check(label[0] == 0 && label[GRID_W * GRID_H - 1] == 3, "cell (0,0) is bottom-left (A), last cell is top-right (D)");
}

// Path printer check: three straight paths out of the cone's tip, A straight down to the bottom edge, B straight
// right to the right edge, C diagonally up and left. The terminal should show them leaving the ^ in those directions.
void showPaths() {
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
