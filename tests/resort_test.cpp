// Standalone tests for the resort analysis (Phase 3+), on synthetic terrain: no Kinect, GL or window.
//
//   ./build/resort_test terrain <flat|cone|ridge|crater|all> [+print]   show synthetic terrains
//   ./build/resort_test labels                                          orientation check for the label printer
//
// Each check prints PASS or FAIL; the exit code is the number of failures.

#include <algorithm>
#include <cstdio>
#include <iostream>
#include <string>
#include <vector>
#include "ascii_view.hpp"
#include "synth_terrain.hpp"
#include "terrain_grid.hpp"

using namespace std;

static int failures = 0;

static void check(bool ok, const string &what) {
	cout << (ok ? "  PASS  " : "  FAIL  ") << what << '\n';
	if (!ok) failures++;
}

// Same height range the terrain shader displays: deepest dig .. tallest pile
static void printHeights(const vector<float> &h) {
	ascii::printHeights(h, GRID_W, GRID_H, TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM, TERRAIN_MAX_HEIGHT_MM);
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
	printHeights(h);
	printMiddleRow(h);

	// Sanity checks on the shape sizes. Cell centers never land exactly on the box center (the grid has an
	// even number of cells), so peaks come out slightly under their nominal height.
	if (name == "flat")
		check(lowAbove >= -1.0f && highAbove <= 1.0f, "flat stays within +-1 mm of base sand");
	if (name == "cone")
		check(highAbove > 115.0f && highAbove <= 120.0f, "cone peak is ~120 mm");
	if (name == "ridge") {
		float bottomMax = *max_element(h.begin(), h.begin() + GRID_W);
		float topMax = *max_element(h.end() - GRID_W, h.end());
		check(highAbove > 95.0f && highAbove <= 100.0f, "ridge crest is ~100 mm");
		check(bottomMax == *hi && topMax == *hi, "ridge crest reaches both the bottom and top edges");
	}
	if (name == "crater") {
		check(lowAbove < -25.0f && lowAbove >= -30.0f, "crater bowl bottom is ~30 mm below base sand");
		check(highAbove > 95.0f && highAbove <= 100.0f, "crater rim is ~100 mm");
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

int main(int argc, char **argv) {
	const string cmd = argc > 1 ? argv[1] : "";
	if (cmd == "terrain" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) showTerrain(name, withPrint);
		else
			showTerrain(which, withPrint);
	} else if (cmd == "labels") {
		showQuadrantLabels();
	} else {
		cout << "usage: resort_test terrain <flat|cone|ridge|crater|all> [+print]\n"
				"       resort_test labels\n";
		return 1;
	}
	cout << '\n' << (failures ? to_string(failures) + " check(s) FAILED" : "all checks passed") << '\n';
	return failures;
}
