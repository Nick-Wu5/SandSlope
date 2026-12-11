#include "test_support.hpp"
#include <iostream>

using namespace std;

int failures = 0;

void check(bool ok, const string &what) {
	cout << (ok ? "  PASS  " : "  FAIL  ") << what << '\n';
	if (!ok) failures++;
}

void printHeights(const vector<float> &h, const vector<ascii::Marker> &markers) {
	ascii::printHeights(h, GRID_W, GRID_H, TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM, TERRAIN_MAX_HEIGHT_MM, markers);
}

const vector<string> SUMMIT_TERRAINS = { "flat", "cone", "bump", "piles20", "piles10", "plateau",
										 "ridge", "edgepile", "shoulder" };
const vector<string> RUN_TERRAINS = { "cone", "steepgentle", "piles20", "ridge", "cliffcone", "pitcone", "flat" };

int cellAtMM(float xMM, float yMM) {
	return TerrainGrid::cellIndex(glm::ivec2(int(xMM / CELL_W_MM), int(yMM / CELL_H_MM)));
}

vector<glm::vec2> designedPeaks(const string &name) {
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

char ringSide(int b) {
	if (b < GRID_H) return 'L';
	if (b < GRID_H + GRID_W - 1) return 'T';
	if (b < 2 * GRID_H + GRID_W - 2) return 'R';
	return 'B';
}
