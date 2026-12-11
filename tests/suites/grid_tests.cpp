// resort_test: the helpers every phase shares (grid_utils.hpp): the min-priority queue, 8-neighbors, the
// perimeter ring, and the slope helper.

#include "suites/suites.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <queue>
#include <random>
#include <set>
#include <string>
#include <vector>
#include "analysis/grid_file.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/terrain_grid.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

// Push shuffled heights (with duplicates) and check they pop lowest first, equal heights in push order
void testPriorityQueue() {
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

void testGridHelpers() {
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

// The slope helper against the synthetic shapes' known flank angles
void testSlope() {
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

// Saved grids (Shift+G in the app): a grid written and read back must be bit for bit the same, or a replay in
// resort_test wouldn't give the result the app had
void testGridFile() {
	cout << "\n=== saved grid file ===\n";
	vector<float> h, back;
	synth::byName("piles20", h);	// Noisy, so its heights have every decimal digit a real grid has
	const string path = (std::filesystem::temp_directory_path() / "sandslope_grid_test.txt").string();
	check(saveGridHeights(path, h, 1234), "saved to " + path);

	int version = -1;
	string error;
	check(loadGridHeights(path, back, &version, error) && back == h && version == 1234,
		  "read back: every height bit for bit the same, and the version");
	vector<float> viaName;
	check(synth::byName(path, viaName) && viaName == h, "a .txt path works wherever a terrain name does");

	// A file that isn't a saved grid, or one cut short, is refused with a reason (not read as zeros)
	{ std::ofstream(path) << "hello\n"; }
	check(!loadGridHeights(path, back, nullptr, error), "not a saved grid: refused (" + error + ")");
	{ std::ofstream(path) << "SandSlope terrain grid\nsize " << GRID_W << ' ' << GRID_H << " cell 1 1 mm\nversion 3\n1 2 3\n"; }
	check(!loadGridHeights(path, back, nullptr, error), "cut short: refused (" + error + ")");
	{ std::ofstream(path) << "SandSlope terrain grid\nsize 80 64 cell 1 1 mm\nversion 3\n"; }
	check(!loadGridHeights(path, back, nullptr, error), "wrong size: refused (" + error + ")");
	check(!loadGridHeights(path + ".missing", back, nullptr, error), "missing file: refused (" + error + ")");
	std::filesystem::remove(path);
}
