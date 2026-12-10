#include "analysis/grid_utils.hpp"
#include <algorithm>
#include <cmath>

using namespace std;
using namespace glm;

int neighbors8(int idx, int out[8]) {
	const ivec2 c = TerrainGrid::cellOf(idx);
	int count = 0;
	for (int dy = -1; dy <= 1; dy++) {
		for (int dx = -1; dx <= 1; dx++) {
			if (dx == 0 && dy == 0) continue;			// The cell itself
			const ivec2 n = c + ivec2(dx, dy);
			if (!TerrainGrid::inGrid(n)) continue;		// Off the edge of the box
			out[count++] = TerrainGrid::cellIndex(n);
		}
	}
	return count;
}

vector<int> perimeterRing() {
	// Four sides, each starting one past the previous side's last cell, so every corner is listed once:
	//   left   (0, 0)          .. (0, H-1)       H cells, includes both left corners
	//   top    (1, H-1)        .. (W-1, H-1)     W-1 cells, ends at the top-right corner
	//   right  (W-1, H-2)      .. (W-1, 0)       H-1 cells, ends at the bottom-right corner
	//   bottom (W-2, 0)        .. (1, 0)         W-2 cells, stops next to where we started
	const int W = GRID_W, H = GRID_H;
	vector<int> ring;
	ring.reserve(2 * (W + H) - 4);
	for (int y = 0; y < H; y++)        ring.push_back(TerrainGrid::cellIndex(ivec2(0, y)));
	for (int x = 1; x < W; x++)        ring.push_back(TerrainGrid::cellIndex(ivec2(x, H - 1)));
	for (int y = H - 2; y >= 0; y--)   ring.push_back(TerrainGrid::cellIndex(ivec2(W - 1, y)));
	for (int x = W - 2; x >= 1; x--)   ring.push_back(TerrainGrid::cellIndex(ivec2(x, 0)));
	return ring;
}

vec2 heightGradient(const vector<float> &h, int idx) {
	const ivec2 c = TerrainGrid::cellOf(idx);
	// Neighbors on each side, clamped at the box edge: inside the box this is a central difference over
	// two cells; on the edge it falls back to a one-sided difference over one cell
	const int left = std::max(c.x - 1, 0), right = std::min(c.x + 1, GRID_W - 1);
	const int down = std::max(c.y - 1, 0), up = std::min(c.y + 1, GRID_H - 1);
	const float dzdx = (h[TerrainGrid::cellIndex(ivec2(right, c.y))] - h[TerrainGrid::cellIndex(ivec2(left, c.y))])
					 / ((right - left) * CELL_W_MM);
	const float dzdy = (h[TerrainGrid::cellIndex(ivec2(c.x, up))] - h[TerrainGrid::cellIndex(ivec2(c.x, down))])
					 / ((up - down) * CELL_H_MM);
	return vec2(dzdx, dzdy);
}

float slopeDeg(const vector<float> &h, int idx) {
	// The gradient points straight uphill and its length is the rise per mm in that direction;
	// atan turns rise-over-run into an angle
	return degrees(std::atan(length(heightGradient(h, idx))));
}
