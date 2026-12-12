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
