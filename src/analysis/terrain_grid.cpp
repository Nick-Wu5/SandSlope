#include "analysis/terrain_grid.hpp"
#include <iostream>

using namespace std;
using namespace glm;

vec2 TerrainGrid::cellCenterUV(int i, int j) {
	return vec2((i + 0.5f) / GRID_W, (j + 0.5f) / GRID_H);
}

// Bilinear height sample at a Kinect uv, clamped at the image edges.
// Same texel placement as sampleHeight in terrain_f.glsl, so the grid agrees with what the terrain shader
// projects. No NaN check needed: the stable heights are never NaN (only the raw debug view has holes).
static float sampleKinect(const Terrain &terrain, vec2 kinUV) {
	const int w = terrain.width(), h = terrain.height();
	vec2 texelPos = kinUV * vec2(w, h) - 0.5f;	// Texel space, with texel centers at integers
	ivec2 lowerLeft = ivec2(floor(texelPos));
	vec2 offset = texelPos - vec2(lowerLeft);	// Position between the 4 surrounding texel centers

	float weightedSum = 0.0f;
	for (int dy = 0; dy <= 1; ++dy) {
		for (int dx = 0; dx <= 1; ++dx) {
			int x = glm::clamp(lowerLeft.x + dx, 0, w - 1);
			int y = glm::clamp(lowerLeft.y + dy, 0, h - 1);
			float weight = (dx == 1 ? offset.x : 1.0f - offset.x)
			             * (dy == 1 ? offset.y : 1.0f - offset.y);
			weightedSum += weight * terrain.at(x, y);
		}
	}
	return weightedSum;		// The 4 weights sum to 1
}

void TerrainGrid::rebuild(const Terrain &terrain, const mat3 &screenToKinect) {
	vector<float> sampled;
	sampleCells(terrain, screenToKinect, sampled);
	blur121(sampled);
	builtFrom = terrain.version();

	// Grid statistics: lowest and highest cells, mean height
	int lowest = 0, highest = 0;
	double sum = 0.0;
	for (int k = 0; k < GRID_W * GRID_H; k++) {
		if (grid[k] < grid[lowest]) lowest = k;
		if (grid[k] > grid[highest]) highest = k;
		sum += grid[k];
	}
	peak = ivec2(highest % GRID_W, highest / GRID_W);
	logStats(grid[lowest], grid[highest], float(sum / (GRID_W * GRID_H)));
}

void TerrainGrid::sampleCells(const Terrain &terrain, const mat3 &screenToKinect, vector<float> &sampled) const {
	sampled.resize(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++) {
		for (int i = 0; i < GRID_W; i++) {
			// Same projective mapping as terrain_v/f.glsl: screen uv -> Kinect uv
			vec2 kinUV = applyHomography(screenToKinect, cellCenterUV(i, j));
			sampled[j * GRID_W + i] = sampleKinect(terrain, kinUV);
		}
	}
}

void TerrainGrid::blur121(const vector<float> &sampled) {
	// Separable [1 2 1]/4 blur (a 3x3 binomial), clamped at the edges: softens single-cell sensor noise
	// without moving features. Horizontal pass into blurredX, then vertical pass into grid.
	auto idx = [](int i, int j) { return glm::clamp(j, 0, GRID_H - 1) * GRID_W + glm::clamp(i, 0, GRID_W - 1); };

	vector<float> blurredX(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++)
			blurredX[idx(i, j)] = 0.25f * sampled[idx(i - 1, j)] + 0.5f * sampled[idx(i, j)] + 0.25f * sampled[idx(i + 1, j)];

	grid.resize(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++)
			grid[idx(i, j)] = 0.25f * blurredX[idx(i, j - 1)] + 0.5f * blurredX[idx(i, j)] + 0.25f * blurredX[idx(i, j + 1)];
}

void TerrainGrid::logStats(float minMM, float maxMM, float meanMM) const {
	cerr << "Terrain grid rebuilt (terrain version " << builtFrom << "): min " << minMM << " max " << maxMM
		 << " mean " << meanMM << " mm, highest cell (" << peak.x << ", " << peak.y << ")" << endl;
}
