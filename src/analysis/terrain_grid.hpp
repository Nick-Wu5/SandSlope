#ifndef TERRAIN_GRID_HPP
#define TERRAIN_GRID_HPP

#include <glm/glm.hpp>
#include <vector>
#include "sensor/calibration.hpp"
#include "sensor/terrain.hpp"

// Terrain grid, laid out over the projected image in screen uv (0..1 across the projector frame).
// Cell (0,0) is bottom-left, like screen uv. Because the grid lives in screen space, anything drawn
// at a cell's screen uv lands on the patch of sand that cell describes.
constexpr int GRID_W = 160;
constexpr int GRID_H = 128;
constexpr float CELL_W_MM = PROJ_WIDTH_MM / GRID_W;		// ~4.725 mm
constexpr float CELL_H_MM = PROJ_HEIGHT_MM / GRID_H;	// ~4.711 mm (cells are square to within 0.3%)

// The terrain, resampled into sand space and frozen for analysis: sand heights (mm above the floor)
// sampled at each grid cell from the terrain's stable map, through the projector/Kinect homography,
// then lightly blurred. Terrain is per Kinect pixel and updates every frame; this grid is coarser,
// lives in screen uv, and only changes on rebuild. It is the single input the resort analysis
// (bases, runs, lifts, skiers) reads.
class TerrainGrid {
public:
	// Screen uv of the center of cell (i, j)
	static glm::vec2 cellCenterUV(int i, int j);

	// Row-major layout shared by every per-cell array (heights, labels, ...): index <-> cell (i, j)
	static int cellIndex(glm::ivec2 c) { return c.y * GRID_W + c.x; }
	static glm::ivec2 cellOf(int idx) { return glm::ivec2(idx % GRID_W, idx / GRID_W); }
	static bool inGrid(glm::ivec2 c) { return c.x >= 0 && c.x < GRID_W && c.y >= 0 && c.y < GRID_H; }
	// Center of cell c in mm on the sand, from the bottom-left corner of the box (for real distances)
	static glm::vec2 cellCenterMM(glm::ivec2 c) { return (glm::vec2(c) + 0.5f) * glm::vec2(CELL_W_MM, CELL_H_MM); }

	// Resample the grid from the terrain's stable heights. screenToKinect = Calibration::homography().
	void rebuild(const Terrain &terrain, const glm::mat3 &screenToKinect);
	// Force the next rebuild check to pass (e.g. after the calibration changed, which doesn't bump the terrain version)
	void invalidate() { builtFrom = -1; }

	int builtVersion() const { return builtFrom; }	// Terrain version the grid was built from (-1 = out of date)
	bool empty() const { return grid.empty(); }		// True until the first rebuild

	// Height (mm) of cell (i, j); only valid once the first rebuild has run (see empty())
	float at(int i, int j) const { return grid[j * GRID_W + i]; }
	const std::vector<float> &heights() const { return grid; }	// All heights, row-major (see cellIndex)
	glm::ivec2 highestCell() const { return peak; }	// Cell with the greatest height (found at rebuild)
	float lowestMm() const { return lowMm; }		// Height range and mean of the grid (found at rebuild)
	float highestMm() const { return highMm; }
	float meanMm() const { return avgMm; }

private:
	void sampleCells(const Terrain &terrain, const glm::mat3 &screenToKinect, std::vector<float> &sampled) const;
	void blur121(const std::vector<float> &sampled);	// sampled -> grid

	std::vector<float> grid;
	int builtFrom = -1;
	glm::ivec2 peak = glm::ivec2(0);
	float lowMm = 0.0f, highMm = 0.0f, avgMm = 0.0f;
};

#endif
