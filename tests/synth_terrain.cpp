#include "synth_terrain.hpp"
#include <algorithm>
#include <cmath>
#include <functional>
#include <random>
#include "analysis/terrain_grid.hpp"

using namespace std;

namespace synth {

// Shape sizes in mm. Flank widths are chosen so slopes stay near sand's angle of repose (~34 degrees),
// so the synthetic shapes look like something you could actually build in the box.
static const float FLAT_NOISE_MM       = 1.0f;	// Uniform noise amplitude on the flat terrain
// Every other shape gets this much noise too. Real sand is never perfectly smooth: even after the terrain
// grid's blur, neighboring cells differ by a fraction of a mm. That matters for the flood (bases.cpp),
// which follows each cell's lowest neighbor; on a perfectly smooth formula, neighbors along a contour tie
// exactly and the queue's push order decides instead of the terrain.
static const float SURFACE_NOISE_MM    = 0.5f;
static const unsigned NOISE_SEED       = 12345;	// Fixed: every run gets the exact same grid
static const float CONE_HEIGHT_MM      = 120.0f;
static const float CONE_RADIUS_MM      = 200.0f;	// Slope atan(120/200) = 31 degrees
static const float RIDGE_HEIGHT_MM     = 100.0f;
static const float RIDGE_HALF_WIDTH_MM = 150.0f;	// Crest to foot; slope atan(100/150) = 34 degrees
static const float CRATER_RIM_MM       = 100.0f;	// Rim crest height above base sand
static const float CRATER_DEPTH_MM     = 30.0f;		// Bowl bottom below base sand
static const float CRATER_RADIUS_MM    = 130.0f;	// Rim crest distance from the center
static const float CRATER_OUTER_MM     = 150.0f;	// Rim crest to outer foot; slope 34 degrees
static const float PRINT_DEPTH_MM      = 10.0f;
static const float PRINT_RADIUS_MM     = 10.0f;		// 20 mm across

// Summit terrains (Phase 4). The numbers are chosen against the summit thresholds: 70 mm minimum relief,
// 40 mm candidate radius, 150 mm relief look-around, 120 mm merge radius.
static const float BUMP_HEIGHT_MM      = 50.0f;		// Below the 70 mm relief threshold
static const float BUMP_RADIUS_MM      = 60.0f;
static const float PILE_TALL_MM        = 110.0f;	// Two piles: the taller one on the left...
static const float PILE_SHORT_MM       = 95.0f;		// ...the shorter on the right
static const float PILE_RADIUS_MM      = 120.0f;	// Both; small enough that the 200 mm pair barely overlap
static const float PLATEAU_CONE_MM     = 160.0f;	// A cone this tall...
static const float PLATEAU_TOP_MM      = 140.0f;	// ...cut off flat here: top disc ~50 mm across
static const float PLATEAU_RADIUS_MM   = 200.0f;
static const float SHOULDER_OFFSET_MM  = 140.0f;	// Bump this far from the cone's tip: beyond the 120 mm merge radius
static const float SHOULDER_HEIGHT_MM  = 50.0f;		// Added on top of the cone's flank (36 mm there): top ~86 mm
static const float SHOULDER_RADIUS_MM  = 50.0f;

// Center of the box in mm, measured from the bottom-left corner
static const float CENTER_X_MM = 0.5f * PROJ_WIDTH_MM;
static const float CENTER_Y_MM = 0.5f * PROJ_HEIGHT_MM;

// Evaluate a shape at every cell center, plus uniform noise of +-noiseMM. heightAt(x, y) takes mm from the
// bottom-left corner of the box, so each generator only has to describe its shape, not the grid layout.
static vector<float> fill(const function<float(float, float)> &heightAt, float noiseMM = SURFACE_NOISE_MM) {
	mt19937 rng(NOISE_SEED);
	uniform_real_distribution<float> noise(-noiseMM, noiseMM);
	vector<float> h(GRID_W * GRID_H);
	for (int j = 0; j < GRID_H; j++) {
		for (int i = 0; i < GRID_W; i++) {
			float x = (i + 0.5f) * CELL_W_MM;	// Cell center, matching TerrainGrid::cellCenterUV
			float y = (j + 0.5f) * CELL_H_MM;
			h[j * GRID_W + i] = heightAt(x, y) + noise(rng);
		}
	}
	return h;
}

// Distance (mm) from the box center
static float distFromCenter(float x, float y) {
	return hypot(x - CENTER_X_MM, y - CENTER_Y_MM);
}

vector<float> flat() {
	return fill([](float, float) { return TERRAIN_BASE_MM; }, FLAT_NOISE_MM);
}

vector<float> cone() {
	// Height falls off linearly with distance from the center: a straight-sided cone on flat sand
	return fill([](float x, float y) {
		float t = max(0.0f, 1.0f - distFromCenter(x, y) / CONE_RADIUS_MM);	// 1 at the tip, 0 at the foot and beyond
		return TERRAIN_BASE_MM + CONE_HEIGHT_MM * t;
	});
}

vector<float> ridge() {
	// Like the cone, but the height depends only on the left-right distance from the center line,
	// so every row has the same profile and the crest runs from the bottom edge to the top edge
	return fill([](float x, float) {
		float t = max(0.0f, 1.0f - fabs(x - CENTER_X_MM) / RIDGE_HALF_WIDTH_MM);
		return TERRAIN_BASE_MM + RIDGE_HEIGHT_MM * t;
	});
}

vector<float> crater() {
	// Radial profile in two pieces, joined at the rim crest (r = CRATER_RADIUS_MM):
	//   inside:  straight from the bowl bottom (center) up to the crest, an upside-down cone
	//   outside: straight down from the crest to base sand, like the cone's flank
	const float bottom = TERRAIN_BASE_MM - CRATER_DEPTH_MM;
	const float crest  = TERRAIN_BASE_MM + CRATER_RIM_MM;
	return fill([=](float x, float y) {
		float r = distFromCenter(x, y);
		if (r <= CRATER_RADIUS_MM)
			return bottom + (crest - bottom) * (r / CRATER_RADIUS_MM);
		float t = max(0.0f, 1.0f - (r - CRATER_RADIUS_MM) / CRATER_OUTER_MM);
		return TERRAIN_BASE_MM + CRATER_RIM_MM * t;
	});
}

// Height above base sand of a straight-sided cone with its tip at (cx, cy): full height at the tip, falling
// linearly to 0 at the radius and beyond. The summit terrains are built from these.
static float coneAbove(float x, float y, float cx, float cy, float height, float radius) {
	return height * max(0.0f, 1.0f - hypot(x - cx, y - cy) / radius);
}

vector<float> bump() {
	return fill([](float x, float y) {
		return TERRAIN_BASE_MM + coneAbove(x, y, CENTER_X_MM, CENTER_Y_MM, BUMP_HEIGHT_MM, BUMP_RADIUS_MM);
	});
}

vector<float> twoPiles(float separationMM) {
	// Where the cones overlap, the surface is the taller of the two (max, not sum): like two piles of sand
	// pushed together, the saddle between them is the lower flank, not the two stacked
	const float half = 0.5f * separationMM;
	return fill([=](float x, float y) {
		const float tall  = coneAbove(x, y, CENTER_X_MM - half, CENTER_Y_MM, PILE_TALL_MM, PILE_RADIUS_MM);
		const float shortPile = coneAbove(x, y, CENTER_X_MM + half, CENTER_Y_MM, PILE_SHORT_MM, PILE_RADIUS_MM);
		return TERRAIN_BASE_MM + max(tall, shortPile);
	});
}

vector<float> plateau() {
	// Clamped BEFORE fill adds noise, so the top is flat to within the usual +-0.5 mm, like real sand
	// smoothed with a hand: no two top cells tie exactly, and the noise picks the highest one
	return fill([](float x, float y) {
		const float cone = coneAbove(x, y, CENTER_X_MM, CENTER_Y_MM, PLATEAU_CONE_MM, PLATEAU_RADIUS_MM);
		return TERRAIN_BASE_MM + min(cone, PLATEAU_TOP_MM);
	});
}

vector<float> edgePile() {
	// The standard cone with its tip on the left wall, halfway up: half a cone, as if pushed against the wall.
	// Its peak is in column 0, where the summit search's neighborhoods are cut in half by the wall.
	return fill([](float x, float y) {
		return TERRAIN_BASE_MM + coneAbove(x, y, 0.0f, CENTER_Y_MM, CONE_HEIGHT_MM, CONE_RADIUS_MM);
	});
}

vector<float> shoulder() {
	// The standard cone plus a bump ADDED (summed) on its east flank: a lump stuck to the side of a big pile.
	// The bump rises above the flank on its uphill side too, so it is a local maximum; its downhill side
	// reaches base sand within 150 mm; and it is more than 120 mm from the tip. So local relief calls it a
	// summit of its own, though it is really part of the big pile: the known limitation, kept as a test.
	return fill([](float x, float y) {
		return TERRAIN_BASE_MM + coneAbove(x, y, CENTER_X_MM, CENTER_Y_MM, CONE_HEIGHT_MM, CONE_RADIUS_MM)
			 + coneAbove(x, y, CENTER_X_MM + SHOULDER_OFFSET_MM, CENTER_Y_MM, SHOULDER_HEIGHT_MM, SHOULDER_RADIUS_MM);
	});
}

void addFingerprint(vector<float> &h, float xMM, float yMM) {
	// Cosine-shaped dent: full depth at the center, easing to zero at the rim, so it has no sharp edge
	// (a real fingertip leaves a smooth dimple, and the real grid is blurred anyway)
	const float PI = 3.14159265f;
	for (int j = 0; j < GRID_H; j++) {
		for (int i = 0; i < GRID_W; i++) {
			float r = hypot((i + 0.5f) * CELL_W_MM - xMM, (j + 0.5f) * CELL_H_MM - yMM);
			if (r < PRINT_RADIUS_MM)
				h[j * GRID_W + i] -= PRINT_DEPTH_MM * 0.5f * (1.0f + cos(PI * r / PRINT_RADIUS_MM));
		}
	}
}

bool byName(const string &name, vector<float> &out) {
	if (name == "flat")        out = flat();
	else if (name == "cone")   out = cone();
	else if (name == "ridge")  out = ridge();
	else if (name == "crater") out = crater();
	else if (name == "bump")     out = bump();
	else if (name == "piles20")  out = twoPiles(200.0f);
	else if (name == "piles10")  out = twoPiles(100.0f);
	else if (name == "plateau")  out = plateau();
	else if (name == "edgepile") out = edgePile();
	else if (name == "shoulder") out = shoulder();
	else return false;
	return true;
}

}
