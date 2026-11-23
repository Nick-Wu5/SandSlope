#include "terrain.hpp"
#include <limits>

using namespace std;

static constexpr float NO_DATA = numeric_limits<float>::quiet_NaN();

Terrain::Terrain(int width, int height)
	: w(width), h(height), heightMM(width * height, NO_DATA) {}

void Terrain::update(const vector<uint16_t> &depthMM) {
	for (int i = 0; i < w * h; i++) {
		uint16_t mm = depthMM[i];
		// 0 = no reading (shadow, too close, reflective surface); hole filling comes later
		heightMM[i] = (mm == 0) ? NO_DATA : TERRAIN_FLOOR_MM - (float)mm;
	}
}
