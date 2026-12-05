#ifndef TERRAIN_HPP
#define TERRAIN_HPP

#include <cstdint>
#include <vector>

// Sandbox geometry in millimeters -- measure and tune for the physical setup
constexpr float TERRAIN_FLOOR_MM      = 1016.0f;	// Distance from the Kinect down to the sandbox floor
constexpr float TERRAIN_BASE_MM       = 127.0f;		// Untouched base sand level above the floor (5")
constexpr float TERRAIN_DIG_DEPTH_MM  = 76.0f;		// Deepest expected dig below the base sand (3")
constexpr float TERRAIN_MAX_HEIGHT_MM = 203.0f;		// Tallest expected sand pile above the floor (base + 3")

// Height map of the sand, built from Kinect depth frames.
// Heights are millimeters above the sandbox floor; NaN marks pixels with no reading.
// This is the single source of truth for both rendering (uploaded as a float
// texture) and simulation (runs, skiers).
class Terrain {
public:
	Terrain(int width, int height);

	// Rebuild the height map from a raw depth frame (millimeters from the sensor, 0 = no reading)
	void update(const std::vector<uint16_t> &depthMM);

	int width() const { return w; }
	int height() const { return h; }

	// Row-major heights, w * h floats
	const std::vector<float> &heights() const { return heightMM; }
	float at(int x, int y) const { return heightMM[y * w + x]; }

private:
	int w, h;
	std::vector<float> heightMM;
};

#endif
