#ifndef TERRAIN_HPP
#define TERRAIN_HPP

#include <cstdint>
#include <vector>

// Sandbox geometry in millimeters -- measure and tune for the physical setup
constexpr float TERRAIN_FLOOR_MM      = 1066.0f;	// Distance from the Kinect down to the sandbox floor
constexpr float TERRAIN_BASE_MM       = 120.0f;		// Untouched base sand level above the floor (4.5-5")
constexpr float TERRAIN_DIG_DEPTH_MM  = 76.0f;		// Deepest expected dig below the base sand (3")
constexpr float TERRAIN_MAX_HEIGHT_MM = 279.0f;		// Tallest expected sand pile above the floor (base + 6", 11" total)

// Stability filter, modeled on FrameFilter from the UC Davis AR Sandbox (Kreylos; see README References).
// Tuned for a Kinect v1 ~1066 mm up: depth comes in ~1.6 mm steps and still sand has window variance under
// ~3 mm^2. If the Kinect moves, re-tune by comparing raw vs stable heights (D) and watching activity() /
// version() while the box is idle
constexpr float  FILTER_VALID_MIN_MM      = -10.0f;							// Below this: sensor error
constexpr float  FILTER_VALID_MAX_MM      = TERRAIN_MAX_HEIGHT_MM + 20.0f;	// Above this: hands/arms, never stored
constexpr int    FILTER_WINDOW_N          = 20;		// Frames per pixel (~0.67 s); lower settles faster but leaks hands
constexpr int    FILTER_MIN_SAMPLES       = FILTER_WINDOW_N / 2;	// Valid samples before a pixel can be stable (warm-up only)
constexpr float  FILTER_MAX_VARIANCE_MM2  = 6.0f;	// Stable at or below this variance (~2x still sand's)
constexpr float  FILTER_HYSTERESIS_MM     = 1.5f;	// Min mean change to update the output, ~1 depth step (stops shimmer)
constexpr float  FILTER_ACTIVITY_FRACTION = 0.005f;	// Active above this fraction of region pixels (idle ~0.03%, hand 2-40%)
constexpr double FILTER_CALM_SEC          = 1.5;	// Calm once activity stays below the threshold this long
constexpr float  FILTER_VERSION_MIN_CHANGE_MM = 5.0f;	// Min commit that counts as real change (noise and drift commit ~1.5-2 mm)
// Real-change commits (summed across frames) that bump the version, ~11 cm^2 of sand.
// Idle sand adds ~6 a minute, so about one spurious bump an hour
constexpr int    FILTER_VERSION_MIN_PIXELS = 400;

// Height map of the sand (mm above the sandbox floor), built from Kinect depth frames:
//   raw:    latest frame as-is (NaN = no reading), for debugging
//   stable: filtered heights that ignore hands and noise; the source of truth for rendering and simulation
class Terrain {
public:
	Terrain(int width, int height);

	// Feed a raw depth frame (millimeters from the sensor, 0 = no reading), taken at time nowSec
	void update(const std::vector<uint16_t> &depthMM, double nowSec);

	// Pixels (w * h, 1 = counted) that count toward activity and the version: the projected area, so the rim
	// and room can't keep the box "active". Filtering still runs everywhere. Default: whole image
	void setRegion(const std::vector<uint8_t> &inRegion);
	int regionPixels() const { return regionCount; }

	int width() const { return w; }
	int height() const { return h; }

	// Row-major stable heights, w * h floats (never NaN: starts at base sand level)
	const std::vector<float> &heights() const { return stableMM; }
	float at(int x, int y) const { return stableMM[y * w + x]; }

	// Row-major raw heights from the latest frame (NaN = no reading)
	const std::vector<float> &rawHeights() const { return rawMM; }

	// Bumps once enough real change builds up (see FILTER_VERSION_*). A dig bumps it many times while hands
	// still move, so rerun analysis when isCalm() and version() differs from the last run
	int version() const { return ver; }
	// Drop change not yet counted in a bump; call on analysis rebuild, which already sees it
	void clearPendingChanges() { pendingChangeCount = 0; }
	// Region pixels active in the latest frame (above-band samples + high-variance windows)
	int activity() const { return activeCount; }
	// Activity above this many pixels means the box is active (FILTER_ACTIVITY_FRACTION of the region)
	int activityThreshold() const { return (int)(FILTER_ACTIVITY_FRACTION * regionCount); }
	// True once activity has stayed below the threshold for FILTER_CALM_SEC
	bool isCalm(double nowSec) const { return nowSec - lastActiveSec >= FILTER_CALM_SEC; }

private:
	int64_t spread(int i) const;	// n^2 * variance of pixel i's window, exact in integers

	int w, h;
	std::vector<float> rawMM;		// Latest frame's heights (NaN = no reading)
	std::vector<float> stableMM;	// Filtered output

	// Last FILTER_WINDOW_N *valid* depths per pixel (mm, 0 = empty slot); pixel i owns circularBuf[i*N .. i*N+N-1].
	// Each pixel's write position advances only on a valid sample, so new samples always replace the oldest
	std::vector<uint16_t> circularBuf;
	std::vector<uint8_t> head;		// Per pixel: index (0..N-1) of its oldest sample, overwritten next

	// Per-pixel running statistics over the valid samples in the window
	std::vector<uint8_t> count;		// Number of valid samples
	std::vector<uint32_t> sum;		// Sum of depths (mm)
	std::vector<uint32_t> sumSq;	// Sum of squared depths (mm^2); at most 20 * 1076^2 ~ 2.3e7, fits easily

	std::vector<uint8_t> inRegion;	// Per pixel: 1 = counted (see setRegion)
	int regionCount;

	int ver = 0;
	int pendingChangeCount = 0;		// Real-change commits since the last bump or clearPendingChanges
	int activeCount = 0;
	int framesSeen = 0;				// Frames received; the box counts as active until the window has filled once
	double lastActiveSec = 0.0;
};

#endif
