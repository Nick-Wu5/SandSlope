#ifndef TERRAIN_HPP
#define TERRAIN_HPP

#include <cstdint>
#include <vector>

// Sandbox geometry in millimeters -- measure and tune for the physical setup
constexpr float TERRAIN_FLOOR_MM      = 1066.0f;	// Distance from the Kinect down to the sandbox floor
constexpr float TERRAIN_BASE_MM       = 120.0f;		// Untouched base sand level above the floor (4.5-5")
constexpr float TERRAIN_DIG_DEPTH_MM  = 76.0f;		// Deepest expected dig below the base sand (3")
constexpr float TERRAIN_MAX_HEIGHT_MM = 279.0f;		// Tallest expected sand pile above the floor (base + 6", 11" total)

// Stability filter (modeled on SARndbox's FrameFilter).
// Tuned on this sandbox (Kinect v1 ~1066 mm above the floor). At that distance the Kinect reports depth in
// ~1.6 mm steps, and still sand shows a window variance under ~3 mm^2. Re-check these if the Kinect is moved or
// swapped: compare raw and stable heights with D, and watch activity() / version() while the box is idle.
constexpr float  FILTER_VALID_MIN_MM      = -10.0f;							// Samples below this height are sensor errors
constexpr float  FILTER_VALID_MAX_MM      = TERRAIN_MAX_HEIGHT_MM + 20.0f;	// Samples above this are hands/arms: never stored
constexpr int    FILTER_WINDOW_N          = 20;			// Frames of history per pixel (~0.67 s at 30 fps); a dig settles in ~1 s.
														// Lower = faster settle but more hand leak
constexpr int    FILTER_MIN_SAMPLES       = FILTER_WINDOW_N / 2;	// Valid samples needed before a pixel can be stable (warm-up only:
																// invalid samples never evict, so the count never drops once reached)
constexpr float  FILTER_MAX_VARIANCE_MM2  = 6.0f;		// Stable when the window's variance is at most this: ~2x still sand's
														// variance, so idle sand stays stable while moving sand and hands don't
constexpr float  FILTER_HYSTERESIS_MM     = 1.5f;		// Output only moves when the mean moves at least this far, about one
														// depth step (stops contour shimmer)
constexpr float  FILTER_ACTIVITY_FRACTION = 0.005f;		// Box is "active" when more than this fraction of region pixels show
														// activity (idle sand sits at ~0.02-0.05%; a hand is 2-40%)
constexpr double FILTER_CALM_SEC          = 1.5;		// Calm once activity has stayed below the threshold this long
constexpr float  FILTER_VERSION_MIN_CHANGE_MM = 5.0f;	// A commit counts as a real change only if it moves at least this far:
														// depth-step flips and warm-up drift commit thousands of pixels at
														// once, but each by only ~1.5-2 mm
constexpr int    FILTER_VERSION_MIN_PIXELS = 400;		// Real-change commits, summed across frames, that bump the version
														// (~11 cm^2: the calibrated area is ~2.8 mm^2 per Kinect pixel);
														// the sum restarts at each analysis rebuild (clearPendingChanges).
														// Idle sand adds ~6 per minute (measured), so about one spurious bump an hour

// Height map of the sand, built from Kinect depth frames.
// Heights are millimeters above the sandbox floor.
// Two maps are kept:
//   raw:    the latest frame as-is (NaN = no reading), for debugging only
//   stable: per-pixel filtered heights that ignore hands and sensor noise; the single source of
//           truth for rendering (uploaded as a float texture) and simulation (runs, skiers)
class Terrain {
public:
	Terrain(int width, int height);

	// Feed a raw depth frame (millimeters from the sensor, 0 = no reading), taken at time nowSec
	void update(const std::vector<uint16_t> &depthMM, double nowSec);

	// Pixels that count toward activity and the version (w * h flags, 1 = counted):
	// the projected area, so the rim, walls and room outside it can't keep the box "active".
	// The filter itself still runs on every pixel. Defaults to the whole image.
	void setRegion(const std::vector<uint8_t> &inRegion);
	int regionPixels() const { return regionCount; }

	int width() const { return w; }
	int height() const { return h; }

	// Row-major stable heights, w * h floats (never NaN: starts at base sand level)
	const std::vector<float> &heights() const { return stableMM; }
	float at(int x, int y) const { return stableMM[y * w + x]; }

	// Row-major raw heights from the latest frame (NaN = no reading)
	const std::vector<float> &rawHeights() const { return rawMM; }

	// Bumped once FILTER_VERSION_MIN_PIXELS region pixels have committed a change of at least
	// FILTER_VERSION_MIN_CHANGE_MM (summed across frames). Compare it for equality only: a dig bumps it many
	// times while hands are still moving, so rerun analysis when isCalm() and version() differs from the last run
	int version() const { return ver; }
	// Forget the change commits that haven't bumped the version yet. Call when the analysis is rebuilt: it already
	// sees those changes, so only what changes after it should count toward the next bump
	void clearPendingChanges() { pendingChangeCount = 0; }
	// Region pixels showing activity in the latest frame (above-band samples + stable-window pixels with high variance)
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

	// Per-pixel circular buffer of the last FILTER_WINDOW_N *valid* raw sensor depths (mm), pixel-major:
	// pixel i owns circularBuf[i*N .. i*N + N-1]; 0 = empty slot (only before the window first fills).
	// Each pixel has its own write position that advances only on a valid sample, so a new sample
	// always replaces that pixel's oldest one, even if the pixel drops out often.
	std::vector<uint16_t> circularBuf;
	std::vector<uint8_t> head;		// Per pixel: index (0..N-1) of its oldest sample, overwritten next

	// Per-pixel running statistics over the valid samples in the window
	std::vector<uint8_t> count;		// Number of valid samples
	std::vector<uint32_t> sum;		// Sum of depths (mm)
	std::vector<uint32_t> sumSq;	// Sum of squared depths (mm^2); at most 20 * 1076^2 ~ 2.3e7, fits easily

	std::vector<uint8_t> inRegion;	// Per pixel: 1 = counted (see setRegion)
	int regionCount;

	int ver = 0;
	int pendingChangeCount = 0;		// Region commits of at least FILTER_VERSION_MIN_CHANGE_MM since the last version bump
									// or clearPendingChanges
	int activeCount = 0;
	int framesSeen = 0;				// Frames received; the box counts as active until the window has filled once
	double lastActiveSec = 0.0;
};

#endif
