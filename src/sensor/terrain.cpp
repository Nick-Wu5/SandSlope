#include "sensor/terrain.hpp"
#include <cmath>
#include <limits>

using namespace std;

static constexpr float NO_DATA = numeric_limits<float>::quiet_NaN();

Terrain::Terrain(int width, int height)
	: w(width), h(height),
	  rawMM(width * height, NO_DATA),
	  stableMM(width * height, TERRAIN_BASE_MM),	// Start as flat base sand until real readings commit
	  circularBuf(FILTER_WINDOW_N * width * height, 0),
	  head(width * height, 0),
	  count(width * height, 0), sum(width * height, 0), sumSq(width * height, 0),
	  inRegion(width * height, 1), regionCount(width * height) {}	// Whole image until setRegion

void Terrain::setRegion(const vector<uint8_t> &region) {
	inRegion = region;
	regionCount = 0;
	for (uint8_t r : inRegion) regionCount += r ? 1 : 0;
}

void Terrain::update(const vector<uint16_t> &depthMM, double nowSec) {
	activeCount = 0;

	for (int i = 0; i < w * h; i++) {
		// 1. Classify the new sample
		bool counted = inRegion[i];		// Only region pixels count toward activity and the version
		uint32_t mm = depthMM[i];
		float heightMM = TERRAIN_FLOOR_MM - (float)mm;
		bool noReading = mm == 0;			// Shadow, too close, reflective surface
		bool aboveBand = !noReading && heightMM > FILTER_VALID_MAX_MM;		// Almost certainly a hand, arm or head
		bool valid     = !noReading && !aboveBand && heightMM >= FILTER_VALID_MIN_MM;	// Inside the band: plausible sand
		rawMM[i] = noReading ? NO_DATA : heightMM;
		if (counted && aboveBand)			// The only way a hovering hand shows up: it never enters the window
			activeCount++;

		// 2. Retain valids: only a valid new sample enters the window, replacing this pixel's oldest one.
		//    An invalid sample leaves the window and the statistics alone, so pixels that drop out often
		//    (steep pile edges) keep a full window and keep updating.
		if (valid) {
			uint16_t &oldest = circularBuf[i * FILTER_WINDOW_N + head[i]];
			uint32_t oldVal = oldest;
			if (oldVal != 0) {		// Evict the oldest sample, if the window is already full
				count[i]--;
				sum[i] -= oldVal;
				sumSq[i] -= oldVal * oldVal;
			}
			oldest = (uint16_t)mm;
			count[i]++;
			sum[i] += mm;
			sumSq[i] += mm * mm;
			head[i] = (uint8_t)((head[i] + 1) % FILTER_WINDOW_N);
		}

		// 3. Stability test: enough valid samples, and variance under the limit
		int64_t n = count[i];
		if (n < FILTER_MIN_SAMPLES)				// Still warming up (or never seen): keep the last stable value, not activity
			continue;
		if ((double)spread(i) > (double)FILTER_MAX_VARIANCE_MM2 * (double)(n * n)) {	// variance > max, without dividing
			if (counted) activeCount++;			// Enough data but moving: sand being dug, or a hand in the band
			continue;							// Keep the last stable value
		}

		// 4. Hysteresis: commit the window mean only if it moved far enough from the current output
		float meanHeight = TERRAIN_FLOOR_MM - (float)sum[i] / (float)n;
		float change = fabs(meanHeight - stableMM[i]);
		if (change >= FILTER_HYSTERESIS_MM) {
			stableMM[i] = meanHeight;
			// Real sand changes commit in one big jump once the window refills; noise and drift commit ~1 depth step
			if (counted && change >= FILTER_VERSION_MIN_CHANGE_MM) pendingChangeCount++;
		}
	}

	// Version: enough real change has built up (a dig's commits arrive over several frames, so they're summed)
	if (pendingChangeCount >= FILTER_VERSION_MIN_PIXELS) {
		ver++;
		pendingChangeCount = 0;
	}

	// Calm timer: any active frame (or an unfilled window at startup) restarts it
	framesSeen++;
	if (activeCount > activityThreshold() || framesSeen < FILTER_WINDOW_N)
		lastActiveSec = nowSec;
}

// n^2 * variance = n*sumSq - sum^2, exact in integers (no floating-point cancellation).
// int64: n*sumSq and sum^2 each reach ~4.6e8, too close to the uint32 limit.
int64_t Terrain::spread(int i) const {
	int64_t n = count[i];
	return n * (int64_t)sumSq[i] - (int64_t)sum[i] * (int64_t)sum[i];
}
