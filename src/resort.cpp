#include "resort.hpp"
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

// Queue priority for a water level: rounded down to kFloodToleranceMm steps, so levels that differ by
// less than sensor noise tie, and the FIFO tie-break (not the noise) decides between them
static float queueLevel(float level) {
	return std::floor(level / kFloodToleranceMm) * kFloodToleranceMm;
}

vector<int> flood(const vector<float> &h, const vector<int> &seeds, const vector<int> &seedLabels) {
	const int n = (int)h.size();
	vector<float> level = h;			// Water surface: a cell's height, or the level it fills to if it's in a pit
	vector<bool> closed(n, false);		// Already reached by the flood (each cell is reached exactly once)
	vector<int> label(n, -1);
	vector<bool> done(n, false);		// Taken off the queue: its label is final
	MinPQ pq;
	uint32_t nextOrder = 0;				// Push counter for the FIFO tie-break: same input, same labels, every run

	// The ocean starts at the outlets, each at its own height
	for (size_t k = 0; k < seeds.size(); k++) {
		const int s = seeds[k];
		if (closed[s]) continue;		// A cell seeded twice keeps its first label
		closed[s] = true;
		label[s] = seedLabels[k];
		pq.push({ queueLevel(h[s]), nextOrder++, s });
	}

	// Always grow from the lowest water level reached so far. A neighbor is claimed by the first cell
	// to reach it, which (because we go lowest first) is the cell with the lowest path to an outlet.
	int nb[8];
	while (!pq.empty()) {
		const PQCell c = pq.top();
		pq.pop();
		const int count = neighbors8(c.idx, nb);

		// Final label, decided now that every neighbor lower than this cell by a queue step is done.
		// On a slope: drain like water, to the steepest-dropping finished neighbor (drop per mm, so a
		// diagonal neighbor has to drop further to win). Needing a drop of a full tolerance keeps noise
		// out of the choice. On flat ground (no such neighbor): keep the label of whichever cell reached
		// this one first, so water spreads evenly across the flat instead of following the noise.
		const ivec2 here = TerrainGrid::cellOf(c.idx);
		float steepest = 0.0f;
		for (int k = 0; k < count; k++) {
			const int m = nb[k];
			const float drop = level[c.idx] - level[m];
			if (!done[m] || drop < kFloodToleranceMm) continue;
			const ivec2 d = TerrainGrid::cellOf(m) - here;
			const float slope = drop / std::hypot(d.x * CELL_W_MM, d.y * CELL_H_MM);
			if (slope > steepest) {
				steepest = slope;
				label[c.idx] = label[m];
			}
		}
		done[c.idx] = true;

		for (int k = 0; k < count; k++) {
			const int m = nb[k];
			if (closed[m]) continue;
			closed[m] = true;
			// A neighbor below the current water level is in a pit: it fills up to that level
			// (and spills out the way the water came in), so it is queued at the water level, not its floor.
			// level stays exact; only the queue's ordering uses the rounded value.
			level[m] = std::max(h[m], level[c.idx]);
			label[m] = label[c.idx];	// Provisional: the first cell to reach it; may change when it's popped
			pq.push({ queueLevel(level[m]), nextOrder++, m });
		}
	}
	return label;
}

vector<int> floodFromBorder(const vector<float> &h) {
	const vector<int> ring = perimeterRing();
	vector<int> ringLabels(ring.size());
	for (int b = 0; b < (int)ring.size(); b++) ringLabels[b] = b;	// Each border cell is its own outlet
	return flood(h, ring, ringLabels);
}

// Ring index k steps from c (negative = counterclockwise), wrapping around the ring of size p
static int ringStep(int c, int k, int p) {
	return ((c + k) % p + p) % p;
}

vector<float> windowScores(const vector<float> &h, const vector<int> &label) {
	const vector<int> ring = perimeterRing();
	const int p = (int)ring.size();
	const int w = kEdgeWindowHalfCells;
	const double cellAreaMM2 = double(CELL_W_MM) * CELL_H_MM;

	// Per outlet b: how many cells drain through it, and the sum of their heights. Summing heights
	// (rather than only counting cells) is what makes a hill face outweigh the same area of flat sand.
	vector<double> sumH(p, 0.0);
	vector<int> cnt(p, 0);
	for (size_t idx = 0; idx < h.size(); idx++) {
		sumH[label[idx]] += h[idx];
		cnt[label[idx]]++;
	}

	vector<float> score(p);
	for (int c = 0; c < p; c++) {
		// Water leaves the window at its lowest border cell, so measure every draining cell's height from there
		float minZ = h[ring[c]];
		double windowSumH = 0.0;
		int windowCnt = 0;
		for (int k = -w; k <= w; k++) {
			const int b = ringStep(c, k, p);
			minZ = std::min(minZ, h[ring[b]]);
			windowSumH += sumH[b];
			windowCnt += cnt[b];
		}
		// sum over cells of (h - minZ) = sumH - minZ * cnt: mm of sand above the outlet, times cell area
		// = mm^3; / 1000 = cm^3. Clamped at 0: cells below the outlet (a filled pit) can make it negative.
		const double volumeMM3 = (windowSumH - double(minZ) * windowCnt) * cellAreaMM2;
		score[c] = float(std::max(0.0, volumeMM3 / 1000.0));
	}
	return score;
}

vector<OutletCandidate> scoreOutlets(const vector<float> &h, const vector<int> &label) {
	const vector<int> ring = perimeterRing();
	const int p = (int)ring.size();
	const int w = kEdgeWindowHalfCells;
	const vector<float> score = windowScores(h, label);

	// Best window center; strict > keeps the first (lowest ring index) on ties, so the pick is deterministic
	auto bestCenter = [&](auto allowed) {
		int best = -1;
		for (int c = 0; c < p; c++)
			if (allowed(c) && (best < 0 || score[c] > score[best])) best = c;
		return best;
	};
	auto ringDistance = [&](int a, int b) { int d = std::abs(a - b); return std::min(d, p - d); };

	const int first = bestCenter([](int) { return true; });
	const int second = bestCenter([&](int c) { return ringDistance(c, first) >= 2 * w + 1; });

	vector<OutletCandidate> candidates;
	for (int c : { first, second }) {
		// The outlet is where the water actually leaves: the window's lowest border cell (first one on ties)
		int lowest = ringStep(c, -w, p);
		for (int k = -w; k <= w; k++) {
			const int b = ringStep(c, k, p);
			if (h[ring[b]] < h[ring[lowest]]) lowest = b;
		}
		candidates.push_back({ ring[lowest], score[c], ringStep(c, -w, p), ringStep(c, w, p) });
	}
	return candidates;
}
