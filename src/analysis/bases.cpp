#include "analysis/bases.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

using namespace std;
using namespace glm;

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

	// The water starts at the seeds, each at its own height
	for (size_t k = 0; k < seeds.size(); k++) {
		const int s = seeds[k];
		if (closed[s]) continue;		// A cell seeded twice keeps its first label
		closed[s] = true;
		label[s] = seedLabels[k];
		pq.push({ queueLevel(h[s]), nextOrder++, s });
	}

	// Always grow from the lowest water level reached so far. A neighbor is claimed by the first cell
	// to reach it, which (because we go lowest first) is the cell with the lowest path to a seed.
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

bool keepCamp(float bestScore, float score, bool wasPresent) {
	// Two thresholds instead of one: a camp that is already a base stays until its share drops below the lower OFF
	// ratio, but a new one must reach the higher ON ratio. In between, it keeps whatever it was.
	const float ratio = score / bestScore;
	return wasPresent ? ratio >= kBaseOffRatio : ratio >= kBaseOnRatio;
}

bool hadBaseNear(const vector<Base> *prevBases, int centerIdx) {
	if (!prevBases) return false;	// First run: nothing was there before
	const vec2 here = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(centerIdx));
	for (const Base &b : *prevBases)
		if (distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(b.centerIdx)), here) <= kBaseMatchRadiusMm)
			return true;
	return false;
}

// ---- Base camps -------------------------------------------------------------------------------

vector<Offset> campDisk() {
	return diskOffsets(0.5f * kCampDiameterMm, CELL_W_MM, CELL_H_MM, true);
}

vector<int> campCells(int centerIdx) {
	const ivec2 c = TerrainGrid::cellOf(centerIdx);
	vector<int> cells;
	for (const Offset &o : campDisk()) {
		const ivec2 p = c + ivec2(o.di, o.dj);
		if (TerrainGrid::inGrid(p)) cells.push_back(TerrainGrid::cellIndex(p));
	}
	return cells;
}

vector<CampStats> campStatsMap(const vector<float> &h) {
	const vector<Offset> disk = campDisk();
	// How far the disk reaches from its center, in cells: a camp fits if its center is at least this far from
	// every wall. Same for every center, so it is worked out once.
	int reachI = 0, reachJ = 0;
	for (const Offset &o : disk) {
		reachI = std::max(reachI, std::abs(o.di));
		reachJ = std::max(reachJ, std::abs(o.dj));
	}

	vector<CampStats> stats(h.size(), CampStats{ false, 0.0f, 0.0f });
	for (int j = reachJ; j < GRID_H - reachJ; j++) {
		for (int i = reachI; i < GRID_W - reachI; i++) {
			// Every cell of the disk is in the box here, so no bounds checks inside
			double sum = 0.0;
			float lo = std::numeric_limits<float>::max(), hi = std::numeric_limits<float>::lowest();
			for (const Offset &o : disk) {
				const float z = h[TerrainGrid::cellIndex(ivec2(i + o.di, j + o.dj))];
				sum += z;
				lo = std::min(lo, z);
				hi = std::max(hi, z);
			}
			stats[TerrainGrid::cellIndex(ivec2(i, j))] = { true, float(sum / disk.size()), hi - lo };
		}
	}
	return stats;
}

bool campFlat(const CampStats &s) {
	return s.fits && s.reliefMm <= kCampMaxReliefMm;
}

// True if cell idx is at least kCampSeparationMm from every center in others
static bool farFromAll(int idx, const vector<int> &others) {
	const vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx));
	for (int other : others)
		if (distance(p, TerrainGrid::cellCenterMM(TerrainGrid::cellOf(other))) < kCampSeparationMm) return false;
	return true;
}

int lowestCamp(const vector<CampStats> &stats, const vector<int> &awayFrom) {
	int best = -1;
	for (int idx = 0; idx < (int)stats.size(); idx++) {
		if (!campFlat(stats[idx])) continue;
		// Strict <: on equal means the lower index (found first) stays, so the pick never depends on anything
		// but the heights
		if (best >= 0 && stats[idx].meanMm >= stats[best].meanMm) continue;
		if (!farFromAll(idx, awayFrom)) continue;
		best = idx;
	}
	return best;
}

int stickyCamp(const vector<CampStats> &stats, int lowest, int previous, const vector<int> &awayFrom) {
	if (lowest < 0 || previous < 0) return lowest;	// No flat ground now (then the old spot isn't flat either), or no old spot
	const bool stillGood = campFlat(stats[previous]) && farFromAll(previous, awayFrom) &&
						   stats[previous].meanMm <= stats[lowest].meanMm + kCampStickMm;
	return stillGood ? previous : lowest;
}

vector<int> campDrainage(const vector<float> &h, const vector<int> &camps) {
	vector<int> seeds, labels;
	for (int k = 0; k < (int)camps.size(); k++)
		for (int idx : campCells(camps[k])) {
			seeds.push_back(idx);
			labels.push_back(k);
		}
	return flood(h, seeds, labels);
}

vector<float> campScores(const vector<float> &h, const vector<int> &camps, const vector<CampStats> &stats,
						 const vector<int> &drainsTo) {
	// Sum of (height above the camp) over the cells that drain to it, times cell area: mm^3, / 1000 = cm^3.
	// Each cell is clamped at 0 on its own, so sand lying below a camp (a dip on the way) doesn't cancel out a pile.
	const double cellAreaMM2 = double(CELL_W_MM) * CELL_H_MM;
	vector<double> sum(camps.size(), 0.0);
	for (size_t idx = 0; idx < h.size(); idx++) {
		const int k = drainsTo[idx];
		if (k < 0) continue;
		sum[k] += std::max(0.0f, h[idx] - stats[camps[k]].meanMm);
	}
	vector<float> score(camps.size());
	for (size_t k = 0; k < camps.size(); k++) score[k] = float(sum[k] * cellAreaMM2 / 1000.0);
	return score;
}
