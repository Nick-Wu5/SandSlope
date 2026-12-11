#include "analysis/runs.hpp"
#include <algorithm>
#include <cmath>

using namespace std;
using namespace glm;

float stepDistMm(int a, int b) {
	const ivec2 d = TerrainGrid::cellOf(b) - TerrainGrid::cellOf(a);
	return std::hypot(d.x * CELL_W_MM, d.y * CELL_H_MM);
}

float stepSlopeDeg(const vector<float> &h, int a, int b) {
	// dz/dx for one step: the height change over the distance between the two cell centers
	return degrees(std::atan(std::fabs(h[b] - h[a]) / stepDistMm(a, b)));
}

float stepCostMm(float distMm, float slopeDeg) {
	const float t = slopeDeg / kMaxRunSlopeDeg;		// 0 on the flat, just under 1 at the cliff limit
	return distMm * (1.0f + kSteepPenalty * t * t);
}

RunSearch searchFromBases(const vector<float> &h, const vector<Base> &bases) {
	const int n = (int)h.size();
	RunSearch s;
	s.cost.assign(n, INFINITY);
	s.next.assign(n, kNextUnreached);
	s.hiMark.assign(n, 0.0f);
	vector<bool> done(n, false);	// Taken off the queue at its final cost
	MinPQ pq;
	uint32_t nextOrder = 0;			// Push counter: equal costs come out first-in, first-out

	// Every base cell starts at cost 0: one search from all of them at once, so each cell ends up with the
	// cheapest path to whichever base is cheapest for it
	for (const Base &b : bases) {
		for (int c : b.cells) {
			if (s.cost[c] == 0.0f) continue;	// Already seeded (regions don't overlap, but cheap to guard)
			s.cost[c] = 0.0f;
			s.next[c] = kNextAtBase;
			s.hiMark[c] = h[c];
			pq.push({ 0.0f, nextOrder++, c });
		}
	}

	int nb[8];
	while (!pq.empty()) {
		const PQCell top = pq.top();
		pq.pop();
		const int c = top.idx;
		// A cell can be in the queue several times (pushed again each time its cost improved). Only its first
		// pop counts: that one has its lowest cost, and every later copy is stale.
		if (done[c]) continue;
		done[c] = true;

		const int count = neighbors8(c, nb);
		for (int k = 0; k < count; k++) {
			const int m = nb[k];
			if (done[m]) continue;
			// The search goes uphill from the base; the skier goes the other way, from m down through c.
			// No climbing: m may not sit more than kMaxClimbMm below the highest point between c and the base
			if (h[m] < s.hiMark[c] - kMaxClimbMm) continue;
			// No cliffs
			const float slope = stepSlopeDeg(h, c, m);
			if (slope >= kMaxRunSlopeDeg) continue;

			const float newCost = s.cost[c] + stepCostMm(stepDistMm(c, m), slope);
			if (newCost < s.cost[m]) {
				s.cost[m] = newCost;
				s.next[m] = c;		// One step from m toward the base
				s.hiMark[m] = std::max(s.hiMark[c], h[m]);
				pq.push({ newCost, nextOrder++, m });
			}
		}
	}
	return s;
}

int countUnreached(const RunSearch &search) {
	return (int)std::count(search.next.begin(), search.next.end(), kNextUnreached);
}

bool traceToBase(const RunSearch &search, int from, vector<int> &cells) {
	cells.clear();
	if (search.next[from] == kNextUnreached) return false;
	// The search already found the whole path: each cell names its next step, so a run is just a walk down the tree
	const int maxSteps = GRID_W * GRID_H;
	for (int at = from; ; at = search.next[at]) {
		cells.push_back(at);
		if (search.next[at] == kNextAtBase) return true;
		if ((int)cells.size() > maxSteps) { cells.clear(); return false; }	// Can only be a loop
	}
}

float maxClimbMm(const vector<float> &z) {
	float lowest = INFINITY, climb = 0.0f;
	for (float zi : z) {
		lowest = std::min(lowest, zi);
		climb = std::max(climb, zi - lowest);
	}
	return climb;
}

vector<int> fallLine(const vector<float> &h, const RunSearch &search, int from) {
	vector<int> cells = { from };
	float along = 0.0f;
	int nb[8];
	while (along < kLeadInMm && search.next[cells.back()] != kNextAtBase) {
		const int c = cells.back();
		int best = -1;
		float bestDrop = 0.0f;		// Drop per mm of the best step so far; only strictly downhill steps qualify
		const int count = neighbors8(c, nb);
		for (int k = 0; k < count; k++) {
			const int m = nb[k];
			// Only cells with a path on to a base (so the run can continue from wherever the fall line stops),
			// and never over a cliff
			if (search.next[m] == kNextUnreached || stepSlopeDeg(h, c, m) >= kMaxRunSlopeDeg) continue;
			const float drop = (h[c] - h[m]) / stepDistMm(c, m);
			if (drop > bestDrop) { bestDrop = drop; best = m; }	// Strict >: ties keep the first neighbor
		}
		if (best < 0) break;		// Nothing lower around: the fall line ends here
		along += stepDistMm(c, best);
		cells.push_back(best);
	}
	return cells;
}

int startCell(const Summit &s, int slot) {
	const float angle = radians(360.0f / kStartSlots * slot);
	const vec2 p = vec2(s.xMm, s.yMm) + kStartRingMm * vec2(std::cos(angle), std::sin(angle));
	// The cell containing p is the one whose center is nearest (cells tile the box)
	const ivec2 c(int(std::floor(p.x / CELL_W_MM)), int(std::floor(p.y / CELL_H_MM)));
	return TerrainGrid::inGrid(c) ? TerrainGrid::cellIndex(c) : -1;
}

vector<RawRun> traceRawRuns(const vector<float> &h, const RunSearch &search, const vector<Summit> &summits,
							 const vector<Base> &bases) {
	vector<RawRun> runs;
	vector<int> rest;
	for (int si = 0; si < (int)summits.size(); si++) {
		for (int slot = 0; slot < kStartSlots; slot++) {
			const int start = startCell(summits[si], slot);
			if (start < 0 || search.next[start] == kNextUnreached) continue;	// Off the grid, or no path: no run
			RawRun r{ si, slot, {}, {}, -1, 0 };
			// Down its own face first, then the pointers the rest of the way. The fall line only visits reached
			// cells, so the pointers always continue from where it stops.
			r.cells = fallLine(h, search, start);
			r.leadInCells = (int)r.cells.size();
			if (!traceToBase(search, r.cells.back(), rest)) continue;
			r.cells.insert(r.cells.end(), rest.begin() + 1, rest.end());	// rest[0] is the fall line's last cell

			// Arc length: running sum of the step lengths
			r.arcMm.push_back(0.0f);
			for (size_t k = 1; k < r.cells.size(); k++) r.arcMm.push_back(r.arcMm.back() + stepDistMm(r.cells[k - 1], r.cells[k]));
			// The base it ends at: whichever region holds its last cell (the search doesn't store bases per cell)
			for (int b = 0; b < (int)bases.size() && r.baseId < 0; b++)
				if (std::find(bases[b].cells.begin(), bases[b].cells.end(), r.cells.back()) != bases[b].cells.end()) r.baseId = b;
			runs.push_back(std::move(r));
		}
	}
	return runs;
}

float joinDistanceMm(const RawRun &a, const RawRun &b) {
	// Runs are ~50-130 cells, so comparing every pair of cells is a few thousand comparisons: simpler than a lookup
	// table, and cheap at up to 15 pairs per summit
	float best = INFINITY;
	for (size_t i = 0; i < a.cells.size(); i++)
		for (size_t j = 0; j < b.cells.size(); j++)
			if (a.cells[i] == b.cells[j]) best = std::min(best, std::min(a.arcMm[i], b.arcMm[j]));
	return best;
}

bool sameFace(const RawRun &a, const RawRun &b) {
	return joinDistanceMm(a, b) <= kSameFaceJoinMm;
}

// Share of a's length lying within kRunStripWidthMm of b: each step of a counts (by its length) if the cell it
// steps to is that close to some cell of b
static float coveredShare(const RawRun &a, const RawRun &b) {
	if (a.lengthMm() <= 0.0f) return 0.0f;
	const float near2 = kRunStripWidthMm * kRunStripWidthMm;	// Squared distances: no square root per comparison
	float covered = 0.0f;
	for (size_t k = 1; k < a.cells.size(); k++) {
		const vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(a.cells[k]));
		for (int c : b.cells) {
			const vec2 d = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(c)) - p;
			if (dot(d, d) < near2) { covered += a.arcMm[k] - a.arcMm[k - 1]; break; }
		}
	}
	return covered / a.lengthMm();
}

float overlapFraction(const RawRun &a, const RawRun &b) {
	// Both ways round: a short run lying alongside a long one covers little of the long one but is itself covered
	return std::max(coveredShare(a, b), coveredShare(b, a));
}

bool redundant(const RawRun &a, const RawRun &b) {
	return sameFace(a, b) || overlapFraction(a, b) > kMaxRunOverlap;
}

float smallestSlotGapDeg(vector<int> slots) {
	if (slots.empty()) return 0.0f;
	const float slotDeg = 360.0f / kStartSlots;
	std::sort(slots.begin(), slots.end());
	// Going around the circle: the wrap from the last slot back to the first, then each consecutive pair
	float smallest = 360.0f - slotDeg * (slots.back() - slots.front());
	for (size_t k = 1; k < slots.size(); k++) smallest = std::min(smallest, slotDeg * (slots[k] - slots[k - 1]));
	return smallest;
}

vector<int> pickSummitFaces(const vector<RawRun> &raw, const vector<int> &candidates, int maxRuns) {
	// Try every subset (at most 2^6 = 64 for 6 slots; only those of size 1..maxRuns count) and keep the best.
	// Candidates are in slot order (traceRawRuns lists runs by slot), so a subset's indices come out in slot order too.
	const int n = (int)candidates.size();
	// Which pairs can't be kept together, worked out once: every subset below reuses them
	vector<vector<bool>> clash(n, vector<bool>(n, false));
	for (int a = 0; a < n; a++)
		for (int b = a + 1; b < n; b++)
			clash[a][b] = clash[b][a] = redundant(raw[candidates[a]], raw[candidates[b]]);

	vector<int> best, bestSlots;
	float bestGap = -1.0f;
	for (unsigned mask = 1; mask < (1u << n); mask++) {
		vector<int> members, set, slots;	// Positions in candidates; indices into raw; their slots
		for (int k = 0; k < n; k++)
			if (mask & (1u << k)) { members.push_back(k); set.push_back(candidates[k]); slots.push_back(raw[candidates[k]].slot); }
		if ((int)set.size() > maxRuns) continue;

		bool valid = true;		// No two runs in the set on the same face, or painted over each other
		for (size_t a = 0; a < members.size() && valid; a++)
			for (size_t b = a + 1; b < members.size() && valid; b++)
				if (clash[members[a]][members[b]]) valid = false;
		if (!valid) continue;

		// Better = more faces covered (a set that got here already has one run per face); then wider spread;
		// then lower slot numbers (vector < compares them in order)
		const float gap = smallestSlotGapDeg(slots);
		const bool better = set.size() != best.size() ? set.size() > best.size()
						  : gap != bestGap            ? gap > bestGap
													  : slots < bestSlots;
		if (better) { best = set; bestSlots = slots; bestGap = gap; }
	}
	return best;
}

vector<int> chooseResortRuns(const vector<RawRun> &raw, int summitCount) {
	vector<int> chosen;
	for (int si = 0; si < summitCount && (int)chosen.size() < kMaxRunsTotal; si++) {
		// This summit's runs, minus any that would be painted over a run a taller summit already kept. Done before
		// choosing, so the places they would have taken go to this summit's other faces instead.
		vector<int> candidates;
		for (int k = 0; k < (int)raw.size(); k++) {
			if (raw[k].summitIdx != si) continue;
			bool overlapsKept = false;
			for (int kept : chosen) overlapsKept = overlapsKept || overlapFraction(raw[k], raw[kept]) > kMaxRunOverlap;
			if (!overlapsKept) candidates.push_back(k);
		}
		// Taller summits come first and fill the cap. A summit with fewer places left is asked for its best set of
		// that size: with 2 places, opposite faces (0, 3) beat the first two of its best three (0, 2 of 0, 2, 4).
		const int placesLeft = std::min(kMaxRunsPerSummit, kMaxRunsTotal - (int)chosen.size());
		for (int k : pickSummitFaces(raw, candidates, placesLeft)) chosen.push_back(k);
	}
	return chosen;
}
