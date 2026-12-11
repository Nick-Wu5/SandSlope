#include "analysis/summits.hpp"
#include <algorithm>
#include <cmath>
#include "analysis/params.hpp"

using namespace std;

vector<Offset> diskOffsets(float radiusMm, float cellW, float cellH, bool includeCenter) {
	// Scan the bounding square of the circle, in cells, and keep the offsets inside the circle.
	// The square's half-width is rounded up, so no cell the circle reaches is missed.
	vector<Offset> out;
	const int maxDi = (int)std::ceil(radiusMm / cellW);
	const int maxDj = (int)std::ceil(radiusMm / cellH);
	for (int dj = -maxDj; dj <= maxDj; dj++) {
		for (int di = -maxDi; di <= maxDi; di++) {
			if (!includeCenter && di == 0 && dj == 0) continue;
			const float x = di * cellW, y = dj * cellH;		// Offset in mm on the sand
			const float d = std::sqrt(x * x + y * y);
			if (d <= radiusMm) out.push_back({ di, dj, d });
		}
	}

	// Nearest first. On a slope the cell that beats a candidate is almost always adjacent, so the candidate
	// test (which stops at the first neighbor that beats the cell) usually ends after a comparison or two.
	// The tie-break (dj, then di) only fixes the order of equally distant offsets, so it is the same every run.
	std::sort(out.begin(), out.end(), [](const Offset &a, const Offset &b) {
		if (a.distMm != b.distMm) return a.distMm < b.distMm;
		if (a.dj != b.dj) return a.dj < b.dj;
		return a.di < b.di;
	});
	return out;
}

bool beats(int n, int c, const vector<float> &h) {
	// Exact float equality is deliberate: only truly identical heights need the tie-break. Near-equal
	// heights (noise) are already ordered by their values.
	return h[n] > h[c] || (h[n] == h[c] && n < c);
}

bool isCandidate(int i, int j, const vector<float> &h, const vector<Offset> &disk, int gridW, int gridH,
				 long long *comparisons) {
	const int c = j * gridW + i;
	long long made = 0;
	bool candidate = true;
	for (const Offset &o : disk) {		// Nearest first
		const int ni = i + o.di, nj = j + o.dj;
		if (ni < 0 || ni >= gridW || nj < 0 || nj >= gridH) continue;	// Off the grid: no sand there to compare
		made++;
		// One neighbor that beats it is enough to disqualify it, and nothing later in the list can undo
		// that, so stop here. Only cells that survive the whole list are candidates.
		if (beats(nj * gridW + ni, c, h)) { candidate = false; break; }
	}
	if (comparisons) *comparisons += made;
	return candidate;
}

vector<int> findCandidates(const vector<float> &h, int gridW, int gridH, const vector<Offset> &disk,
						   long long *comparisons) {
	// Every cell, brute force: at 160 x 128 cells and 220 offsets that's at most ~4.5 M comparisons, and the
	// early return cuts it to a handful per cell. No cleverness needed at this size.
	vector<int> out;
	for (int j = 0; j < gridH; j++)
		for (int i = 0; i < gridW; i++)
			if (isCandidate(i, j, h, disk, gridW, gridH, comparisons)) out.push_back(j * gridW + i);
	return out;
}

float reliefAt(int i, int j, const vector<float> &h, const vector<Offset> &disk, int gridW, int gridH) {
	// Measured from the LOWEST nearby cell, not from a fixed base sand level: the box floor isn't level and
	// people dig, so "height above 127 mm" would rank piles by where they stand, not by how far they rise
	// above their own surroundings. No early return here: the minimum needs every cell in the disk
	// (only ~a few candidates per rebuild get this far, so ~3,000 reads each is nothing).
	const float here = h[j * gridW + i];
	float lowest = here;
	for (const Offset &o : disk) {
		const int ni = i + o.di, nj = j + o.dj;
		if (ni < 0 || ni >= gridW || nj < 0 || nj >= gridH) continue;	// Off the grid: no sand there
		lowest = std::min(lowest, h[nj * gridW + ni]);
	}
	return here - lowest;
}

void splitByRelief(const vector<int> &candidates, const vector<float> &h, const vector<Offset> &disk,
				   int gridW, int gridH, vector<SummitCandidate> &qualifying, vector<SummitCandidate> &rejected) {
	qualifying.clear();
	rejected.clear();
	for (int c : candidates) {
		const int i = c % gridW, j = c / gridW;
		const SummitCandidate sc{ c, h[c], reliefAt(i, j, h, disk, gridW, gridH) };
		// The relief threshold: the one place a candidate is judged tall enough to be a summit
		(sc.reliefMm >= kSummitMinReliefMm ? qualifying : rejected).push_back(sc);
	}
}

void mergeNearby(const vector<SummitCandidate> &qualifying, int gridW, float cellW, float cellH,
				 vector<SummitCandidate> &kept, vector<SummitCandidate> &merged) {
	kept.clear();
	merged.clear();

	// Highest first. Then whenever two candidates are close, the higher one is looked at first and kept
	// (nothing higher than the highest can be in the way), so by the time the lower one comes up, it finds
	// the higher one already kept and is dropped. The index tie-break makes this a total order: equal heights
	// always come out in the same order, so the same input always gives the same summits in the same order.
	vector<SummitCandidate> order = qualifying;
	std::sort(order.begin(), order.end(), [](const SummitCandidate &a, const SummitCandidate &b) {
		return a.heightMm != b.heightMm ? a.heightMm > b.heightMm : a.idx < b.idx;
	});

	// Distance in mm between two cells, from their cell offset and the real cell size
	auto distMm = [&](int a, int b) {
		const float dx = (a % gridW - b % gridW) * cellW, dy = (a / gridW - b / gridW) * cellH;
		return std::sqrt(dx * dx + dy * dy);
	};

	// Compared against kept summits only, never against ones already dropped: a dropped candidate has been
	// absorbed by a higher summit and doesn't block anything itself. A handful of qualifying candidates per
	// rebuild, so checking every kept summit is nothing.
	for (const SummitCandidate &c : order) {
		bool nearKept = false;
		for (const SummitCandidate &k : kept)
			if (distMm(c.idx, k.idx) < kSummitMergeRadiusMm) { nearKept = true; break; }
		(nearKept ? merged : kept).push_back(c);
	}
}

vector<Summit> findSummits(const vector<float> &h, int gridW, int gridH, float cellW, float cellH, SummitDebug *debug) {
	// The two neighborhoods, built once per search and shared by every cell (see diskOffsets)
	const vector<Offset> peakDisk = diskOffsets(kSummitPeakRadiusMm, cellW, cellH, false);
	const vector<Offset> reliefDisk = diskOffsets(kSummitReliefRadiusMm, cellW, cellH, true);

	const vector<int> candidates = findCandidates(h, gridW, gridH, peakDisk);
	vector<SummitCandidate> qualifying, lowRelief, kept, merged;
	splitByRelief(candidates, h, reliefDisk, gridW, gridH, qualifying, lowRelief);
	mergeNearby(qualifying, gridW, cellW, cellH, kept, merged);

	vector<Summit> summits;
	for (const SummitCandidate &k : kept) {
		const int i = k.idx % gridW, j = k.idx / gridW;
		// Cell center, the same point TerrainGrid::cellCenterMM gives (computed here so this stays pure)
		summits.push_back({ k.idx, (i + 0.5f) * cellW, (j + 0.5f) * cellH, k.heightMm, k.reliefMm });
	}
	if (debug) {
		debug->lowRelief = std::move(lowRelief);
		debug->merged = std::move(merged);
	}
	return summits;
}
