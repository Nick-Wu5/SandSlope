#include "analysis/resort.hpp"

using namespace std;

shared_ptr<const ResortAnalysis> buildResortAnalysis(const vector<float> &h, int version,
													 shared_ptr<const ResortAnalysis> prev) {
	// A brand-new result every time: prev is only read, so whoever still holds it sees it unchanged
	auto result = make_shared<ResortAnalysis>();
	result->version = version;
	result->debug.label = floodFromBorder(h);

	result->debug.candidates = scoreOutlets(h, result->debug.label);
	const vector<OutletCandidate> &cand = result->debug.candidates;
	if (cand[0].scoreCm3 < kMinBaseScoreCm3) return result;	// Nothing worth skiing: no bases

	// Each chosen candidate becomes a base, with the gentle ground around its outlet as its region
	auto addBase = [&](const OutletCandidate &c) {
		result->bases.push_back({ c.outletIdx, c.scoreCm3,
								  baseRegion(h, result->debug.label, c.outletIdx, c.windowStart, c.windowEnd) });
	};
	addBase(cand[0]);
	const vector<Base> *prevBases = prev ? &prev->bases : nullptr;
	if (keepBase2(cand[0].scoreCm3, cand[1].scoreCm3, hadBaseNear(prevBases, cand[1].outletIdx)))
		addBase(cand[1]);
	return result;
}

shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid, shared_ptr<const ResortAnalysis> prev) {
	return buildResortAnalysis(grid.heights(), grid.builtVersion(), std::move(prev));
}
