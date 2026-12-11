#include "analysis/resort.hpp"
#include <chrono>

using namespace std;

shared_ptr<const ResortAnalysis> buildResortAnalysis(const vector<float> &h, int version,
													 shared_ptr<const ResortAnalysis> prev) {
	// A brand-new result every time: prev is only read, so whoever still holds it sees it unchanged
	auto result = make_shared<ResortAnalysis>();
	result->version = version;

	// ---- Phase 3: bases ----
	result->debug.label = floodFromBorder(h);
	result->debug.candidates = scoreOutlets(h, result->debug.label);
	const vector<OutletCandidate> &cand = result->debug.candidates;
	// Below the minimum score there is nothing worth skiing: no bases. The later phases still run (summits
	// don't depend on bases), so this is an if, not an early return.
	if (cand[0].scoreCm3 >= kMinBaseScoreCm3) {
		// Each chosen candidate becomes a base, with the gentle ground around its outlet as its region
		auto addBase = [&](const OutletCandidate &c) {
			result->bases.push_back({ c.outletIdx, c.scoreCm3,
									  baseRegion(h, result->debug.label, c.outletIdx, c.windowStart, c.windowEnd) });
		};
		addBase(cand[0]);
		const vector<Base> *prevBases = prev ? &prev->bases : nullptr;
		if (keepBase2(cand[0].scoreCm3, cand[1].scoreCm3, hadBaseNear(prevBases, cand[1].outletIdx)))
			addBase(cand[1]);
	}

	// ---- Phase 4: summits ----
	const auto summitsStart = chrono::steady_clock::now();
	result->summits = findSummits(h, GRID_W, GRID_H, CELL_W_MM, CELL_H_MM, &result->debug.summits);
	result->debug.summitsMs = chrono::duration<double, milli>(chrono::steady_clock::now() - summitsStart).count();

	// ---- Phase 5: runs (summits down to bases) ----
	// Needs both: with no bases the search reaches nothing and with no summits there are no starts, so either way
	// there are simply no runs (no special case needed).
	const auto runsStart = chrono::steady_clock::now();
	result->debug.runSearch = searchFromBases(h, result->bases);
	result->debug.rawRuns = traceRawRuns(h, result->debug.runSearch, result->summits, result->bases);
	result->debug.chosenRuns = chooseResortRuns(result->debug.rawRuns, (int)result->summits.size());
	result->debug.runsMs = chrono::duration<double, milli>(chrono::steady_clock::now() - runsStart).count();

	return result;
}

shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid, shared_ptr<const ResortAnalysis> prev) {
	return buildResortAnalysis(grid.heights(), grid.builtVersion(), std::move(prev));
}
