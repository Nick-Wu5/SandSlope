#include "analysis/resort.hpp"
#include <algorithm>
#include <chrono>

using namespace std;

shared_ptr<const ResortAnalysis> buildResortAnalysis(const vector<float> &h, int version,
													 shared_ptr<const ResortAnalysis> prev) {
	// A brand-new result every time: prev is only read, so whoever still holds it sees it unchanged
	auto result = make_shared<ResortAnalysis>();
	result->version = version;

	// ---- Summits ----
	// First: with no summit there is nothing to ski down, so no bases either
	const auto summitsStart = chrono::steady_clock::now();
	result->summits = findSummits(h, GRID_W, GRID_H, CELL_W_MM, CELL_H_MM, &result->debug.summits);
	result->debug.summitsMs = chrono::duration<double, milli>(chrono::steady_clock::now() - summitsStart).count();

	// ---- Bases ----
	// Up to two sticky camps on the lowest flat ground; each is a base if enough sand drains to it
	if (!result->summits.empty()) {
		const vector<CampStats> stats = campStatsMap(h);
		const vector<int> prevCamps = prev ? prev->debug.camps : vector<int>{};
		auto previous = [&](size_t k) { return k < prevCamps.size() ? prevCamps[k] : -1; };
		vector<int> &camps = result->debug.camps;
		const int camp1 = stickyCamp(stats, lowestCamp(stats, {}), previous(0), {});
		if (camp1 >= 0) {
			camps.push_back(camp1);
			const int camp2 = stickyCamp(stats, lowestCamp(stats, { camp1 }), previous(1), { camp1 });
			if (camp2 >= 0) camps.push_back(camp2);
		}

		result->debug.drainsTo = campDrainage(h, camps);
		result->debug.campScores = campScores(h, camps, stats, result->debug.drainsTo);
		const vector<float> &score = result->debug.campScores;
		const float best = score.empty() ? 0.0f : *max_element(score.begin(), score.end());
		const vector<Base> *prevBases = prev ? &prev->bases : nullptr;
		for (size_t k = 0; k < camps.size(); k++) {
			result->debug.campStats.push_back(stats[camps[k]]);
			// best = 0 only on dead-flat sand: keep the base anyway so the runs have somewhere to end
			if (best <= 0.0f || keepCamp(best, score[k], hadBaseNear(prevBases, camps[k])))
				result->bases.push_back({ camps[k], score[k], campCells(camps[k]) });
		}
	}

	// ---- Runs (summits down to bases) ----
	// No special case: without bases or summits there are simply no runs
	const auto runsStart = chrono::steady_clock::now();
	result->debug.runSearch = searchFromBases(h, result->bases);
	result->debug.rawRuns = traceRawRuns(h, result->debug.runSearch, result->summits, result->bases);
	result->debug.chosenRuns = chooseResortRuns(result->debug.rawRuns, (int)result->summits.size());
	for (int k : result->debug.chosenRuns) result->debug.smoothRuns.push_back(smoothRun(h, result->debug.rawRuns[k]));
	result->runs = finishRuns(result->debug.rawRuns, result->debug.chosenRuns, result->debug.smoothRuns);
	result->debug.runsMs = chrono::duration<double, milli>(chrono::steady_clock::now() - runsStart).count();

	return result;
}

int nearMissBase(const ResortAnalysis &r) {
	for (int camp : r.debug.camps) {
		bool isBase = false;
		for (const Base &b : r.bases) isBase = isBase || b.centerIdx == camp;
		if (!isBase) return camp;
	}
	return -1;
}

shared_ptr<const ResortAnalysis> buildResortAnalysis(const TerrainGrid &grid, shared_ptr<const ResortAnalysis> prev) {
	return buildResortAnalysis(grid.heights(), grid.builtVersion(), std::move(prev));
}
