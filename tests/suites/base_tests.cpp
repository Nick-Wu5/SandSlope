// resort_test, Phase 3: bases. The drainage flood from the camps, choosing bases (hysteresis, matching, stickiness,
// result swap), and the base camps themselves.

#include "suites/suites.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <string>
#include <vector>
#include "analysis/bases.hpp"
#include "analysis/grid_utils.hpp"
#include "analysis/params.hpp"
#include "analysis/resort.hpp"
#include "analysis/terrain_grid.hpp"
#include "support/ascii_view.hpp"
#include "support/synth_terrain.hpp"
#include "support/test_support.hpp"

using namespace std;

// Drainage: flood() seeded from the camps (campDrainage), and the camp scores built on it. The camps are found
// directly with the camp functions (lowestCamp), so this runs on any terrain, summits or not.
void testDrainage(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	const vector<CampStats> stats = campStatsMap(h);
	vector<int> camps;
	const int camp1 = lowestCamp(stats, {});
	if (camp1 >= 0) camps.push_back(camp1);
	const int camp2 = camp1 >= 0 ? lowestCamp(stats, { camp1 }) : -1;
	if (camp2 >= 0) camps.push_back(camp2);
	const vector<int> drainsTo = campDrainage(h, camps);
	const vector<float> score = campScores(h, camps, stats, drainsTo);

	printf("\n=== drainage: %s ===  (letter = the camp each cell's sand drains to; digits = the camps' disks)\n", name.c_str());
	vector<int> show = drainsTo;	// Camp k's disk shows as -1 - k
	for (size_t k = 0; k < camps.size(); k++)
		for (int idx : campCells(camps[k])) show[idx] = -1 - int(k);
	ascii::printLabels(show, GRID_W, GRID_H, [](int l) { return l < 0 ? char('1' - 1 - l) : char('A' + l); });
	int perCamp[2] = { 0, 0 };
	for (int k : drainsTo) if (k >= 0) perCamp[k]++;
	for (size_t k = 0; k < camps.size(); k++) {
		const glm::vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camps[k]));
		printf("camp %zu (%c): (%3.0f, %3.0f) mm, %5d cells drain to it, %7.1f cm^3 of sand above it\n", k + 1, char('A' + k),
			   p.x, p.y, perCamp[k], score[k]);
	}

	// ---- Checks on every terrain ----
	check(camps.size() == 2, "two camps found (the drainage needs something to split between)");
	bool everyCell = true;
	for (int k : drainsTo) everyCell = everyCell && k >= 0 && k < (int)camps.size();
	check(everyCell, "every cell drains to one of the camps");
	bool ownDisk = true;
	for (size_t k = 0; k < camps.size(); k++)
		for (int idx : campCells(camps[k])) ownDisk = ownDisk && drainsTo[idx] == int(k);
	check(ownDisk, "every cell of a camp's disk drains to that camp (the seeds keep their own label)");
	check(campDrainage(h, camps) == drainsTo, "running the flood twice gives identical labels");

	// ---- Checks tied to one synthetic terrain ----
	const float midX = 0.5f * PROJ_WIDTH_MM;
	auto xOf = [](int idx) { return TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx)).x; };
	if (name == "flat") {
		// Only noise stands above a camp: each cell's share of +-1 mm noise above the camp's mean, ~0.25 mm on average
		// over ~10000 cells, is about 60 cm^3 per camp, against thousands for a pile
		check(camps.size() == 2 && score[0] < 150.0f && score[1] < 150.0f, "flat: both scores near 0 (under 150 cm^3)");
	}
	if (name == "ridge" && camps.size() == 2) {
		// The camps sit on opposite aprons. Water on a flank runs down to the apron at its foot, so no ridge cell may
		// drain to the camp across the crest. Cells within a cell of the crest may go either way.
		check((xOf(camps[0]) < midX) != (xOf(camps[1]) < midX), "ridge: the camps are on opposite sides of the crest");
		int ridgeCells = 0, crossed = 0;
		for (int idx = 0; idx < (int)h.size(); idx++) {
			if (h[idx] < TERRAIN_BASE_MM + 5.0f || fabs(xOf(idx) - midX) < CELL_W_MM) continue;	// Off the ridge, or on the crest
			ridgeCells++;
			if ((xOf(idx) < midX) != (xOf(camps[drainsTo[idx]]) < midX)) crossed++;
		}
		printf("%d ridge cells off the crest; %d of them drain to the camp across the crest\n", ridgeCells, crossed);
		check(ridgeCells > 0 && crossed == 0, "ridge: the divide runs along the crest (no cell drains across it)");
		// A symmetric ridge: each side's sand is about the same
		check(fabs(score[0] - score[1]) < 0.2f * max(score[0], score[1]), "ridge: the two scores within 20% of each other");
	}
	if (name == "valley" && camps.size() == 2) {
		// Camp 1 is the basin in the middle, with a pile on each side draining into it; camp 2 is out on the flat
		check(score[1] < 0.25f * score[0], "valley: the basin's camp gets most of the sand (camp 2 under 25% of camp 1)");
	}
}

// Choosing bases: the camp hysteresis and the "same place" match on their own, stickiness on hand-made camps, each
// terrain, stickiness through a rebuild, and the result swap
void testBases() {
	// Scores relative to the ratios, so the cases still mean the same thing after kBaseOnRatio / kBaseOffRatio are tuned:
	// above ON, between OFF and ON (where the old state decides), and below OFF
	cout << "\n=== keepCamp (best camp's score = 100; ON " << 100.0f * kBaseOnRatio << "%, OFF " << 100.0f * kBaseOffRatio
		 << "%) ===\n";
	const float above = 100.0f * kBaseOnRatio + 5.0f, between = 50.0f * (kBaseOnRatio + kBaseOffRatio),
				below = 100.0f * kBaseOffRatio - 5.0f;
	struct Row { float score; bool wasPresent; bool expected; };
	for (Row r : { Row{ 100, false, true }, Row{ above, false, true }, Row{ between, false, false }, Row{ between, true, true },
				   Row{ below, true, false } }) {
		bool got = keepCamp(100.0f, r.score, r.wasPresent);
		check(got == r.expected, "score " + to_string(int(r.score)) + ", wasPresent " + (r.wasPresent ? "true " : "false") +
								 " -> " + (got ? "true" : "false"));
	}

	cout << "\n=== hadBaseNear (match radius " << kBaseMatchRadiusMm << " mm) ===\n";
	auto cell = [](int x, int y) { return TerrainGrid::cellIndex(glm::ivec2(x, y)); };
	ResortAnalysis prev;
	prev.bases.push_back({ cell(80, 64), 500.0f, {} });
	check(!hadBaseNear(nullptr, cell(80, 64)), "no previous result: nothing was there");
	check(hadBaseNear(&prev.bases, cell(80, 70)), "6 cells (28 mm) from last rebuild's base: same base");
	check(!hadBaseNear(&prev.bases, cell(80, 80)), "16 cells (75 mm) from last rebuild's base: a new one");

	cout << "\n=== stickyCamp (stick " << kCampStickMm << " mm, on hand-made camps) ===\n";
	{
		vector<CampStats> stats(GRID_W * GRID_H, CampStats{ false, 0.0f, 0.0f });
		const int lowest = cell(40, 64), old = cell(40, 90);	// 26 cells (122 mm) apart
		stats[lowest] = { true, 100.0f, 5.0f };
		auto oldAt = [&](float meanMm, float reliefMm) { stats[old] = { true, meanMm, reliefMm }; };
		oldAt(101.5f, 5.0f);
		check(stickyCamp(stats, lowest, old, {}) == old, "old camp 1.5 mm above the lowest: stays");
		oldAt(103.0f, 5.0f);
		check(stickyCamp(stats, lowest, old, {}) == lowest, "old camp 3 mm above the lowest: moves to the lowest");
		oldAt(100.5f, kCampMaxReliefMm + 5.0f);
		check(stickyCamp(stats, lowest, old, {}) == lowest, "old camp no longer flat: moves to the lowest");
		oldAt(101.5f, 5.0f);
		check(stickyCamp(stats, lowest, -1, {}) == lowest, "no old camp: the lowest");
		check(stickyCamp(stats, lowest, old, { cell(100, 90) }) == old, "old camp 283 mm from the other camp: stays");
		check(stickyCamp(stats, lowest, old, { cell(80, 90) }) == lowest, "old camp 189 mm from the other camp: moves");
	}

	// Build a terrain's result (from scratch unless prev is given) and describe its camps and bases
	const glm::vec2 boxCenter(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM);
	auto mmOf = [](int idx) { return TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx)); };
	auto describe = [&](const string &title, const shared_ptr<const ResortAnalysis> &result) {
		printf("\n=== bases: %s ===  %zu summit(s), %zu camp(s), %zu base(s)\n", title.c_str(), result->summits.size(),
			   result->debug.camps.size(), result->bases.size());
		for (size_t k = 0; k < result->debug.camps.size(); k++) {
			const glm::vec2 p = mmOf(result->debug.camps[k]);
			const CampStats &s = result->debug.campStats[k];
			int base = -1;
			for (size_t b = 0; b < result->bases.size(); b++)
				if (result->bases[b].centerIdx == result->debug.camps[k]) base = int(b);
			printf("  camp %zu: (%3.0f, %3.0f) mm   %+5.1f mm vs base sand   relief %4.1f mm   %7.1f cm^3   %s\n", k + 1, p.x,
				   p.y, s.meanMm - TERRAIN_BASE_MM, s.reliefMm, result->debug.campScores[k],
				   base >= 0 ? ("base " + to_string(base + 1)).c_str() : "not a base");
		}
		return result;
	};
	auto build = [&](const string &name, bool withPrint) {
		vector<float> h;
		synth::byName(name, h);
		if (withPrint) {
			// One print on the east face and one on the south face, so both land in sand that gets scored
			synth::addFingerprint(h, PRINT_X_MM, PRINT_Y_MM);
			synth::addFingerprint(h, 0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM - 100.0f);
		}
		return describe(name + (withPrint ? " + 2 fingerprints" : ""), buildResortAnalysis(h, 0, nullptr));
	};

	auto flat = build("flat", false);
	check(flat->summits.empty() && flat->debug.camps.empty() && flat->bases.empty(),
		  "flat: no summits, so no camps are looked for and there are no bases");

	auto cone = build("cone", false);
	bool onBaseSand = !cone->bases.empty() && cone->bases.size() <= 2;
	for (size_t k = 0; k < cone->debug.camps.size(); k++)
		onBaseSand = onBaseSand && fabs(cone->debug.campStats[k].meanMm - TERRAIN_BASE_MM) < 1.0f;
	check(onBaseSand, "cone: 1-2 bases, every camp on the base sand around the cone");
	bool everyCell = !cone->debug.drainsTo.empty();
	for (int k : cone->debug.drainsTo) everyCell = everyCell && k >= 0 && k < (int)cone->debug.camps.size();
	check(everyCell, "cone: every cell's sand drains to one of the camps");

	auto ridge = build("ridge", false);
	bool split = ridge->bases.size() == 2;
	if (split) split = (mmOf(ridge->bases[0].centerIdx).x < boxCenter.x) != (mmOf(ridge->bases[1].centerIdx).x < boxCenter.x);
	check(split, "ridge: 2 bases, one on each side of the crest");

	auto valley = build("valley", false);
	check(!valley->bases.empty() && glm::distance(mmOf(valley->bases[0].centerIdx), boxCenter) < 10.0f,
		  "valley: base 1 in the middle of the box, at the bottom of the basin");

	// The near-miss base (N in the Resort view): a camp that was found but isn't a base. The valley's second camp, out
	// on the flat, gets ~8% of the basin's sand: a near miss. On the ridge both camps are bases; on flat sand there are
	// no camps at all.
	printf("\n=== nearMissBase ===\n");
	check(valley->debug.camps.size() == 2 && valley->bases.size() == 1 && nearMissBase(*valley) == valley->debug.camps[1],
		  "valley: camp 2 (little sand drains to it) is the near-miss base");
	check(ridge->bases.size() == 2 && nearMissBase(*ridge) == -1, "ridge: both camps are bases, so no near miss");
	check(nearMissBase(*flat) == -1, "flat: no camps, so no near miss");

	auto printed = build("cone", true);
	bool same = printed->bases.size() == cone->bases.size();
	for (size_t k = 0; same && k < cone->bases.size(); k++)
		same = printed->bases[k].centerIdx == cone->bases[k].centerIdx &&
			   fabs(printed->bases[k].scoreCm3 - cone->bases[k].scoreCm3) <= 0.02f * cone->bases[k].scoreCm3;
	check(same, "cone + fingerprint: same camps as the cone, scores within 2%");

	auto crater = build("crater", false);
	bool outside = !crater->bases.empty();
	for (const Base &b : crater->bases) outside = outside && glm::distance(mmOf(b.centerIdx), boxCenter) > 130.0f;
	check(outside, "crater: every base outside the bowl (its walls are too steep for a camp)");

	cout << "\n=== stickiness through a rebuild (cone; a dip pressed into the base sand far from camp 1) ===\n";
	{
		// Lower the sand within 50 mm of (150, 450) mm by depthMm: flat-bottomed, so a camp centered there sits
		// depthMm lower than the base sand, with relief of depthMm plus the noise
		auto withDip = [&](float depthMm) {
			vector<float> h;
			synth::byName("cone", h);
			for (int idx = 0; idx < (int)h.size(); idx++)
				if (glm::distance(mmOf(idx), glm::vec2(150.0f, 450.0f)) <= 50.0f) h[idx] -= depthMm;
			return h;
		};
		const int camp1 = cone->debug.camps[0];
		auto shallow = describe("cone + 1 mm dip, rebuilt from the cone", buildResortAnalysis(withDip(1.0f), 1, cone));
		check(shallow->debug.camps[0] == camp1, "1 mm dip (within kCampStickMm): camp 1 stays where it was");
		auto fresh = describe("cone + 1 mm dip, from scratch", buildResortAnalysis(withDip(1.0f), 1, nullptr));
		check(fresh->debug.camps[0] != camp1, "...though from scratch the dip is the lowest camp (so the stick is what kept it)");
		auto deep = describe("cone + 4 mm dip, rebuilt from the cone", buildResortAnalysis(withDip(4.0f), 1, cone));
		check(glm::distance(mmOf(deep->debug.camps[0]), glm::vec2(150.0f, 450.0f)) < 20.0f,
			  "4 mm dip (clearly lower): camp 1 moves into the dip");
	}

	cout << "\n=== result swap ===\n";
	// The holder replaces its pointer in one assignment; a reader holding the old result keeps it alive
	vector<float> h;
	synth::byName("ridge", h);
	shared_ptr<const ResortAnalysis> current = buildResortAnalysis(h, 1, nullptr);
	shared_ptr<const ResortAnalysis> reader = current;			// e.g. a skier still on the old runs
	current = buildResortAnalysis(h, 2, current);				// Rebuild with the previous result
	check(reader->version == 1 && current->version == 2, "old result still readable after the swap");
	bool sameBases = reader->bases.size() == current->bases.size();
	for (size_t k = 0; sameBases && k < reader->bases.size(); k++)
		sameBases = reader->bases[k].centerIdx == current->bases[k].centerIdx;
	check(sameBases, "rebuilding unchanged sand gives the same bases");
}

// Base camps: the lowest flat disk in the box, then the lowest one far enough from it, found directly with the camp
// functions (no stickiness, no summits needed), checked against the terrains built to test them.
void testCamps(const string &name) {
	vector<float> h;
	if (!synth::byName(name, h)) {
		cout << "unknown terrain '" << name << "'\n";
		failures++;
		return;
	}
	using glm::vec2;
	const vector<CampStats> stats = campStatsMap(h);
	const int camp1 = lowestCamp(stats, {});
	const int camp2 = camp1 >= 0 ? lowestCamp(stats, { camp1 }) : -1;
	const vector<int> camps = camp2 >= 0 ? vector<int>{ camp1, camp2 } : camp1 >= 0 ? vector<int>{ camp1 } : vector<int>{};

	int fit = 0, flat = 0;
	for (const CampStats &s : stats) { fit += s.fits; flat += campFlat(s); }
	printf("\n=== base camps: %s ===  %zu camp(s); camp disks shown as the camp number\n", name.c_str(), camps.size());
	vector<int> code(h.size(), 0);		// 0 = no camp, k = in camp k's disk
	for (size_t k = 0; k < camps.size(); k++)
		for (int idx : campCells(camps[k])) code[idx] = int(k) + 1;
	const string shades = " .:-=+*#%@";
	vector<int> show(h.size());			// Camp number, or (negative) the height shade underneath
	for (size_t idx = 0; idx < h.size(); idx++) {
		int level = int((h[idx] - (TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM)) / (TERRAIN_MAX_HEIGHT_MM - TERRAIN_BASE_MM + TERRAIN_DIG_DEPTH_MM) * 10);
		show[idx] = code[idx] ? code[idx] : -1 - clamp(level, 0, 9);
	}
	ascii::printLabels(show, GRID_W, GRID_H, [&](int v) { return v > 0 ? char('0' + v) : shades[-1 - v]; });
	printf("disk %.0f mm across (%zu cells); %d centers fit in the box, %d of them flat enough (relief <= %.0f mm)\n",
		   kCampDiameterMm, campDisk().size(), fit, flat, kCampMaxReliefMm);
	for (size_t k = 0; k < camps.size(); k++) {
		const CampStats &s = stats[camps[k]];
		const glm::ivec2 c = TerrainGrid::cellOf(camps[k]);
		const vec2 p = TerrainGrid::cellCenterMM(c);
		printf("camp %zu: center cell (%3d,%3d) = (%3.0f, %3.0f) mm   mean %+6.1f mm vs base sand   relief %4.1f mm\n",
			   k + 1, c.x, c.y, p.x, p.y, s.meanMm - TERRAIN_BASE_MM, s.reliefMm);
	}

	// ---- Checks on every terrain ----
	check(campStatsMap(h).size() == h.size() && lowestCamp(campStatsMap(h), {}) == camp1,
		  "rerunning gives the same camp");
	if (camp1 >= 0) {
		// Independent cross-check of campStatsMap: scan the whole grid for cells within the radius of camp 1's
		// center (no disk offsets) and compare the mean and relief
		const vec2 p = TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camp1));
		double sum = 0.0;
		int n = 0;
		float lo = 1e9f, hi = -1e9f;
		for (int idx = 0; idx < (int)h.size(); idx++) {
			if (glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx)), p) > 0.5f * kCampDiameterMm) continue;
			sum += h[idx];
			n++;
			lo = min(lo, h[idx]);
			hi = max(hi, h[idx]);
		}
		check(n == (int)campDisk().size() && fabs(sum / n - stats[camp1].meanMm) < 0.01 &&
				  fabs((hi - lo) - stats[camp1].reliefMm) < 0.01f,
			  "camp 1: its mean and relief match a direct scan of the cells within the radius");
		check(campFlat(stats[camp1]), "camp 1: fits in the box and is flat enough");
		bool lowest = true;
		for (const CampStats &s : stats) lowest = lowest && (!campFlat(s) || s.meanMm >= stats[camp1].meanMm);
		check(lowest, "camp 1: no flat camp anywhere sits lower");
	}
	if (camp2 >= 0) {
		const float apart = glm::distance(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camp1)),
										  TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camp2)));
		check(campFlat(stats[camp2]) && apart >= kCampSeparationMm && stats[camp2].meanMm >= stats[camp1].meanMm,
			  "camp 2: flat, at least " + to_string(int(kCampSeparationMm)) + " mm from camp 1 (" + to_string(int(apart)) +
				  " mm), and no lower than camp 1");
	}

	// ---- Checks tied to one synthetic terrain (where its features were built: see synth_terrain.cpp) ----
	const vec2 boxCenter(0.5f * PROJ_WIDTH_MM, 0.5f * PROJ_HEIGHT_MM);
	auto camp1MM = [&]() { return TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camp1)); };
	if (name == "flat")
		check(camp1 >= 0 && camp2 >= 0, "flat: two camps (every disk is flat; noise decides where)");
	if (name == "cone" || name == "lipcone")
		check(camp1 >= 0 && fabs(stats[camp1].meanMm - TERRAIN_BASE_MM) < 1.0f,
			  name + ": camp 1 on the base sand around the cone (mean within 1 mm of base sand)");
	if (name == "crater") {
		// The bowl's walls rise 130 mm over its 130 mm radius (45 degrees): no flat disk fits inside it
		const CampStats &bowl = stats[cellAtMM(boxCenter.x, boxCenter.y)];
		printf("a camp at the bowl's center would have relief %.1f mm\n", bowl.reliefMm);
		check(camp1 >= 0 && glm::distance(camp1MM(), boxCenter) > 130.0f,
			  "crater: camp 1 outside the bowl, though the bowl is the lowest ground (its walls are too steep)");
	}
	if (name == "pitcone") {
		// The dent: 45 mm deep, 65 mm in radius, 125 mm south of the cone's tip (the box center), wholly on the flank.
		// No camp may sit in it: its middle is steep, and around it is the cone's flank.
		const vec2 pit = boxCenter - vec2(0.0f, 125.0f);
		const CampStats &middle = stats[cellAtMM(pit.x, pit.y)];
		printf("a camp at the pit's center would have relief %.1f mm; camp 1 is %.0f mm from the pit's center\n",
			   middle.reliefMm, camp1 >= 0 ? glm::distance(camp1MM(), pit) : -1.0f);
		check(!campFlat(middle), "pitcone: no camp in the middle of the dug pit (too steep inside)");
	}
	if (name == "valley")
		check(camp1 >= 0 && glm::distance(camp1MM(), boxCenter) < 10.0f,
			  "valley: camp 1 in the middle of the box, at the bottom of the basin (within 10 mm of the center)");
}
