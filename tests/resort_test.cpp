// Standalone tests for the resort analysis (Phase 3+), on synthetic terrain: no Kinect, GL or window.
//
//   ./build/resort_test terrain <flat|cone|ridge|crater|all> [+print]   show synthetic terrains
//   ./build/resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>
//                                                                       summit test terrains (summits = all of them)
//   ./build/resort_test disk                                            circular neighborhoods for the summit search
//   ./build/resort_test summits <name|all>                              summit search on a summit terrain (all = every one)
//   ./build/resort_test merge                                           summit merge rules on hand-made candidates
//   ./build/resort_test terrain <steepgentle|cliffcone|pitcone|runs>    run test terrains with bases and summits
//                                                                       (runs = all seven run terrains)
//   ./build/resort_test search <run terrain|all>                        Phase 5 search outward from every base
//   ./build/resort_test rawruns <run terrain|all>                       starts around each summit and the raw runs
//   ./build/resort_test choose <run terrain|rules|all>                  same faces and the runs kept (rules: hand-made)
//   ./build/resort_test labels                                          orientation check for the label printer
//   ./build/resort_test paths                                           orientation check for the path printer
//   ./build/resort_test flood <flat|cone|ridge|crater|all> [+print]     drainage labels from the border flood
//   ./build/resort_test score <flat|cone|ridge|crater|all> [+print]     edge outlet candidates and window scores
//   ./build/resort_test bases                                           choosing bases, hysteresis, result swap
//   ./build/resort_test region <flat|cone|ridge|crater|all> [+print]    base regions (aprons at the outlets)
//   ./build/resort_test slope                                           slope helper on known flank angles
//   ./build/resort_test pq                                              min-priority queue order and tie-break
//   ./build/resort_test grid                                            8-neighbor and perimeter ring helpers
//   ./build/resort_test gridfile                                        saving and loading a grid (Shift+G files)
//
// Real sand: wherever a command takes a terrain name, it also takes the path of a grid saved from the app with
// Shift+G (a .txt file in tests/grids/), e.g.  ./build/resort_test choose tests/grids/grid_20261210-153000_v6754.txt
// Checks tied to one synthetic terrain (by name) are skipped; the general ones still run.
//
// Each check prints PASS or FAIL; the exit code is the number of failures.
//
// This file only picks the command. The rest of tests/:
//   suites/    one file per area, declared in suites.hpp: terrain_tests, grid_tests, base_tests (Phase 3),
//              summit_tests (Phase 4), run_tests (Phase 5)
//   support/   what the suites share: test_support (check, printHeights, terrain lists), synth_terrain (the
//              synthetic terrains), ascii_view (the text printers)

#include <iostream>
#include <string>
#include "suites/suites.hpp"
#include "support/test_support.hpp"

using namespace std;

int main(int argc, char **argv) {
	const string cmd = argc > 1 ? argv[1] : "";
	if (cmd == "terrain" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) showTerrain(name, withPrint);
		else if (which == "summits")
			for (const string &name : SUMMIT_TERRAINS) showTerrain(name, withPrint);
		else if (which == "runs")
			for (const string &name : RUN_TERRAINS) showRunTerrain(name);
		else if (which == "steepgentle" || which == "cliffcone" || which == "pitcone" ||
				 (which.size() > 4 && which.substr(which.size() - 4) == ".txt"))
			showRunTerrain(which);	// The Phase 5 terrains and saved grids show with their bases and summits
		else
			showTerrain(which, withPrint);
	} else if (cmd == "flood" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testFlood(name, withPrint);
		else
			testFlood(which, withPrint);
	} else if (cmd == "score" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testScore(name, withPrint);
		else
			testScore(which, withPrint);
	} else if (cmd == "region" && argc > 2) {
		const string which = argv[2];
		const bool withPrint = argc > 3 && string(argv[3]) == "+print";
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "crater" }) testRegion(name, withPrint);
		else
			testRegion(which, withPrint);
	} else if (cmd == "summits" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : SUMMIT_TERRAINS) testSummits(name);
		else
			testSummits(which);
	} else if (cmd == "search" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testSearch(name);
		else
			testSearch(which);
	} else if (cmd == "rawruns" && argc > 2) {
		const string which = argv[2];
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testRawRuns(name);
		else
			testRawRuns(which);
	} else if (cmd == "choose" && argc > 2) {
		const string which = argv[2];
		if (which == "rules")
			testChooseRules();
		else if (which == "all") {
			testChooseRules();
			for (const string &name : RUN_TERRAINS) testChoose(name);
		} else
			testChoose(which);
	} else if (cmd == "disk") {
		testDisks();
	} else if (cmd == "merge") {
		testMerge();
	} else if (cmd == "slope") {
		testSlope();
	} else if (cmd == "bases") {
		testBases();
	} else if (cmd == "paths") {
		showPaths();
	} else if (cmd == "labels") {
		showQuadrantLabels();
	} else if (cmd == "pq") {
		testPriorityQueue();
	} else if (cmd == "grid") {
		testGridHelpers();
	} else if (cmd == "gridfile") {
		testGridFile();
	} else {
		cout << "usage: resort_test terrain|flood|score|region <flat|cone|ridge|crater|all> [+print]\n"
				"       resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>\n"
				"       resort_test summits <flat|cone|bump|piles20|piles10|plateau|ridge|edgepile|shoulder|all>\n"
				"       resort_test terrain <steepgentle|cliffcone|pitcone|runs>\n"
				"       resort_test search|rawruns|choose <cone|steepgentle|piles20|ridge|cliffcone|pitcone|flat|all>\n"
				"       resort_test choose rules\n"
				"       resort_test <command> tests/grids/<saved grid>.txt   (a grid saved with Shift+G, in place of a name)\n"
				"       resort_test bases | disk | merge | slope | labels | paths | pq | grid | gridfile\n";
		return 1;
	}
	cout << '\n' << (failures ? to_string(failures) + " check(s) FAILED" : "all checks passed") << '\n';
	return failures;
}
