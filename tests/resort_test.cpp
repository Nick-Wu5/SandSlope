// Standalone tests for the resort analysis (Phase 3+), on synthetic terrain: no Kinect, GL or window.
//
//   ./build/resort_test all                                             every test below, one line per command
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
//   ./build/resort_test sample [run terrain]                           Phase 6: sampling a run (straight line, then the
//                                                                       terrain's real runs; cone if none given)
//   ./build/resort_test motion                                          Phase 6: skier motion and carving
//   ./build/resort_test spawn                                           Phase 6: spawning, seeding, fades and removal
//   ./build/resort_test rebuild                                         Phase 6: skiers carried over or faded out on a rebuild
//   ./build/resort_test sprites                                         Phase 6: the skier images as texture layers
//   ./build/resort_test labels                                          orientation check for the label printer
//   ./build/resort_test paths                                           orientation check for the path printer
//   ./build/resort_test drainage <flat|cone|ridge|valley|all>           which camp each cell drains to, camp scores
//   ./build/resort_test bases                                           choosing bases: hysteresis, stickiness, result swap
//   ./build/resort_test camps <flat|cone|crater|pitcone|lipcone|valley|all>  base camps: the lowest flat disks
//   ./build/resort_test slope                                           slope helper on known flank angles
//   ./build/resort_test pq                                              min-priority queue order and tie-break
//   ./build/resort_test grid                                            8-neighbor helper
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
//              summit_tests (Phase 4), run_tests (Phase 5), skier_tests (Phase 6)
//   support/   what the suites share: test_support (check, printHeights, terrain lists), synth_terrain (the
//              synthetic terrains), ascii_view (the text printers)

#include <chrono>
#include <cstdio>
#include <iostream>
#include <string>
#include <unistd.h>
#include <vector>
#include "suites/suites.hpp"
#include "support/test_support.hpp"

using namespace std;

// Every command `resort_test all` runs: together they cover every check in every suite
static const vector<vector<string>> ALL_COMMANDS = {
	{ "terrain", "runs" }, { "drainage", "all" }, { "bases" }, { "camps", "all" },
	{ "summits", "all" }, { "merge" }, { "disk" }, { "search", "all" }, { "rawruns", "all" }, { "choose", "all" }, { "smooth", "all" }, { "grade", "all" },
	{ "sample" }, { "motion" }, { "spawn" }, { "rebuild" }, { "sprites" },
	{ "pq" }, { "grid" }, { "gridfile" }, { "slope" }, { "paths" }, { "labels" },
};

// Run one command (args[0] is its name, the rest its arguments). False if there's no such command.
static bool runCommand(const vector<string> &args) {
	const string cmd = args.empty() ? "" : args[0];
	const int argc = (int)args.size() + 1;	// As main's argc would be: the arguments start at argv[1]
	auto argv = [&](int k) { return args[k - 1]; };
	if (cmd == "terrain" && argc > 2) {
		const string which = argv(2);
		const bool withPrint = argc > 3 && argv(3) == "+print";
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
	} else if (cmd == "drainage" && argc > 2) {
		const string which = argv(2);
		if (which == "all")
			for (const char *name : { "flat", "cone", "ridge", "valley" }) testDrainage(name);
		else
			testDrainage(which);
	} else if (cmd == "camps" && argc > 2) {
		const string which = argv(2);
		if (which == "all")
			for (const char *name : { "flat", "cone", "crater", "pitcone", "lipcone", "valley" }) testCamps(name);
		else
			testCamps(which);
	} else if (cmd == "summits" && argc > 2) {
		const string which = argv(2);
		if (which == "all")
			for (const string &name : SUMMIT_TERRAINS) testSummits(name);
		else
			testSummits(which);
	} else if (cmd == "search" && argc > 2) {
		const string which = argv(2);
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testSearch(name);
		else
			testSearch(which);
	} else if (cmd == "rawruns" && argc > 2) {
		const string which = argv(2);
		if (which == "all")
			for (const string &name : RUN_TERRAINS) testRawRuns(name);
		else
			testRawRuns(which);
	} else if (cmd == "choose" && argc > 2) {
		const string which = argv(2);
		if (which == "rules")
			testChooseRules();
		else if (which == "all") {
			testChooseRules();
			for (const string &name : RUN_TERRAINS) testChoose(name);
		} else
			testChoose(which);
	} else if (cmd == "smooth" && argc > 2) {
		const string which = argv(2);
		if (which == "rules")
			testSmoothRules();
		else if (which == "all") {
			testSmoothRules();
			for (const string &name : RUN_TERRAINS) testSmooth(name, "");
		} else {
			// The plot goes in build/, named after the terrain (a saved grid: its file name without the folder)
			const string base = which.substr(which.find_last_of('/') + 1);
			testSmooth(which, "build/smooth_" + base.substr(0, base.rfind(".txt")) + ".svg");
		}
	} else if (cmd == "grade" && argc > 2) {
		const string which = argv(2);
		if (which == "rules")
			testGradeRules();
		else if (which == "all") {
			testGradeRules();
			for (const string &name : RUN_TERRAINS) testGrade(name);
		} else
			testGrade(which);
	} else if (cmd == "sample") {
		testSampleRun(argc > 2 ? argv(2) : "cone");
	} else if (cmd == "motion") {
		testMotion();
	} else if (cmd == "spawn") {
		testSpawn();
	} else if (cmd == "rebuild") {
		testRebuild();
	} else if (cmd == "sprites") {
		testSprites();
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
		return false;
	}
	return true;
}

// Every command in ALL_COMMANDS, one summary line each. A command's own output (maps, tables) goes to a scratch
// file instead of the screen, and only its failing checks are shown: run the command on its own to see the rest.
static void runAll() {
	cout << "resort_test all: every command (to see one in full, run it on its own)\n";
	const auto start = chrono::steady_clock::now();
	for (const vector<string> &args : ALL_COMMANDS) {
		string name;
		for (const string &a : args) name += (name.empty() ? "" : " ") + a;
		const int before = failures;

		// Send stdout to a scratch file while the command runs. cout and printf both go through stdout's file
		// descriptor, so flush both first: nothing printed earlier may end up in the file, or later on the screen.
		cout.flush();
		fflush(stdout);
		FILE *scratch = tmpfile();
		const int screen = dup(STDOUT_FILENO);
		dup2(fileno(scratch), STDOUT_FILENO);
		runCommand(args);
		cout.flush();
		fflush(stdout);
		dup2(screen, STDOUT_FILENO);
		close(screen);

		const int failed = failures - before;
		printf("  %-5s %s%s\n", failed ? "FAIL" : "ok", name.c_str(),
			   failed ? (": " + to_string(failed) + " check(s) failed").c_str() : "");
		// The failing checks' messages (and any terrain that couldn't be loaded), from the captured output
		rewind(scratch);
		char line[1024];
		while (fgets(line, sizeof line, scratch))
			if (string(line).find("FAIL") != string::npos || string(line).find("unknown terrain") != string::npos)
				printf("          %s", line + string(line).find_first_not_of(' '));
		fclose(scratch);
	}
	printf("(%zu commands, %.1f s)\n", ALL_COMMANDS.size(),
		   chrono::duration<double>(chrono::steady_clock::now() - start).count());
}

int main(int argc, char **argv) {
	const vector<string> args(argv + 1, argv + argc);
	if (!args.empty() && args[0] == "all") {
		runAll();
	} else if (!runCommand(args)) {
		cout << "usage: resort_test all                                    every test, one line per command\n"
				"       resort_test terrain <flat|cone|ridge|crater|all> [+print]\n"
				"       resort_test drainage <flat|cone|ridge|valley|all>\n"
				"       resort_test camps <flat|cone|crater|pitcone|lipcone|valley|all>\n"
				"       resort_test terrain <bump|piles20|piles10|plateau|edgepile|shoulder|summits>\n"
				"       resort_test summits <flat|cone|bump|piles20|piles10|plateau|ridge|edgepile|shoulder|all>\n"
				"       resort_test terrain <steepgentle|cliffcone|pitcone|runs>\n"
				"       resort_test search|rawruns|choose <cone|steepgentle|piles20|ridge|cliffcone|pitcone|flat|all>\n"
				"       resort_test choose rules\n"
				"       resort_test smooth <cone|steepgentle|piles20|ridge|cliffcone|pitcone|flat|all|rules>   (one terrain: also writes build/smooth_<name>.svg)\n"
				"       resort_test grade <cone|steepgentle|piles20|ridge|cliffcone|pitcone|flat|all|rules>\n"
				"       resort_test <command> tests/grids/<saved grid>.txt   (a grid saved with Shift+G, in place of a name)\n"
				"       resort_test sample [<run terrain>]   (Phase 6: sampling a run; cone if none given)\n"
				"       resort_test motion                   (Phase 6: skier motion and carving)\n"
				"       resort_test spawn                    (Phase 6: spawning, seeding, fades and removal)\n"
				"       resort_test rebuild                  (Phase 6: skiers carried over or faded out on a rebuild)\n"
				"       resort_test sprites                  (Phase 6: the skier images as texture layers)\n"
				"       resort_test bases | disk | merge | slope | labels | paths | pq | grid | gridfile\n";
		return 1;
	}
	cout << '\n' << (failures ? to_string(failures) + " check(s) FAILED" : "all checks passed") << '\n';
	return failures;
}
