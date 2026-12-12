#ifndef SUITES_HPP
#define SUITES_HPP

#include <string>

// Every resort_test command, by the file that holds it. main (resort_test.cpp) picks one from the command line.
// Each prints what it finds and calls check(); a name naming no terrain counts as one failure.

// terrain_tests.cpp: the synthetic terrains, and orientation checks for the text printers
void showTerrain(const std::string &name, bool withPrint);
void showQuadrantLabels();
void showPaths();

// grid_tests.cpp: helpers shared by every phase
void testPriorityQueue();
void testGridHelpers();
void testSlope();
void testGridFile();

// base_tests.cpp: Phase 3, bases
void testDrainage(const std::string &name);
void testBases();
void testCamps(const std::string &name);

// summit_tests.cpp: Phase 4, summits
void testDisks();
void testSummits(const std::string &name);
void testMerge();

// run_tests.cpp: Phase 5, runs
void showRunTerrain(const std::string &name);
void testSearch(const std::string &name);
void testRawRuns(const std::string &name);
void testChooseRules();
void testChoose(const std::string &name);
void testSmoothRules();
// svgPath: where to write a plot of the runs (empty = none)
void testSmooth(const std::string &name, const std::string &svgPath);
void testGradeRules();
void testGrade(const std::string &name);

// skier_tests.cpp: Phase 6, skiers
void testSampleRun(const std::string &name);
void testMotion();
void testSpawn();
void testRebuild();
void testSprites();

#endif
