#ifndef TEST_SUPPORT_HPP
#define TEST_SUPPORT_HPP

#include <glm/glm.hpp>
#include <string>
#include <vector>
#include "analysis/terrain_grid.hpp"
#include "ascii_view.hpp"

// What every resort_test suite shares: the PASS / FAIL check, the height printer, the terrain lists, and where the
// synthetic terrains put their features. The suites themselves are declared in suites.hpp.

// Checks that failed so far; main returns it as the exit code
extern int failures;

// Print PASS or FAIL and the description; count a failure
void check(bool ok, const std::string &what);

// Same height range the terrain shader displays: deepest dig .. tallest pile
void printHeights(const std::vector<float> &h, const std::vector<ascii::Marker> &markers = {});

// The terrains the summit tests (Phase 4) run on, in the order "terrain summits" shows them
extern const std::vector<std::string> SUMMIT_TERRAINS;
// The terrains the run tests (Phase 5) use, in the order "terrain runs" shows them
extern const std::vector<std::string> RUN_TERRAINS;

// Cell containing the point (xMM, yMM), measured from the bottom-left corner of the box
int cellAtMM(float xMM, float yMM);

// Where each synthetic terrain's peaks were placed by its generator (mm from the bottom-left corner), so the
// tests can compare what they find against what was built. Must match synth_terrain.cpp. None for flat, ridge
// (its crest is a line) and crater (a ring).
std::vector<glm::vec2> designedPeaks(const std::string &name);

// Where the fingerprint goes with +print: on the cone's (or ridge's) east flank, on the middle row
inline const float PRINT_X_MM = 0.5f * PROJ_WIDTH_MM + 100.0f;
inline const float PRINT_Y_MM = 0.5f * PROJ_HEIGHT_MM;

// Which side of the box ring cell b is on, as a letter. Matches perimeterRing()'s order:
// left side (both left corners), top (incl. top-right corner), right (incl. bottom-right), bottom.
char ringSide(int b);

#endif
