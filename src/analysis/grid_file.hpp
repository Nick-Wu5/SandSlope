#ifndef GRID_FILE_HPP
#define GRID_FILE_HPP

#include <string>
#include <vector>

// Save / load a terrain grid's heights, so real sand can be replayed in resort_test: the app saves with Shift+G,
// and resort_test takes the path wherever it takes a terrain name. Deterministic, so the replay matches exactly.
//
// Plain text, so a saved grid can be read and diffed:
//   SandSlope terrain grid
//   size 160 128 cell 4.725 4.711 mm
//   version 6754
//   then GRID_H rows of GRID_W heights in mm, row j = 0 (the bottom of the projection) first
// 9 significant digits, so every float reads back bit for bit

// Write heights h and the terrain version they were built from. False if the file can't be written
bool saveGridHeights(const std::string &path, const std::vector<float> &h, int version);

// Read a saveGridHeights file into h (and version, if wanted). False, with error set, if missing, malformed or
// a different grid size
bool loadGridHeights(const std::string &path, std::vector<float> &h, int *version, std::string &error);

#endif
