#ifndef GRID_FILE_HPP
#define GRID_FILE_HPP

#include <string>
#include <vector>

// Saving and loading a terrain grid's heights, so a shape built on real sand can be replayed in resort_test:
// the app saves the grid it just analyzed (Shift+G), and resort_test takes the file's path wherever it takes a
// terrain name. The analysis is deterministic, so the replay gives exactly the bases, summits and runs the app had.
//
// Plain text, so a saved grid can be read and diffed:
//   SandSlope terrain grid
//   size 160 128 cell 4.725 4.711 mm
//   version 6754
//   then GRID_H rows of GRID_W heights in mm, row j = 0 (the bottom of the projection) first
// Heights are written with 9 significant digits, enough for every float to read back bit for bit.

// Write heights h (GRID_W x GRID_H, row-major) and the terrain version they were built from. False if the file
// can't be written.
bool saveGridHeights(const std::string &path, const std::vector<float> &h, int version);

// Read a file written by saveGridHeights into h (and its version, if wanted). False, with the reason in error, if
// the file is missing, isn't a saved grid, or is a different size from this build's grid.
bool loadGridHeights(const std::string &path, std::vector<float> &h, int *version, std::string &error);

#endif
