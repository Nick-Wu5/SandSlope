#include "analysis/grid_file.hpp"
#include <fstream>
#include <iomanip>
#include "analysis/terrain_grid.hpp"

using namespace std;

static const char *HEADER = "SandSlope terrain grid";

bool saveGridHeights(const string &path, const vector<float> &h, int version) {
	ofstream out(path);
	if (!out) return false;
	out << HEADER << '\n'
		<< "size " << GRID_W << ' ' << GRID_H << " cell " << CELL_W_MM << ' ' << CELL_H_MM << " mm\n"
		<< "version " << version << '\n'
		<< setprecision(9);		// max_digits10 for float: each value reads back exactly
	for (int j = 0; j < GRID_H; j++) {
		for (int i = 0; i < GRID_W; i++) out << (i ? " " : "") << h[TerrainGrid::cellIndex(glm::ivec2(i, j))];
		out << '\n';
	}
	return bool(out);
}

bool loadGridHeights(const string &path, vector<float> &h, int *version, string &error) {
	ifstream in(path);
	if (!in) { error = "can't open " + path; return false; }

	string line;
	if (!getline(in, line) || line != HEADER) { error = path + " is not a saved terrain grid"; return false; }
	string word, cellWord;
	int w = 0, gh = 0, v = 0;
	float cw = 0.0f, ch = 0.0f;
	if (!(in >> word >> w >> gh >> cellWord >> cw >> ch >> word) || !(in >> word >> v)) {
		error = path + ": bad header";
		return false;
	}
	// Only the cell count has to match: the analysis indexes cells by count. The cell size is in the file for a
	// reader; it comes from the projection size in terrain_grid.hpp, which a saved grid can't change.
	if (w != GRID_W || gh != GRID_H) {
		error = path + " is " + to_string(w) + "x" + to_string(gh) + ", this build's grid is " + to_string(GRID_W) +
				"x" + to_string(GRID_H);
		return false;
	}

	h.assign(GRID_W * GRID_H, 0.0f);
	for (int j = 0; j < GRID_H; j++)
		for (int i = 0; i < GRID_W; i++)
			if (!(in >> h[TerrainGrid::cellIndex(glm::ivec2(i, j))])) {
				error = path + ": ends early, at cell (" + to_string(i) + "," + to_string(j) + ")";
				return false;
			}
	if (version) *version = v;
	return true;
}
