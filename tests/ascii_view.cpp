#include "ascii_view.hpp"
#include <algorithm>
#include <iostream>
#include <string>

using namespace std;

namespace ascii {

static const int TARGET_COLS = 80;				// Fits a standard terminal
static const string SHADES = " .:-=+*#%@";		// Lowest to highest: denser character = taller sand

// Walk the grid in blocks of stepX x stepY cells, top row of the box first, and print one character per
// block inside a frame. charAt(i0, j0, i1, j1) picks the character for the cells i0..i1-1, j0..j1-1.
// Both printers share this, so heights and labels always line up when printed one under the other.
static void printBlocks(int w, int hgt, const function<char(int, int, int, int)> &charAt) {
	const int stepX = max(1, (w + TARGET_COLS - 1) / TARGET_COLS);	// Cells per column (2 for a 160-wide grid)
	const int stepY = 2 * stepX;									// Cells per row: characters are ~2x tall
	const int cols = (w + stepX - 1) / stepX;
	const int rows = (hgt + stepY - 1) / stepY;

	const string edge = "+" + string(cols, '-') + "+";
	cout << edge << '\n';
	for (int r = rows - 1; r >= 0; r--) {	// j = 0 is the bottom of the box, so print the last block row first
		const int j0 = r * stepY, j1 = min(hgt, j0 + stepY);
		string line = "|";
		for (int c = 0; c < cols; c++) {
			const int i0 = c * stepX, i1 = min(w, i0 + stepX);
			line += charAt(i0, j0, i1, j1);
		}
		cout << line << "|\n";
	}
	cout << edge << '\n';
}

void addPath(vector<Marker> &markers, const vector<int> &cells, char ch) {
	for (int idx : cells) markers.push_back({ idx, ch });
}

void printHeights(const vector<float> &h, int w, int hgt, float lowMM, float highMM, const vector<Marker> &markers) {
	// Per cell: 1 + the position of the last marker on it in the list, or 0 for none. Storing the list
	// position (not the character) lets a block pick the marker that came latest, whichever cell it's on.
	vector<int> markerAt(w * hgt, 0);
	for (int k = 0; k < (int)markers.size(); k++) markerAt[markers[k].idx] = k + 1;

	const int levels = (int)SHADES.size();
	printBlocks(w, hgt, [&](int i0, int j0, int i1, int j1) {
		int latest = 0;
		for (int j = j0; j < j1; j++)
			for (int i = i0; i < i1; i++)
				latest = max(latest, markerAt[j * w + i]);
		if (latest > 0) return markers[latest - 1].ch;	// A marker in this block hides the shade


		// Average the block, so a narrow feature (a fingerprint) still shows up as a lighter character
		float sum = 0.0f;
		for (int j = j0; j < j1; j++)
			for (int i = i0; i < i1; i++)
				sum += h[j * w + i];
		float mean = sum / ((i1 - i0) * (j1 - j0));
		int level = (int)((mean - lowMM) / (highMM - lowMM) * levels);
		return SHADES[clamp(level, 0, levels - 1)];
	});
	cout << "shades \"" << SHADES << "\" = " << lowMM << " .. " << highMM << " mm, "
		 << (highMM - lowMM) / levels << " mm per step\n";
}

void printLabels(const vector<int> &label, int w, int hgt, const function<char(int)> &labelChar) {
	// Labels can't be averaged, so each block shows its center cell's label. Near a divide that can be
	// off by a cell or two, which is fine for viewing.
	printBlocks(w, hgt, [&](int i0, int j0, int i1, int j1) {
		int ic = (i0 + i1) / 2, jc = (j0 + j1) / 2;
		return labelChar(label[jc * w + ic]);
	});
}

}
