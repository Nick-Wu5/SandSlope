#ifndef ASCII_VIEW_HPP
#define ASCII_VIEW_HPP

#include <functional>
#include <vector>

// Print a per-cell grid to stdout viewed from above (top row first), downsampled to ~80 columns with twice as many
// rows per character as columns (terminal characters are ~2x tall), so circles print round. Framed by + - |
namespace ascii {

// A character to draw on top of the height shades at one cell, e.g. '^' for a summit. Pick characters that
// are NOT in the shade ramp (" .:-=+*#%@"), or the marker vanishes into the shading around it
struct Marker {
	int idx;	// Cell index (j * w + i)
	char ch;
};

// Append a path (e.g. a run's cells) as markers with character ch, one letter per path. Where paths cross, the
// later one shows
void addPath(std::vector<Marker> &markers, const std::vector<int> &cells, char ch);

// Heights as shades ' ' (lowest) to '@' over a fixed mm range, so 1 mm of noise prints flat. Markers draw over the
// shades; markers in one character block collide and the LATER one wins, so list the most important last
void printHeights(const std::vector<float> &h, int w, int hgt, float lowMM, float highMM,
				  const std::vector<Marker> &markers = {});

// Labels as characters: labelChar turns a label into the character printed for it
void printLabels(const std::vector<int> &label, int w, int hgt, const std::function<char(int)> &labelChar);

}

#endif
