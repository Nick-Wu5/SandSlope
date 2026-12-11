#ifndef ASCII_VIEW_HPP
#define ASCII_VIEW_HPP

#include <functional>
#include <vector>

// Print a per-cell grid (idx = j * w + i, cell (0,0) = bottom-left) to stdout as text, viewed from above:
// the top row of the box is printed first, so the terminal matches the box. Downsampled to fit about
// 80 columns, taking twice as many rows per character as columns because terminal characters are
// about twice as tall as they are wide. That way a circle in the box prints as a circle.
// A frame of '+', '-' and '|' marks the box edges, where bases will sit.
namespace ascii {

// A character to draw on top of the height shades at one cell, e.g. '^' for a summit. Pick characters that
// are NOT in the shade ramp (" .:-=+*#%@"), or the marker vanishes into the shading around it.
struct Marker {
	int idx;	// Cell index (j * w + i)
	char ch;
};

// Draw a path (e.g. a ski run's cells, in order) as markers: one marker per cell, all with character ch, appended
// to markers. Use one letter per path (A, B, C, ...). A character covers several cells, so a path prints as a
// chain of its letter, and where paths cross or merge the one appended LATER shows.
void addPath(std::vector<Marker> &markers, const std::vector<int> &cells, char ch);

// Heights as shade characters, ' ' (lowest) to '@' (highest), over a fixed mm range.
// The range is fixed rather than taken from the grid's own min and max, so flat sand with 1 mm of noise
// prints as flat instead of being stretched into the full ramp.
// Optional markers are drawn over the shades. One character covers several cells (2 x 4 on a 160-wide
// grid), so markers that land in the same block collide: the one LATER in the list wins. List the most
// important markers last (e.g. rejected candidates first, summits after).
void printHeights(const std::vector<float> &h, int w, int hgt, float lowMM, float highMM,
				  const std::vector<Marker> &markers = {});

// Labels as characters: labelChar turns a label into the character printed for it
void printLabels(const std::vector<int> &label, int w, int hgt, const std::function<char(int)> &labelChar);

}

#endif
