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

// Heights as shade characters, ' ' (lowest) to '@' (highest), over a fixed mm range.
// The range is fixed rather than taken from the grid's own min and max, so flat sand with 1 mm of noise
// prints as flat instead of being stretched into the full ramp.
void printHeights(const std::vector<float> &h, int w, int hgt, float lowMM, float highMM);

// Labels as characters: labelChar turns a label into the character printed for it
void printLabels(const std::vector<int> &label, int w, int hgt, const std::function<char(int)> &labelChar);

}

#endif
