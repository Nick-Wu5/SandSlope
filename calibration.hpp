#ifndef CALIBRATION_HPP
#define CALIBRATION_HPP

#include <glm/glm.hpp>

// Projector <-> Kinect alignment.
// Screen uv (0..1 across the projector frame, (0,0) = bottom-left) is mapped to Kinect texture uv
// by a homography defined by where each screen corner lands in the Kinect image ("corner pin").
// A single homography is exact for one plane, so calibrate with the sand at its base level.
struct Calibration {
	// Corner indices, in screen uv: BL = (0,0), BR = (1,0), TR = (1,1), TL = (0,1)
	enum Corner { BL = 0, BR = 1, TR = 2, TL = 3 };
	static const glm::vec2 SCREEN_CORNERS[4];

	glm::vec2 corners[4];		// Kinect uv seen at each screen corner

	Calibration() { reset(); }

	// Default: full Kinect image, shown upright (v is flipped because Kinect row 0, the image top, lands at texture v = 0)
	void reset();

	// Screen uv -> Kinect uv, as a homogeneous 3x3 matrix (divide by z after multiplying)
	glm::mat3 homography() const;

	// Apply the homography to one screen uv point
	glm::vec2 apply(glm::vec2 screenUV) const;

	// Move the projected image at corner i by delta (in screen uv): the content that was at
	// (corner - delta) now shows at the corner, so the picture appears to shift by +delta
	void nudgeCorner(int i, glm::vec2 delta);

	void flipHorizontal();	// Mirror left <-> right
	void flipVertical();	// Mirror top <-> bottom
	void rotate90();		// Rotate the projected image 90 degrees

	// Plain text file; load returns false (and leaves values unchanged) if missing or malformed
	bool load(const char *path);
	bool save(const char *path) const;

	void print() const;	// Dump current values to stderr
};

#endif
