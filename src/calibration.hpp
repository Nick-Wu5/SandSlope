#ifndef CALIBRATION_HPP
#define CALIBRATION_HPP

#include <cstdint>
#include <glm/glm.hpp>
#include <vector>

// Physical size of the projected image on the sand (29.75 x 23.75 in, projector pointing straight down).
// Measure again if the projector is moved or zoomed.
constexpr float PROJ_WIDTH_MM  = 756.0f;
constexpr float PROJ_HEIGHT_MM = 603.0f;

// Color for calibration and alignment markers: magenta stands out on sand and on the camera image
inline const glm::vec4 CALIB_MARKER_COLOR(1.0f, 0.0f, 1.0f, 0.9f);

// Apply a homography to one point: multiply in homogeneous form, then divide by z
inline glm::vec2 applyHomography(const glm::mat3 &H, glm::vec2 p) {
	glm::vec3 q = H * glm::vec3(p, 1.0f);
	return glm::vec2(q) / q.z;
}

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

	// Screen uv -> Kinect uv, as a homogeneous 3x3 matrix (divide by z after multiplying; see applyHomography)
	glm::mat3 homography() const;

	// Kinect pixels (w * h flags, row-major, 1 = inside) whose centers land inside the projected image
	std::vector<uint8_t> kinectRegion(int w, int h) const;

	// A physical size on the sand (mm) as a size in screen uv, and back; per axis, since projector pixels need not be square
	static glm::vec2 mmToUV(glm::vec2 mm) { return mm / glm::vec2(PROJ_WIDTH_MM, PROJ_HEIGHT_MM); }
	static glm::vec2 uvToMM(glm::vec2 uv) { return uv * glm::vec2(PROJ_WIDTH_MM, PROJ_HEIGHT_MM); }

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
