#ifndef OVERLAY_HPP
#define OVERLAY_HPP

#include <glad/gl.h>
#include <glm/glm.hpp>
#include <glm/gtc/type_precision.hpp>	// u8vec4
#include <vector>

// Second draw pass on top of the terrain: soft strips, dots and sprites in screen uv
// (0..1 across the projector frame, (0,0) = bottom-left, same space as the terrain grid).
// Sizes are physical millimeters on the sand, so shapes keep their true size and stay round.
//
// Each frame: clear(), add shapes, draw(). Runs, skiers, lifts and debug markers all draw here.
//
// It also has one full-frame image layer, drawn under the shapes: a small picture stretched over the
// whole projection, e.g. one pixel per terrain grid cell for a per-cell debug tint. The picture is
// uploaded only when it changes (setImage); each frame that wants it shown calls addImage(), like a shape.
class Overlay {
public:
	void init();	// Needs a current GL context; throws if the shaders fail to build
	void destroy();

	void clear() { verts.clear(); imageShown = false; }
	void addDot(glm::vec2 uv, float radiusMM, glm::vec4 color);
	void addRing(glm::vec2 uv, float radiusMM, glm::vec4 color);	// Outline only: a thin line (fixed px) at the radius
	void addStrip(glm::vec2 a, glm::vec2 b, float widthMM, glm::vec4 color);	// Soft long edges, square ends
	void addSprite(glm::vec2 uv, glm::vec2 sizeMM, glm::vec4 color);			// Color tints the sprite texture

	// Upload the image layer: w x h straight-alpha RGBA pixels, row-major, row 0 at the BOTTOM of the
	// projection (screen uv v = 0), so a terrain grid's per-cell colors (cell (0,0) bottom-left) go in as-is.
	// Pixels stay crisp squares (no smoothing between them).
	void setImage(const std::vector<glm::u8vec4> &rgba, int w, int h);
	void addImage() { imageShown = true; }	// Show the image layer this frame (until the next clear())

	void draw();	// Alpha-blends everything added since clear()

private:
	enum Kind { DOT = 0, STRIP = 1, SPRITE = 2, RING = 3 };	// Must match overlay_f.glsl
	struct Vert {
		glm::vec2 pos;		// Screen uv
		glm::vec2 local;	// -1..1 across the shape
		glm::vec4 color;
		float kind;
	};

	// Two triangles covering center +- halfX +- halfY (half-extents in screen uv)
	void addQuad(glm::vec2 center, glm::vec2 halfX, glm::vec2 halfY, glm::vec4 color, Kind kind);
	static void appendQuad(std::vector<Vert> &out, glm::vec2 center, glm::vec2 halfX, glm::vec2 halfY,
						   glm::vec4 color, Kind kind);	// Same, into any vertex list

	std::vector<Vert> verts;
	GLuint program = 0;
	GLuint vao = 0;
	GLuint vbuf = 0;
	GLuint spriteTex = 0;	// 1x1 white until real sprites are added

	GLuint imageTex = 0;	// Image layer (0 until the first setImage)
	int imageW = 0, imageH = 0;
	bool imageShown = false;
};

#endif
