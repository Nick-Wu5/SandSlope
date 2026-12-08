#ifndef OVERLAY_HPP
#define OVERLAY_HPP

#include <glad/gl.h>
#include <glm/glm.hpp>
#include <vector>

// Second draw pass on top of the terrain: soft strips, dots and sprites in screen uv
// (0..1 across the projector frame, (0,0) = bottom-left, same space as the analysis grid).
// Sizes are physical millimeters on the sand, so shapes keep their true size and stay round.
//
// Each frame: clear(), add shapes, draw(). Runs, skiers, lifts and debug markers all draw here.
class Overlay {
public:
	void init();	// Needs a current GL context; throws if the shaders fail to build
	void destroy();

	void clear() { verts.clear(); }
	void addDot(glm::vec2 uv, float radiusMM, glm::vec4 color);
	void addStrip(glm::vec2 a, glm::vec2 b, float widthMM, glm::vec4 color);	// Soft long edges, square ends
	void addSprite(glm::vec2 uv, glm::vec2 sizeMM, glm::vec4 color);			// Color tints the sprite texture

	void draw();	// Alpha-blends everything added since clear()

private:
	enum Kind { DOT = 0, STRIP = 1, SPRITE = 2 };	// Must match overlay_f.glsl
	struct Vert {
		glm::vec2 pos;		// Screen uv
		glm::vec2 local;	// -1..1 across the shape
		glm::vec4 color;
		float kind;
	};

	// Two triangles covering center +- halfX +- halfY (half-extents in screen uv)
	void addQuad(glm::vec2 center, glm::vec2 halfX, glm::vec2 halfY, glm::vec4 color, Kind kind);

	std::vector<Vert> verts;
	GLuint program = 0;
	GLuint vao = 0;
	GLuint vbuf = 0;
	GLuint spriteTex = 0;	// 1x1 white until real sprites are added
};

#endif
