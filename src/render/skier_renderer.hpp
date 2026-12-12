#ifndef SKIER_RENDERER_HPP
#define SKIER_RENDERER_HPP

#include <glad/gl.h>
#include <glm/glm.hpp>
#include <vector>
#include "sim/skiers.hpp"

// Draws every skier in one instanced draw call, on top of the overlay pass (after the run strips).
//
// Instancing: there is one shape, a unit quad of 4 corners, stored once. Each skier is one "instance" of it: a small
// record (position, heading, size, alpha, sprite) in a second buffer, refilled every frame. glDrawArraysInstanced
// draws the quad once per record, all in one call, and glVertexAttribDivisor(attribute, 1) tells GL to step through
// the records once per instance instead of once per vertex. So the vertex shader sees, for every corner, both that
// corner and its skier's record, and places the corner itself (skier_v.glsl).
//
// The characters: every skier image is one layer of a single GL_TEXTURE_2D_ARRAY, all the same size. Each instance
// carries its skier's layer number (spriteIdx), and the fragment shader samples that layer, so all the characters
// still draw in the one call (one texture bound, no switching per skier).
//
// Separate from Overlay, whose shapes are expanded into 6 vertices each on the CPU: mixing the two ways of drawing in
// one class would make both harder to follow.
class SkierRenderer {
public:
	void init();	// Needs a current GL context; throws if the shaders fail to build or a sprite image won't load
	void destroy();

	// Draw every skier in sys, as it stands now (skierPose for where, alphaOf for how visible)
	void draw(const SkierSystem &sys);

	int lastDrawCalls() const { return drawCalls; }		// Draw calls the last draw() made: 1, or 0 with no skiers
	int lastInstances() const { return instanceCount; }	// Skiers the last draw() drew

private:
	// One skier's record in the instance buffer. Matches the per-instance attributes in skier_v.glsl (locations 1-5)
	struct Instance {
		glm::vec2 posMm;	// Center on the sand, mm
		float heading;		// Direction it faces, radians, 0 = +x, counterclockwise
		glm::vec2 sizeMm;	// Quad size, mm: the image's width (x) and height (y), before it's turned
		float alpha;		// 0..1
		float sprite;		// Which character: the texture array layer (Skier::spriteIdx)
	};

	GLuint program = 0;
	GLuint vao = 0;
	GLuint quadBuf = 0;		// The 4 corners of the unit quad, stored once
	GLuint instanceBuf = 0;	// One Instance per skier, refilled every frame
	GLuint spriteTex = 0;	// GL_TEXTURE_2D_ARRAY, one layer per character (see loadSpriteLayers)
	float spriteQuadMm = 0;	// Side of each skier's square quad, mm: big enough that the art inside is kSkierSizeMm
	std::vector<Instance> instances;
	int drawCalls = 0, instanceCount = 0;
};

#endif
