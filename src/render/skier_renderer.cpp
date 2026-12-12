#include "render/skier_renderer.hpp"
#include <cstddef>
#include <string>
#include "render/sprite_sheet.hpp"
#include "render/util.hpp"
#include "sensor/calibration.hpp"

using namespace std;
using namespace glm;

void SkierRenderer::init() {
	program = buildProgram(SHADER_DIR "skier_v.glsl", SHADER_DIR "skier_f.glsl");
	glUseProgram(program);
	// The mm -> screen uv scale, the same as Calibration::mmToUV (and so the same mapping the run strips use)
	glUniform2f(glGetUniformLocation(program, "projMm"), PROJ_WIDTH_MM, PROJ_HEIGHT_MM);
	glUniform1f(glGetUniformLocation(program, "spriteForwardRad"), radians(kSpriteForwardDeg));
	glUniform1i(glGetUniformLocation(program, "spriteTex"), 0);	// Texture unit 0
	glUseProgram(0);

	// The characters: assets/skier1.png .. skier<kSkierSpriteCount>.png, one texture array layer each
	vector<string> paths;
	for (int k = 1; k <= kSkierSpriteCount; k++) paths.push_back(PROJECT_DIR "assets/skier" + to_string(k) + ".png");
	const SpriteLayers sprites = loadSpriteLayers(paths);
	glGenTextures(1, &spriteTex);
	glBindTexture(GL_TEXTURE_2D_ARRAY, spriteTex);
	glTexImage3D(GL_TEXTURE_2D_ARRAY, 0, GL_RGBA8, sprites.size, sprites.size, sprites.count, 0, GL_RGBA,
				 GL_UNSIGNED_BYTE, sprites.rgba.data());
	// Linear, no mipmaps: with the art already blown up into 4 x 4 blocks (kSpriteUpscale), linear only blends the
	// thin seam between two blocks, so edges stay crisp and turning stays smooth. One level only (MAX_LEVEL 0), so the
	// texture is complete without mipmaps. Clamp: no wrapping in from the far edge
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_BASE_LEVEL, 0);
	glTexParameteri(GL_TEXTURE_2D_ARRAY, GL_TEXTURE_MAX_LEVEL, 0);
	glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
	// The layers are square (every image is centered in the same square), so the quad is square too. Sized so the art
	// spans kSkierSizeMm: the transparent border around it is extra
	spriteQuadMm = kSkierSizeMm / sprites.artFraction;

	glGenVertexArrays(1, &vao);
	glBindVertexArray(vao);

	// Attribute 0, per vertex: the unit quad's corners, -1..1, in triangle-strip order (two triangles from 4 corners)
	const vec2 corners[4] = { vec2(-1.0f, -1.0f), vec2(1.0f, -1.0f), vec2(-1.0f, 1.0f), vec2(1.0f, 1.0f) };
	glGenBuffers(1, &quadBuf);
	glBindBuffer(GL_ARRAY_BUFFER, quadBuf);
	glBufferData(GL_ARRAY_BUFFER, sizeof corners, corners, GL_STATIC_DRAW);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(vec2), (GLvoid*)0);

	// Attributes 1-5, per instance: one Instance record per skier. Divisor 1 = advance to the next record once per
	// instance (once per skier), not once per vertex; all 4 corners of a skier's quad read the same record
	glGenBuffers(1, &instanceBuf);
	glBindBuffer(GL_ARRAY_BUFFER, instanceBuf);
	auto perInstance = [](GLuint loc, GLint size, size_t offset) {
		glEnableVertexAttribArray(loc);
		glVertexAttribPointer(loc, size, GL_FLOAT, GL_FALSE, sizeof(Instance), (GLvoid*)offset);
		glVertexAttribDivisor(loc, 1);
	};
	perInstance(1, 2, offsetof(Instance, posMm));
	perInstance(2, 1, offsetof(Instance, heading));
	perInstance(3, 2, offsetof(Instance, sizeMm));
	perInstance(4, 1, offsetof(Instance, alpha));
	perInstance(5, 1, offsetof(Instance, sprite));

	glBindVertexArray(0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void SkierRenderer::destroy() {
	if (program) { glDeleteProgram(program); program = 0; }
	if (vao) { glDeleteVertexArrays(1, &vao); vao = 0; }
	if (quadBuf) { glDeleteBuffers(1, &quadBuf); quadBuf = 0; }
	if (instanceBuf) { glDeleteBuffers(1, &instanceBuf); instanceBuf = 0; }
	if (spriteTex) { glDeleteTextures(1, &spriteTex); spriteTex = 0; }
	instances.clear();
}

void SkierRenderer::draw(const SkierSystem &sys) {
	// One record per skier, worked out fresh from the skiers' state
	instances.clear();
	for (const Skier &skier : sys.all()) {
		const SkierPose pose = skierPose(skier);
		instances.push_back({ pose.posMm, pose.headingRad, vec2(spriteQuadMm), sys.alphaOf(skier), float(skier.spriteIdx) });
	}
	instanceCount = (int)instances.size();
	drawCalls = 0;
	if (instances.empty()) return;

	glUseProgram(program);
	glBindVertexArray(vao);
	glBindBuffer(GL_ARRAY_BUFFER, instanceBuf);
	// Replaced whole every frame (at most kMaxSkiers x 28 bytes): STREAM tells the driver it's written once, drawn once
	glBufferData(GL_ARRAY_BUFFER, instances.size() * sizeof(Instance), instances.data(), GL_STREAM_DRAW);

	glActiveTexture(GL_TEXTURE0);
	glBindTexture(GL_TEXTURE_2D_ARRAY, spriteTex);

	glEnable(GL_BLEND);
	// Premultiplied alpha: the shader's color is already multiplied by its alpha, so it's added as is (ONE), and the
	// sand behind is kept in proportion to what the sprite doesn't cover (1 - alpha)
	glBlendFunc(GL_ONE, GL_ONE_MINUS_SRC_ALPHA);
	glDrawArraysInstanced(GL_TRIANGLE_STRIP, 0, 4, (GLsizei)instances.size());	// Every skier, one call
	drawCalls = 1;
	glDisable(GL_BLEND);

	glBindTexture(GL_TEXTURE_2D_ARRAY, 0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
	glBindVertexArray(0);
	glUseProgram(0);
}
