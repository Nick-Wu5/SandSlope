#include "overlay.hpp"
#include <cstddef>
#include "calibration.hpp"
#include "util.hpp"

using namespace std;
using namespace glm;

void Overlay::init() {
	program = buildProgram(SHADER_DIR "overlay_v.glsl", SHADER_DIR "overlay_f.glsl");

	glUseProgram(program);
	glUniform1i(glGetUniformLocation(program, "spriteTex"), 0);	// Texture unit 0
	glUseProgram(0);

	// Vertex array and buffer; the buffer is refilled every frame in draw()
	glGenVertexArrays(1, &vao);
	glBindVertexArray(vao);
	glGenBuffers(1, &vbuf);
	glBindBuffer(GL_ARRAY_BUFFER, vbuf);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(Vert), (GLvoid*)offsetof(Vert, pos));
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(Vert), (GLvoid*)offsetof(Vert, local));
	glEnableVertexAttribArray(2);
	glVertexAttribPointer(2, 4, GL_FLOAT, GL_FALSE, sizeof(Vert), (GLvoid*)offsetof(Vert, color));
	glEnableVertexAttribArray(3);
	glVertexAttribPointer(3, 1, GL_FLOAT, GL_FALSE, sizeof(Vert), (GLvoid*)offsetof(Vert, kind));
	glBindVertexArray(0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);

	// Default sprite: 1x1 white, so a sprite draws as a solid tinted rectangle
	const GLubyte white[4] = { 255, 255, 255, 255 };
	glGenTextures(1, &spriteTex);
	glBindTexture(GL_TEXTURE_2D, spriteTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, 1, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, white);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	glBindTexture(GL_TEXTURE_2D, 0);
}

void Overlay::destroy() {
	if (program) { glDeleteProgram(program); program = 0; }
	if (vao) { glDeleteVertexArrays(1, &vao); vao = 0; }
	if (vbuf) { glDeleteBuffers(1, &vbuf); vbuf = 0; }
	if (spriteTex) { glDeleteTextures(1, &spriteTex); spriteTex = 0; }
	verts.clear();
}

void Overlay::addQuad(vec2 center, vec2 halfX, vec2 halfY, vec4 color, Kind kind) {
	auto corner = [&](float sx, float sy) {
		return Vert{ center + sx * halfX + sy * halfY, vec2(sx, sy), color, float(kind) };
	};
	Vert bl = corner(-1, -1), br = corner(1, -1), tr = corner(1, 1), tl = corner(-1, 1);
	verts.insert(verts.end(), { bl, br, tr, tr, tl, bl });
}

void Overlay::addDot(vec2 uv, float radiusMM, vec4 color) {
	vec2 r = Calibration::mmToUV(vec2(radiusMM));
	addQuad(uv, vec2(r.x, 0.0f), vec2(0.0f, r.y), color, DOT);
}

void Overlay::addStrip(vec2 a, vec2 b, float widthMM, vec4 color) {
	// Work out the sideways direction in mm, where right angles are real right angles on the sand
	vec2 alongMM = Calibration::uvToMM(b - a);
	float lengthMM = length(alongMM);
	if (lengthMM < 1e-3f) return;	// Zero-length strip has no direction
	vec2 acrossMM = vec2(-alongMM.y, alongMM.x) / lengthMM * (0.5f * widthMM);
	addQuad(0.5f * (a + b), 0.5f * (b - a), Calibration::mmToUV(acrossMM), color, STRIP);
}

void Overlay::addSprite(vec2 uv, vec2 sizeMM, vec4 color) {
	vec2 half = Calibration::mmToUV(0.5f * sizeMM);
	addQuad(uv, vec2(half.x, 0.0f), vec2(0.0f, half.y), color, SPRITE);
}

void Overlay::draw() {
	if (verts.empty()) return;

	glUseProgram(program);
	glBindVertexArray(vao);
	glBindBuffer(GL_ARRAY_BUFFER, vbuf);
	glBufferData(GL_ARRAY_BUFFER, verts.size() * sizeof(Vert), verts.data(), GL_DYNAMIC_DRAW);
	glActiveTexture(GL_TEXTURE0);
	glBindTexture(GL_TEXTURE_2D, spriteTex);

	// Shapes are see-through over the terrain
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	glDrawArrays(GL_TRIANGLES, 0, (GLsizei)verts.size());
	glDisable(GL_BLEND);

	glBindTexture(GL_TEXTURE_2D, 0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
	glBindVertexArray(0);
	glUseProgram(0);
}
