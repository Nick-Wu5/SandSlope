#include "render/overlay.hpp"
#include <cstddef>
#include "sensor/calibration.hpp"
#include "render/util.hpp"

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
	if (imageTex) { glDeleteTextures(1, &imageTex); imageTex = 0; }
	imageW = imageH = 0;
	verts.clear();
}

void Overlay::appendQuad(vector<Vert> &out, vec2 center, vec2 halfX, vec2 halfY, vec4 color, Kind kind) {
	auto corner = [&](float sx, float sy) {
		return Vert{ center + sx * halfX + sy * halfY, vec2(sx, sy), color, float(kind) };
	};
	Vert bl = corner(-1, -1), br = corner(1, -1), tr = corner(1, 1), tl = corner(-1, 1);
	out.insert(out.end(), { bl, br, tr, tr, tl, bl });
}

void Overlay::addQuad(vec2 center, vec2 halfX, vec2 halfY, vec4 color, Kind kind) {
	appendQuad(verts, center, halfX, halfY, color, kind);
}

void Overlay::addDot(vec2 uv, float radiusMM, vec4 color) {
	vec2 r = Calibration::mmToUV(vec2(radiusMM));
	addQuad(uv, vec2(r.x, 0.0f), vec2(0.0f, r.y), color, DOT);
}

void Overlay::addRing(vec2 uv, float radiusMM, vec4 color) {
	vec2 r = Calibration::mmToUV(vec2(radiusMM));
	addQuad(uv, vec2(r.x, 0.0f), vec2(0.0f, r.y), color, RING);	// Same square as a dot; the shader keeps only the rim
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

void Overlay::setImage(const vector<u8vec4> &rgba, int w, int h) {
	if (!imageTex) {
		glGenTextures(1, &imageTex);
		glBindTexture(GL_TEXTURE_2D, imageTex);
		// Nearest: each pixel stays a crisp square on the sand. Clamp: no wrapping in from the far edge
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
	} else {
		glBindTexture(GL_TEXTURE_2D, imageTex);
	}
	// GL's first row is the bottom of the texture, matching row 0 = bottom of the projection
	if (w == imageW && h == imageH) {
		glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());	// Same size: refill
	} else {
		glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, w, h, 0, GL_RGBA, GL_UNSIGNED_BYTE, rgba.data());
		imageW = w;
		imageH = h;
	}
	glBindTexture(GL_TEXTURE_2D, 0);
}

void Overlay::draw() {
	const bool drawImage = imageShown && imageTex;
	if (verts.empty() && !drawImage) return;

	// The image layer is a sprite covering the whole frame (center (0.5, 0.5), half-size 0.5), untinted.
	// It goes first in the buffer so it's drawn first, under every shape.
	vector<Vert> all;
	if (drawImage) appendQuad(all, vec2(0.5f), vec2(0.5f, 0.0f), vec2(0.0f, 0.5f), vec4(1.0f), SPRITE);
	const GLsizei imageVerts = (GLsizei)all.size();	// 6, or 0 without the image
	all.insert(all.end(), verts.begin(), verts.end());

	glUseProgram(program);
	glBindVertexArray(vao);
	glBindBuffer(GL_ARRAY_BUFFER, vbuf);
	glBufferData(GL_ARRAY_BUFFER, all.size() * sizeof(Vert), all.data(), GL_DYNAMIC_DRAW);
	glActiveTexture(GL_TEXTURE0);

	// Everything is see-through over the terrain
	glEnable(GL_BLEND);
	glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
	if (imageVerts) {
		glBindTexture(GL_TEXTURE_2D, imageTex);
		glDrawArrays(GL_TRIANGLES, 0, imageVerts);
	}
	glBindTexture(GL_TEXTURE_2D, spriteTex);
	glDrawArrays(GL_TRIANGLES, imageVerts, (GLsizei)verts.size());
	glDisable(GL_BLEND);

	glBindTexture(GL_TEXTURE_2D, 0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
	glBindVertexArray(0);
	glUseProgram(0);
}
