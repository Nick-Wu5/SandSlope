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
	glEnableVertexAttribArray(4);
	glVertexAttribPointer(4, 2, GL_FLOAT, GL_FALSE, sizeof(Vert), (GLvoid*)offsetof(Vert, param));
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
		return Vert{ center + sx * halfX + sy * halfY, vec2(sx, sy), color, float(kind), vec2(0.0f) };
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

void Overlay::addRunStrip(const vector<vec2> &pts, float widthMM, vec4 color, float fillAlpha) {
	if (pts.size() < 2) return;
	// Work in mm, where right angles are real right angles on the sand, then convert back to uv
	vector<vec2> mm;
	for (vec2 p : pts) mm.push_back(Calibration::uvToMM(p));
	const float half = 0.5f * widthMM;
	// Direction of segment k -> k + 1, or none (zero) for a segment too short to have one
	auto dir = [&](size_t k) {
		const vec2 d = mm[k + 1] - mm[k];
		return length(d) > 1e-4f ? normalize(d) : vec2(0.0f);
	};
	// Each point's offset: half the width along the perpendicular of the average of its two segments' directions.
	// The ends have one segment, which is used alone; so is either one if the other has no direction
	vector<vec2> side(mm.size());
	for (size_t k = 0; k < mm.size(); k++) {
		const vec2 in = k > 0 ? dir(k - 1) : vec2(0.0f), out = k + 1 < mm.size() ? dir(k) : vec2(0.0f);
		vec2 along = in + out;
		if (length(along) < 1e-4f) along = length(out) > 0.0f ? out : in;	// An end, or a full U-turn
		along = length(along) > 0.0f ? normalize(along) : vec2(1.0f, 0.0f);
		side[k] = half * vec2(-along.y, along.x);		// Perpendicular, to the left of the direction of travel
	}
	// Each edge's points. On the inside of a bend tighter than half the width, the offsets run past the corner, back,
	// and forward again across their own path: a loop, which would draw as a fan of edge lines. So the loop is cut off
	// where the edge crosses itself, and every point on it moves to that crossing: the inner edge turns a sharp,
	// unbroken corner there. The loop starts where the edge begins to run backward (against the center line), and
	// is closed by the first later segment that crosses the edge from before that point.
	auto cross = [](vec2 a, vec2 b, vec2 c, vec2 d, vec2 &at) {	// Do segments ab and cd cross? Where?
		const vec2 r = b - a, s = d - c;
		const float denom = r.x * s.y - r.y * s.x;
		if (std::fabs(denom) < 1e-9f) return false;		// Parallel (or a zero-length segment)
		const vec2 ac = c - a;
		const float t = (ac.x * s.y - ac.y * s.x) / denom, w = (ac.x * r.y - ac.y * r.x) / denom;
		if (t < 0.0f || t > 1.0f || w < 0.0f || w > 1.0f) return false;
		at = a + t * r;
		return true;
	};
	const int lookBack = int(2.0f * widthMM);	// Segments before the loop to search: well past one width of edge
	auto edge = [&](float u) {
		vector<vec2> e(mm.size());
		for (size_t k = 0; k < mm.size(); k++) e[k] = mm[k] + u * side[k];
		int loopFrom = -1;	// Last point before the edge started running backward, while in a loop; else -1
		for (int k = 1; k < (int)e.size(); k++) {
			if (loopFrom < 0) {
				if (dot(e[k] - e[k - 1], mm[k] - mm[k - 1]) < 0.0f) loopFrom = k - 1;	// The loop starts
				continue;
			}
			vec2 at;
			for (int i = loopFrom - 1; i >= std::max(0, loopFrom - lookBack); i--)
				if (cross(e[i], e[i + 1], e[k - 1], e[k], at)) {
					for (int j = i + 1; j < k; j++) e[j] = at;	// The loop shrinks to the crossing point
					loopFrom = -1;
					break;
				}
		}
		// A run that ends (or starts) inside a bend never closes its loop: hold the last point before it instead
		if (loopFrom >= 0)
			for (size_t j = loopFrom + 1; j < e.size(); j++) e[j] = e[loopFrom];
		return e;
	};
	const vector<vec2> left = edge(1.0f), right = edge(-1.0f);
	// One quad (two triangles) per segment, between the edge points at its two ends. local.y = u: +1 on the left
	// edge, -1 on the right, 0 on the center line; the shader turns |u| into the edge lines and the fill
	const vec2 param(fillAlpha, half);
	auto vert = [&](vec2 pMM, float u) { return Vert{ Calibration::mmToUV(pMM), vec2(0.0f, u), color, float(RUN), param }; };
	for (size_t k = 0; k + 1 < mm.size(); k++) {
		const Vert l0 = vert(left[k], 1.0f), r0 = vert(right[k], -1.0f), l1 = vert(left[k + 1], 1.0f), r1 = vert(right[k + 1], -1.0f);
		verts.insert(verts.end(), { r0, r1, l1, l1, l0, r0 });
	}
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
