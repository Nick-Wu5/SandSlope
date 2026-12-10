#include "sensor/calibration.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
#include <string>
#include <utility>

using namespace std;
using namespace glm;

const vec2 Calibration::SCREEN_CORNERS[4] = { vec2(0, 0), vec2(1, 0), vec2(1, 1), vec2(0, 1) };

void Calibration::reset() {
	// Screen bottom shows Kinect bottom (v = 1), screen top shows Kinect top (v = 0)
	corners[BL] = vec2(0, 1);
	corners[BR] = vec2(1, 1);
	corners[TR] = vec2(1, 0);
	corners[TL] = vec2(0, 0);
}

mat3 Calibration::homography() const {
	// Unit square -> quad (Heckbert, "Fundamentals of Texture Mapping", 1989).
	// Maps (0,0),(1,0),(1,1),(0,1) to corners 0..3:
	//   x = (a u + b v + c) / (g u + h v + 1),  y = (d u + e v + f) / (g u + h v + 1)
	float x0 = corners[0].x, y0 = corners[0].y;
	float x1 = corners[1].x, y1 = corners[1].y;
	float x2 = corners[2].x, y2 = corners[2].y;
	float x3 = corners[3].x, y3 = corners[3].y;

	float dx1 = x1 - x2, dx2 = x3 - x2, dx3 = x0 - x1 + x2 - x3;
	float dy1 = y1 - y2, dy2 = y3 - y2, dy3 = y0 - y1 + y2 - y3;
	float den = dx1 * dy2 - dx2 * dy1;

	float g = 0.0f, h = 0.0f;	// Stays affine if the quad is a parallelogram (or degenerate)
	if (fabs(den) > 1e-9f) {
		g = (dx3 * dy2 - dx2 * dy3) / den;
		h = (dx1 * dy3 - dx3 * dy1) / den;
	}
	float a = x1 - x0 + g * x1, b = x3 - x0 + h * x3, c = x0;
	float d = y1 - y0 + g * y1, e = y3 - y0 + h * y3, f = y0;

	// glm is column-major: each vec3 is one column
	return mat3(vec3(a, d, g), vec3(b, e, h), vec3(c, f, 1.0f));
}

vector<uint8_t> Calibration::kinectRegion(int w, int h) const {
	// A pixel is inside if the inverse homography (Kinect uv -> screen uv) lands its center within the screen (0..1)
	mat3 toScreen = inverse(homography());	// Kinect uv -> screen uv
	vector<uint8_t> region(w * h);
	for (int y = 0; y < h; y++) {
		for (int x = 0; x < w; x++) {
			vec3 p = toScreen * vec3((x + 0.5f) / w, (y + 0.5f) / h, 1.0f);
			vec2 screenUV = vec2(p) / p.z;
			bool in = p.z > 0.0f	// z <= 0: beyond the quad's horizon, never on screen
				&& all(greaterThanEqual(screenUV, vec2(0.0f))) && all(lessThanEqual(screenUV, vec2(1.0f)));
			region[y * w + x] = in ? 1 : 0;
		}
	}
	return region;
}

void Calibration::nudgeCorner(int i, vec2 delta) {
	corners[i] = applyHomography(homography(), SCREEN_CORNERS[i] - delta);
}

void Calibration::flipHorizontal() {
	swap(corners[BL], corners[BR]);
	swap(corners[TL], corners[TR]);
}

void Calibration::flipVertical() {
	swap(corners[BL], corners[TL]);
	swap(corners[BR], corners[TR]);
}

void Calibration::rotate90() {
	vec2 first = corners[0];
	for (int i = 0; i < 3; i++) corners[i] = corners[i + 1];
	corners[3] = first;
}

bool Calibration::load(const char *path) {
	ifstream in(path);
	if (!in) return false;

	Calibration c;
	string tag;
	if (!(in >> tag) || tag != "corners") return false;
	for (int i = 0; i < 4; i++)
		if (!(in >> c.corners[i].x >> c.corners[i].y)) return false;

	*this = c;
	return true;
}

bool Calibration::save(const char *path) const {
	ofstream out(path);
	if (!out) return false;
	out << "corners";
	for (int i = 0; i < 4; i++) out << " " << corners[i].x << " " << corners[i].y;
	out << "\n";
	return bool(out);
}

void Calibration::print() const {
	static const char *names[4] = { "BL", "BR", "TR", "TL" };
	cerr << "Calibration corners (Kinect uv):";
	for (int i = 0; i < 4; i++) cerr << " " << names[i] << "=(" << corners[i].x << ", " << corners[i].y << ")";
	cerr << endl;
}
