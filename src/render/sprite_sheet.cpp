#include "render/sprite_sheet.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "analysis/params.hpp"

// stb_image (external/stb): a one-file PNG reader. This file is the one place its code is compiled in
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#include <stb_image.h>

using namespace std;

SpriteLayers loadSpriteLayers(const vector<string> &paths) {
	// Read every image first: the layer size depends on the largest
	struct Image { int w, h; vector<unsigned char> px; };	// As stored in the PNG: RGBA, row 0 at the TOP
	vector<Image> images;
	int largest = 0;
	for (const string &path : paths) {
		int w = 0, h = 0, channels = 0;
		unsigned char *data = stbi_load(path.c_str(), &w, &h, &channels, 4);	// 4: always give RGBA
		if (!data) throw runtime_error("Could not load sprite " + path + ": " + stbi_failure_reason());
		images.push_back({ w, h, vector<unsigned char>(data, data + w * h * 4) });
		stbi_image_free(data);
		largest = std::max({ largest, w, h });
	}

	const int padded = largest + 2 * kSpritePadPx;	// A layer's side in image pixels
	SpriteLayers out;
	out.count = (int)images.size();
	out.size = padded * kSpriteUpscale;
	out.artFraction = float(largest) / float(padded);
	out.rgba.assign(size_t(out.size) * out.size * 4 * out.count, 0);	// All transparent: the border stays that way

	for (int k = 0; k < out.count; k++) {
		const Image &img = images[k];
		unsigned char *layer = &out.rgba[size_t(k) * out.size * out.size * 4];
		const int x0 = (padded - img.w) / 2, y0 = (padded - img.h) / 2;	// Where the image sits, counted from the top
		for (int y = 0; y < img.h; y++)
			for (int x = 0; x < img.w; x++) {
				// Premultiply: a transparent pixel becomes (0, 0, 0, 0) whatever color the PNG stored there, and a
				// half-covered texel blended by the filter keeps its true color instead of darkening (see skier_f.glsl)
				const unsigned char *p = &img.px[(size_t(y) * img.w + x) * 4];
				const float a = p[3] / 255.0f;
				const unsigned char texel[4] = { (unsigned char)lround(p[0] * a), (unsigned char)lround(p[1] * a),
												 (unsigned char)lround(p[2] * a), p[3] };
				// The PNG counts rows from the top, GL from the bottom: image row y lands at layer row
				// padded - 1 - (y0 + y). Then the pixel fills its whole kSpriteUpscale x kSpriteUpscale block
				const int col = x0 + x, row = padded - 1 - (y0 + y);
				for (int dy = 0; dy < kSpriteUpscale; dy++)
					for (int dx = 0; dx < kSpriteUpscale; dx++)
						copy(texel, texel + 4,
							 &layer[(size_t(row * kSpriteUpscale + dy) * out.size + col * kSpriteUpscale + dx) * 4]);
			}
	}
	return out;
}
