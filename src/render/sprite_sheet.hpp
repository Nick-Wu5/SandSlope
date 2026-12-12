#ifndef SPRITE_SHEET_HPP
#define SPRITE_SHEET_HPP

#include <string>
#include <vector>

// The skier characters, prepared for the GPU: every image turned into one layer of a stack of same-size RGBA images,
// to upload as one GL_TEXTURE_2D_ARRAY. Plain C++ (no GL), so resort_test can check the layers without a window.
struct SpriteLayers {
	int size = 0;		// Width = height of every layer, in texels
	int count = 0;		// Layers: one per image, in the order the paths were given
	// The largest image's side over a layer's side (before the upscale both are in image pixels): how much of the
	// layer the art spans. The quad is drawn kSkierSizeMm / artFraction across, so the art itself is kSkierSizeMm.
	float artFraction = 1.0f;
	// count layers of size x size texels, 4 bytes each (RGBA), layer by layer. Row 0 of a layer is its BOTTOM (as
	// glTexImage3D expects), so the top of each image is at the top of its layer. Premultiplied alpha: r, g, b are
	// already multiplied by a.
	std::vector<unsigned char> rgba;
};

// Load the PNGs at paths into layers. Each image is centered in a square as wide as the largest image plus
// kSpritePadPx of transparent border all round (the images needn't be the same size: the smaller ones just get more
// border, and every character keeps the same size of pixel), then every image pixel becomes a kSpriteUpscale x
// kSpriteUpscale block of identical texels, flipped bottom-row-first and premultiplied.
// Throws std::runtime_error naming the file if one can't be read.
SpriteLayers loadSpriteLayers(const std::vector<std::string> &paths);

#endif
