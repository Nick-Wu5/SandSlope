#ifndef SPRITE_SHEET_HPP
#define SPRITE_SHEET_HPP

#include <string>
#include <vector>

// The skier characters as same-size RGBA layers for one GL_TEXTURE_2D_ARRAY. No GL, so resort_test can check them
struct SpriteLayers {
	int size = 0;		// Width = height of every layer, in texels
	int count = 0;		// Layers: one per image, in the order the paths were given
	// Share of a layer's side the art spans; the quad is drawn kSkierSizeMm / artFraction across
	float artFraction = 1.0f;
	// count layers of size x size RGBA texels, layer by layer. Row 0 is a layer's BOTTOM (as glTexImage3D expects).
	// Premultiplied alpha
	std::vector<unsigned char> rgba;
};

// Load the PNGs into layers: each centered in a square as wide as the largest plus kSpritePadPx of transparent
// border, upscaled by kSpriteUpscale, flipped bottom-row-first and premultiplied. Throws naming a bad file
SpriteLayers loadSpriteLayers(const std::vector<std::string> &paths);

#endif
