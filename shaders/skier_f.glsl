#version 330 core

// A skier: its character's image, from its layer of the texture array, faded by its alpha.

smooth in vec2 texUV;		// 0..1 across the image
flat in float layer;		// Which character
flat in float skierAlpha;

uniform sampler2DArray spriteTex;	// One layer per character, premultiplied alpha (see loadSpriteLayers)

out vec4 outCol;

void main() {
	// Premultiplied, so fading is just scaling all four channels. Straight alpha would darken the edges: the linear
	// filter mixes an opaque texel with the transparent one beside it (stored black), giving a half-transparent
	// half-black color, a dark fringe. Premultiplied, that mix is exactly half the color at half coverage.
	outCol = texture(spriteTex, vec3(texUV, layer)) * skierAlpha;
}
