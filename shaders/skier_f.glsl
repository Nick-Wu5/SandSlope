#version 330 core

// A skier: its character's image, from its layer of the texture array, faded by its alpha

smooth in vec2 texUV;		// 0..1 across the image
flat in float layer;		// Which character
flat in float skierAlpha;

uniform sampler2DArray spriteTex;	// One layer per character, premultiplied alpha (see loadSpriteLayers)

out vec4 outCol;

void main() {
	// Premultiplied, so fading scales all four channels. Straight alpha would leave a dark fringe where the filter
	// mixes an opaque texel with a transparent (black) one
	outCol = texture(spriteTex, vec3(texUV, layer)) * skierAlpha;
}
