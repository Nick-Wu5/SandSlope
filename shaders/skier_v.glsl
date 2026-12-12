#version 330 core

// Per vertex: a corner of the unit quad
layout(location = 0) in vec2 corner;	// -1..1

// Per instance (one skier each; glVertexAttribDivisor 1): the same for all 4 corners of a skier's quad
layout(location = 1) in vec2 posMm;		// Skier's center on the sand, mm
layout(location = 2) in float heading;	// Direction it faces, radians, 0 = +x, counterclockwise
layout(location = 3) in vec2 sizeMm;	// Quad size, mm: the image's width (x) and height (y), before it's turned
layout(location = 4) in float alpha;
layout(location = 5) in float sprite;	// Which character: the texture array layer

uniform vec2 projMm;			// Size of the projected image on the sand, mm: mm / projMm = screen uv
uniform float spriteForwardRad;	// Which way the characters face in their images (kSpriteForwardDeg): down

smooth out vec2 texUV;		// 0..1 across the image, (0, 0) its bottom-left
flat out float layer;
flat out float skierAlpha;

void main() {
	// The image's forward direction (down, for these characters) turned onto the heading: rotate by the difference
	float turn = heading - spriteForwardRad;
	// Rotate in mm, where right angles are right angles on the sand, and only then convert to screen uv: the projected
	// image is 756 x 603 mm, so uv stretches x and y by different amounts, and rotating in uv would skew the quad
	vec2 local = corner * 0.5 * sizeMm;
	float c = cos(turn), s = sin(turn);
	vec2 mm = posMm + vec2(c * local.x - s * local.y, s * local.x + c * local.y);
	vec2 uv = mm / projMm;							// The same mapping as Calibration::mmToUV (the run strips)
	gl_Position = vec4(uv * 2.0 - 1.0, 0.0, 1.0);	// Screen uv -> clip space, as in overlay_v.glsl
	texUV = corner * 0.5 + 0.5;		// The image itself isn't turned: the quad carries it round
	layer = sprite;
	skierAlpha = alpha;
}
