#version 330 core

smooth in vec2 shapeUV;		// -1..1 across the shape (x along, y across)
smooth in vec4 shapeColor;
flat in int shapeKind;		// 0 = dot, 1 = soft strip, 2 = sprite, 3 = ring

uniform sampler2D spriteTex;	// Sprite image (1x1 white by default)

out vec4 outCol;

const float EDGE_SOFTNESS = 0.3;	// Outer fraction of a dot's radius / a strip's half-width that fades out
const float RING_WIDTH_PX = 3.0;	// Ring line width in projector pixels, drawn just inside the radius

void main() {
	// Derivatives before any branch (see terrain_f.glsl): fwidth needs all neighboring fragments to run it
	float r = length(shapeUV);	// 0 at the center, 1 at the radius
	float rPerPx = fwidth(r);	// Change in r per screen pixel

	if (shapeKind == 3) {
		// Ring: only a thin line at the radius, so whatever is under the circle stays visible.
		// Width in pixels (like the contour lines), so it stays crisp at any radius. Edges are
		// anti-aliased over one pixel on each side.
		float px = (1.0 - r) / max(rPerPx, 1e-6);	// Pixels inside the radius (negative outside)
		float alpha = clamp(px + 0.5, 0.0, 1.0) * clamp(RING_WIDTH_PX - px + 0.5, 0.0, 1.0);
		outCol = vec4(shapeColor.rgb, shapeColor.a * alpha);
		return;
	}
	if (shapeKind == 2) {
		// Sprite: the image tinted by the color. textureLod, since sprites have no mipmaps
		outCol = textureLod(spriteTex, shapeUV * 0.5 + 0.5, 0.0) * shapeColor;
		return;
	}

	// Dot: fades out toward its rim. Strip: fades out toward its long edges only, so ends stay square
	float d = shapeKind == 0 ? r : abs(shapeUV.y);
	float alpha = 1.0 - smoothstep(1.0 - EDGE_SOFTNESS, 1.0, d);
	outCol = vec4(shapeColor.rgb, shapeColor.a * alpha);
}
