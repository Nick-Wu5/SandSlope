#version 330 core

smooth in vec2 shapeUV;		// -1..1 across the shape (x along, y across)
smooth in vec4 shapeColor;
flat in int shapeKind;		// 0 = dot, 1 = soft strip, 2 = sprite, 3 = ring, 4 = run strip
flat in vec2 shapeParam;	// Run strip: (fill alpha, half-width in mm)

uniform sampler2D spriteTex;	// Sprite image (1x1 white by default)

out vec4 outCol;

const float EDGE_SOFTNESS = 0.3;	// Outer fraction of a dot's radius / a strip's half-width that fades out
const float RING_WIDTH_PX = 3.0;	// Ring line width in projector pixels, drawn just inside the radius
// Run strip edge line, in mm in from the strip's outer edge: it rises from the fill over the outermost
// RUN_EDGE_SOFT_MM (softening the very outside), is full strength out to RUN_EDGE_FULL_MM, and fades back to the
// fill by RUN_EDGE_FADE_MM. About 2-3 mm of line: visible under the projector, but soft enough not to show small
// misalignment. In mm rather than as a share of the width, so the line stays this thin on any strip width
// (these are the handoff's 0.70 / 0.85 / 0.92 of |u| on a 25 mm strip).
const float RUN_EDGE_SOFT_MM = 1.0;
const float RUN_EDGE_FULL_MM = 1.875;
const float RUN_EDGE_FADE_MM = 3.75;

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
	if (shapeKind == 4) {
		// Run strip: shapeUV.y = u, -1..1 across, 0 on the center line. Colored edge lines over a faint fill
		float inMm = (1.0 - abs(shapeUV.y)) * shapeParam.y;		// Distance in from the nearer outer edge, mm
		float edge = smoothstep(0.0, RUN_EDGE_SOFT_MM, inMm)		// Rises in from the very outside...
				   * (1.0 - smoothstep(RUN_EDGE_FULL_MM, RUN_EDGE_FADE_MM, inMm));	// ...and gives way to the fill
		outCol = vec4(shapeColor.rgb, mix(shapeParam.x, shapeColor.a, edge));	// Fill alpha .. edge alpha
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
