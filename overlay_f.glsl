#version 330 core

smooth in vec2 shapeUV;		// -1..1 across the shape (x along, y across)
smooth in vec4 shapeColor;
flat in int shapeKind;		// 0 = dot, 1 = soft strip, 2 = sprite

uniform sampler2D spriteTex;	// Sprite image (1x1 white by default)

out vec4 outCol;

const float EDGE_SOFTNESS = 0.3;	// Outer fraction of a dot's radius / a strip's half-width that fades out

void main() {
	if (shapeKind == 2) {
		// Sprite: the image tinted by the color. textureLod, since sprites have no mipmaps
		outCol = textureLod(spriteTex, shapeUV * 0.5 + 0.5, 0.0) * shapeColor;
		return;
	}

	// Dot: fades out toward its rim. Strip: fades out toward its long edges only, so ends stay square
	float d = shapeKind == 0 ? length(shapeUV) : abs(shapeUV.y);
	float alpha = 1.0 - smoothstep(1.0 - EDGE_SOFTNESS, 1.0, d);
	outCol = vec4(shapeColor.rgb, shapeColor.a * alpha);
}
