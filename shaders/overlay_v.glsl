#version 330 core

layout(location = 0) in vec2 pos;		// Screen uv (0..1 across the projector frame)
layout(location = 1) in vec2 local;		// -1..1 across the shape (x along, y across)
layout(location = 2) in vec4 color;		// Straight (non-premultiplied) RGBA
layout(location = 3) in float kind;		// 0 = dot, 1 = soft strip, 2 = sprite, 3 = ring, 4 = run strip
layout(location = 4) in vec2 param;		// Run strip: (fill alpha, half-width in mm); unused by the other kinds

smooth out vec2 shapeUV;
smooth out vec4 shapeColor;
flat out int shapeKind;
flat out vec2 shapeParam;

void main() {
	gl_Position = vec4(pos * 2.0 - 1.0, 0.0, 1.0);	// Screen uv -> clip space
	shapeUV = local;
	shapeColor = color;
	shapeKind = int(kind + 0.5);
	shapeParam = param;
}
