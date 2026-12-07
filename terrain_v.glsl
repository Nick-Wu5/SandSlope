#version 330 core

layout(location = 0) in vec2 pos;		// Position in clip space
layout(location = 1) in vec2 uv;		// Screen texture coordinate (0..1 across the projector frame)

smooth out vec3 kinUVW;		// Kinect uv in homogeneous form; the fragment shader divides by z
smooth out vec2 screenUV;	// Screen uv, for calibration overlays

uniform mat3 xform;			// Homography: screen uv -> Kinect uv (projector/Kinect calibration)

void main() {
	gl_Position = vec4(pos, 0.0, 1.0);

	// Interpolate the homogeneous coordinate and divide per fragment: dividing here would
	// interpolate the projective mapping linearly and bend straight lines across the diagonal
	kinUVW = xform * vec3(uv, 1.0);
	screenUV = uv;
}