#version 330 core

smooth in vec2 fragUV;	// Interpolated texture coordinate

uniform sampler2D tex;		// Color texture (viewmode 0) or height map in mm (viewmode 1)
uniform int viewmode;		// 0 = color camera, 1 = height map
uniform vec2 heightRange;	// Heights (mm) mapped to black .. white

out vec3 outCol;	// Final pixel color

void main() {
	if (viewmode == 0) {
		outCol = texture(tex, fragUV).rgb;
	} else {
		float h = texture(tex, fragUV).r;
		if (isnan(h))
			outCol = vec3(0.5, 0.0, 0.0);	// No reading: dark red so holes stand out
		else
			outCol = vec3(clamp((h - heightRange.x) / (heightRange.y - heightRange.x), 0.0, 1.0));
	}
}
