#version 330 core

smooth in vec3 kinUVW;	// Kinect uv, homogeneous (divide by z)
smooth in vec2 screenUV;	// Screen uv (0..1 across the projector frame)

uniform sampler2D tex;		// Color texture (viewmode 0) or height map in mm (viewmode 1)
uniform int viewmode;		// 0 = color camera, 1 = height map
uniform vec2 heightRange;	// Heights (mm) mapped to the bottom .. top of the color ramp
uniform float contourSpacing;	// Height between contour lines (mm)
uniform int showContours;	// 1 = draw contour lines, 0 = elevation colors only
uniform int calibrating;	// 1 = calibration mode (draw overlays)
uniform int selection;		// Selected calibration corner: 0..3 = BL, BR, TR, TL

out vec3 outCol;	// Final pixel color

// Elevation color ramp: stops in normalized height t (0 = deepest dig, 1 = tallest pile).
// With heightRange = (base - 76mm, base + 76mm), untouched base sand lands at t = 0.5.
// Stops must be strictly increasing. To add a stop, add an entry to both arrays and bump N_STOPS.
const int N_STOPS = 6;
const float STOPS[N_STOPS] = float[N_STOPS](
	0.00,	// deepest dig      (base - 76mm)
	0.35,	// dug rock         (base - 23mm)
	0.47,	// valley floor     (base -  5mm)
	0.55,	// valley + snow    (base +  8mm)
	0.80,	// snow line        (base + 46mm)
	1.00	// peak             (base + 76mm)
);
const vec3 COLORS[N_STOPS] = vec3[N_STOPS](
	vec3(0.22, 0.36, 0.50),	// deep teal slate
	vec3(0.38, 0.54, 0.66),	// turquoise-grey rock
	vec3(0.22, 0.50, 0.50),	// teal spruce
	vec3(0.44, 0.70, 0.78),	// turquoise sage: valley mixed with snow
	vec3(0.64, 0.88, 0.96),	// bright turquoise snow
	vec3(0.82, 0.97, 1.00)	// icy aqua peak
);

// Contour lines
const int   MAJOR_EVERY    = 5;		// Every Nth contour is a major (thicker, darker) line
const float MINOR_WIDTH_PX = 1.0;	// Line widths in screen pixels
const float MAJOR_WIDTH_PX = 2.0;
const float MINOR_DARKEN   = 0.55;	// Line color = ramp color * this
const float MAJOR_DARKEN   = 0.30;

// Bilinear height sample that ignores NaN texels.
// GL_LINEAR can't be used: one NaN texel would poison all 4-texel blends around it.
// Nearest sampling would make each Kinect pixel a flat ~3x3 screen block, so contours would staircase.
// (1400x1050 projector over the ~460x350 region of the 640x480 Kinect image the sandbox fills;
//  the exact ratio depends on calibration.txt.)
// Returns NaN only if all 4 surrounding texels have no reading.
float sampleHeight(vec2 uv) {
	ivec2 texSize = textureSize(tex, 0);
	vec2 texelPos = uv * vec2(texSize) - 0.5;	// Texel space, with texel centers at integers
	ivec2 lowerLeftIdx = ivec2(floor(texelPos));
	vec2 cellOffset = fract(texelPos);		// Position between the 4 surrounding texel centers

	float weightedSum = 0.0, weightSum = 0.0;
	for (int dy = 0; dy <= 1; ++dy) {
		for (int dx = 0; dx <= 1; ++dx) {
			ivec2 texelIdx = clamp(lowerLeftIdx + ivec2(dx, dy), ivec2(0), texSize - 1);	// texelFetch out of bounds is undefined
			float heightMM = texelFetch(tex, texelIdx, 0).r;
			float weight = (dx == 1 ? cellOffset.x : 1.0 - cellOffset.x)
			             * (dy == 1 ? cellOffset.y : 1.0 - cellOffset.y);	// Bilinear weight
			if (!isnan(heightMM)) { weightedSum += weight * heightMM; weightSum += weight; }
		}
	}
	return weightSum > 0.0 ? weightedSum / weightSum : uintBitsToFloat(0x7fc00000u);	// Quiet NaN: no valid neighbors
}

// Anti-aliased line coverage (0..1) for lines at every integer value of f.
// d = distance to the nearest integer in "f units"; dividing by fw (change in f per pixel)
// converts it to pixels, so lines stay the same width on gentle and steep slopes.
float lineCoverage(float f, float fw, float widthPx) {
	float d = abs(fract(f - 0.5) - 0.5);
	return 1.0 - clamp(d / fw - (widthPx - 1.0) * 0.5, 0.0, 1.0);
}

// Piecewise lerp across the stops: find the segment containing t, then blend its two colors.
vec3 elevationColor(float t) {
	t = clamp(t, 0.0, 1.0);		// Required: keeps t inside some segment, so the loop always returns and mix never extrapolates
	for (int k = 0; k < N_STOPS - 1; ++k) {
		if (t <= STOPS[k + 1]) {	// First segment whose top is at or above t
			float u = (t - STOPS[k]) / (STOPS[k + 1] - STOPS[k]);	// Inverse lerp within segment k, already 0..1
			return mix(COLORS[k], COLORS[k + 1], u);
		}
	}
	return COLORS[N_STOPS - 1];	// Unreachable once t is clamped, but every path should return a value
}

// Color for one height sample: elevation ramp plus contour lines
vec3 heightColor(float h, float f, float fw, float fM, float fwM) {
	if (isnan(h))
		return vec3(0.349, 0.302, 0.243);	// No reading: muted sand brown

	// Check isnan before any clamp: clamp(NaN) is undefined in GLSL
	float t = (h - heightRange.x) / (heightRange.y - heightRange.x);	// Inverse lerp: mm -> 0..1
	vec3 col = elevationColor(t);

	// Skip lines where the derivative is unusable (next to a hole, or perfectly flat)
	if (showContours == 1 && !isnan(fw) && fw > 1e-6) {
		float minor = lineCoverage(f, fw, MINOR_WIDTH_PX);
		float major = lineCoverage(fM, fwM, MAJOR_WIDTH_PX);
		col = mix(col, col * MINOR_DARKEN, minor);
		col = mix(col, col * MAJOR_DARKEN, major);
	}
	return col;
}

// Calibration overlay: marker on the selected screen corner
const vec3  OVERLAY_COLOR  = vec3(1.0, 0.0, 1.0);	// Magenta: stands out on sand and on the camera image
const float CORNER_MARK_UV = 0.05;					// Corner marker radius (screen uv)

vec3 calibrationOverlay(vec3 col) {
	// Selected corner (0..3 = BL, BR, TR, TL in screen uv)
	vec2 corner = vec2(selection == 1 || selection == 2 ? 1.0 : 0.0, selection >= 2 ? 1.0 : 0.0);
	if (distance(screenUV, corner) < CORNER_MARK_UV) col = mix(col, OVERLAY_COLOR, 0.7);
	return col;
}

void main() {
	// Projective divide per fragment: screen pixel -> Kinect texture uv
	vec2 uv = kinUVW.xy / kinUVW.z;

	// All derivatives are taken up front, before any branch on per-pixel data, because fwidth is
	// only well-defined when all neighboring fragments run it (uniform control flow)
	float h  = viewmode == 1 ? sampleHeight(uv) : 0.0;	// viewmode is uniform, so this branch is too
	float f  = h / contourSpacing;			// Contour count: lines where f is a whole number
	float fw = fwidth(f);					// Change in f per screen pixel
	float fM = f / float(MAJOR_EVERY);		// Same, for major lines
	float fwM = fwidth(fM);

	vec3 col = viewmode == 0 ? texture(tex, uv).rgb : heightColor(h, f, fw, fM, fwM);

	// Outside the Kinect image there is no data at all
	bool inKinect = all(greaterThanEqual(uv, vec2(0.0))) && all(lessThanEqual(uv, vec2(1.0)));
	if (!inKinect)
		col = vec3(0.0);

	if (calibrating == 1)
		col = calibrationOverlay(col);

	outCol = col;
}
