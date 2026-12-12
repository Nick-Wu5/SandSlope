#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <algorithm>
#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <vector>
#include "render/util.hpp"
#include "sensor/kinect.hpp"
#include "sensor/terrain.hpp"
#include "sensor/calibration.hpp"
#include "analysis/terrain_grid.hpp"
#include "analysis/grid_file.hpp"
#include "analysis/resort.hpp"
#include "render/overlay.hpp"
#include "render/skier_renderer.hpp"
#include "sim/skiers.hpp"

using namespace std;
using namespace glm;

// Global state
GLuint terrainShader;			// Terrain shader program (terrain_v/f.glsl)
GLuint uniXform;		        // Matrix location in terrain shader
GLuint uniViewmode;		        // Viewmode location in terrain shader
GLuint uniHeightRange;	        // Height display range location in terrain shader
GLuint uniContourSpacing;	    // Contour spacing location in terrain shader
GLuint uniShowContours;			// Contour on/off flag location in terrain shader
GLuint uniPlainColor;			// Plain-gray (no elevation colors) flag location in terrain shader
GLuint terrainVao;				// Terrain quad vertex array object
GLuint terrainVbuf;				// Terrain quad vertex buffer
GLsizei terrainVcount;			// Terrain quad vertex count

// Texture data
GLuint colorTex;			    		// OpenGL texture holding color data
GLuint heightTex;			    		// OpenGL texture holding the terrain height map (mm, float)
vector<GLubyte> colorData;	    		// Color data from kinect
vector<uint16_t> rawDepth;	    		// Latest raw depth frame from kinect (mm)
Terrain terrain(KINECT_WIDTH, KINECT_HEIGHT);	// Sand height map built from rawDepth
int viewmode = 1;			    		// 0 = show color, 1 = show height map
float contourSpacing = 10.0f;			// Height between contour lines (mm); adjust live with - / =
const float CONTOUR_SPACING_MIN = 4.0f, CONTOUR_SPACING_MAX = 50.0f, CONTOUR_SPACING_STEP = 2.0f;
bool showContours = true;				// Draw contour lines on the height map; toggle with L
bool showRawHeights = false;			// Debug: render the unfiltered height map instead of the stable one; toggle with D

// Terrain grid (screen-space heights), the resort analysis built from it, and the overlay pass drawn on top
TerrainGrid terrainGrid;
shared_ptr<const ResortAnalysis> resort;	// Latest analysis, replaced whole on each rebuild (null until the first)
// The cross-fade on each rebuild: the result before it, whose runs fade out while the new result's fade in, over
// kRunFadeSec from fadeStart. Holding the shared_ptr keeps the old result (and its runs) alive just for the fade;
// it's released once the fade is done.
shared_ptr<const ResortAnalysis> fadingOut;
double fadeStart = -1e9;	// glfwGetTime() of the last swap; long ago, so nothing fades before the first rebuild
Overlay overlay;
// Skiers (Phase 6): they move every frame, so they live here, outside the immutable resort result. Told about every
// rebuild (onResultSwap) and moved once a frame (updateSkiers), whatever the view, so they keep skiing while hidden.
SkierSystem skiers;
SkierRenderer skierRenderer;
double lastFrameTime = -1.0;			// glfwGetTime() of the previous frame, for the skiers' frame time (-1: none yet)
bool showSkierStats = false;			// Debug: log skier count, draw calls and frame rate once a second; toggle with K
bool showDebugMarkers = false;			// Debug: grid corner dots, ruler ticks and highest-cell dot; toggle with G
bool showResortView = false;			// Debug: the resort analysis on plain gray, a layer per phase; toggle with R
bool showDrainage = true;				// Resort view: the drainage tint under everything; toggle with Shift+R
bool showNearMiss = false;				// Resort view: ring the near-miss base (a camp that isn't a base); toggle with N
bool showRawRuns = true;				// Resort view: the raw cell paths under the smoothed runs (on by default); toggle with X

// What the overlay's one image layer holds, so the Resort view repaints it only when it would change: the result
// it was painted from, and whether the drainage tint was in it
shared_ptr<const ResortAnalysis> overlayImageFrom;
bool overlayImageDrainage = false;

// Resort view colors. Each base has one hue for its drainage tint, its camp disk and its center dot, so the three read
// as one family. Summits get a hue of their own, unlike either base and the gray background.
const vec3 BASE_RGB[2] = { vec3(0.15f, 0.55f, 1.0f), vec3(1.0f, 0.55f, 0.1f) };	// Base 1 blue, base 2 orange
const vec4 NEITHER_COLOR(0.5f, 0.5f, 0.5f, 0.25f);	// Drains to no base (to a camp that isn't one, or no camps)
const float DRAIN_ALPHA = 0.3f;		// Cells that drain to a base
const float REGION_ALPHA = 0.75f;	// Cells in a base's camp disk
const float BASE_DOT_MM = 9.0f, BASE_RIM_MM = 12.0f;
// Base camps in the normal view: a soft disk the camp's size, lighter than the Resort view's cell disk (REGION_ALPHA), so
// the height map's colors still show through it
const float BASE_DISK_ALPHA = 0.55f;
const vec3 SUMMIT_RGB(1.0f, 0.25f, 0.85f);	// Magenta
// Summit marker: a filled dot with a white rim (bigger than a base's), inside a ring of the same hue. The ring
// makes it a different shape from a base's dot, readable from a few feet away; the overlay's ring line is thin
// (3 px), so the dot carries the visibility and the ring the shape.
const float SUMMIT_DOT_MM = 11.0f, SUMMIT_RIM_MM = 14.0f, SUMMIT_RING_MM = 24.0f;
// Near-miss base (N, debug): a ring around the camp's disk and a small dot at its center, both black. Every bright hue
// is taken (bases, summits, runs), and black on the gray background reads as a dark outline, unlike anything else.
// A ring rather than a filled disk, so it never looks like a base.
const vec4 NEAR_MISS_COLOR(0.0f, 0.0f, 0.0f, 1.0f);
const float NEAR_MISS_DOT_MM = 6.0f;
// Raw runs (Phase 5 debug, X): plain thin lines through each run's cells, one color per summit, so you can tell
// which peak a run came from where runs cross. None of these is a base hue (blue, orange), the summit
// magenta or gray. At most 6 runs means at most 6 summits with runs; a 7th summit's color would repeat the 1st's.
const vec3 RUN_RGB[6] = { vec3(1.0f, 0.95f, 0.1f), vec3(0.25f, 1.0f, 0.3f), vec3(0.1f, 0.95f, 0.95f),
						  vec3(1.0f, 1.0f, 1.0f), vec3(1.0f, 0.2f, 0.2f), vec3(0.6f, 0.4f, 1.0f) };	// Yellow, green, cyan, white, red, violet
// Run strips (Phase 5 Step 8), by grade: green, a saturated blue, and charcoal for black (dark enough to read as
// black on lit sand, light enough not to vanish on shaded sand). Edge and fill opacity are kRunEdgeAlpha /
// kRunFillAlpha (params.hpp); the width is kRunStripWidthMm.
const vec3 GRADE_RGB[3] = { vec3(0.1f, 0.8f, 0.2f), vec3(0.1f, 0.35f, 1.0f), vec3(0.2f, 0.2f, 0.22f) };
// Raw runs under the smoothed ones (on by default; X hides them): thinner and half see-through in the same color, so you can see how
// far smoothing moved each run off its cells
const float RAW_RUN_LINE_MM = 2.0f;
const float RAW_RUN_ALPHA = 0.5f;

// Kinect (libfreenect) state
unique_ptr<Freenect::Freenect> freenect;	// libfreenect context + event thread (owns the device)
KinectDevice *kinect = nullptr;				// Opened Kinect device

// Display configurations
const int winWidth = 1024, winHeight = 768;	// Windowed fallback when no projector is connected

// Projector <-> Kinect calibration (see README for the procedure)
const char *CALIBRATION_PATH = PROJECT_DIR "calibration.txt";	// PROJECT_DIR is set by CMake (absolute path to the project root)
Calibration calib;
bool calibrating = false;		// Calibration mode: color view, overlays, corner editing keys
int calibSelection = Calibration::TL;	// 0..3 = corner (BL, BR, TR, TL)
int viewmodeBeforeCalib = 1;	// Restored when leaving calibration mode
const float CORNER_STEP = 0.002f;	// Corner nudge per arrow press (screen uv, ~2-3 projector px)
const float COARSE_MULT = 10.0f;	// Shift + arrow multiplier
const float CALIB_MARKER_RADIUS_MM = 35.0f;	// Ring on the selected corner (only a quarter of it is on screen)

// The camera view (calibration and Space) shows a frozen snapshot: projecting the live camera image would let the camera
// film its own projection (recursive video feedback). The snapshot is taken after projecting black
// for a moment, so the camera sees only the sand and its auto-exposure settles on it.
enum SnapState { SNAP_NONE, SNAP_BLANKING, SNAP_FROZEN };
SnapState snapState = SNAP_NONE;
double snapStart = 0.0;					// glfwGetTime() when blanking began
const double SNAP_BLANK_SEC = 1.0;		// Black time before the snapshot (projector latency + exposure settle)

// Initialization functions
void initState();
void initOpenGL();
void initQuad();
void initTextures();
void initKinect();

// Callback functions (these run whenever specific events occur)
void cleanup();
void framebufferSizeCallback(GLFWwindow* window, int width, int height);
void keyCallback(GLFWwindow *window, int key, int scancode, int action, int mods);

// Drawing
void render();
bool kinectGetColor();
void startSnapshot();
void updateTerrain();
void rebuildAnalysis();
void updateTerrainRegion();
void addDebugMarkers();
void addResortView();
void paintDrainageLayer(vector<u8vec4> &image);
void paintBaseCampLayer(vector<u8vec4> &image);
void addBaseCenterLayer();
void addSummitLayer();
float runFade();
void addBaseMarkers();
void addRunStrips();
void updateSkiers();
void addRawRunLayer();
void addNearMissLayer();
void logGridSize();
void logRebuild(const string &why, double totalMs);
void saveGrid();

int main() {
	if (!glfwInit()) {
		cerr << "GLFW not initialized" << endl;
		return -1;
	}

	// Setup OpenGL context
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
	glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);
	glfwWindowHint(GLFW_AUTO_ICONIFY, GLFW_FALSE);	// Clicking the laptop screen must not minimize the projector window

	// Projector = first monitor that isn't the primary (menu bar) display
	GLFWmonitor *projector = nullptr;
	int monitorCount = 0;
	GLFWmonitor **monitors = glfwGetMonitors(&monitorCount);
	for (int i = 0; i < monitorCount; i++)
		if (monitors[i] != glfwGetPrimaryMonitor()) { projector = monitors[i]; break; }

	GLFWwindow *window = nullptr;
	if (projector) {
		// Fullscreen at the projector's current mode, so every projector pixel is ours (no mode switch)
		const GLFWvidmode *mode = glfwGetVideoMode(projector);
		glfwWindowHint(GLFW_RED_BITS, mode->redBits);
		glfwWindowHint(GLFW_GREEN_BITS, mode->greenBits);
		glfwWindowHint(GLFW_BLUE_BITS, mode->blueBits);
		glfwWindowHint(GLFW_REFRESH_RATE, mode->refreshRate);
		window = glfwCreateWindow(mode->width, mode->height, "SandSlope", projector, nullptr);
		cerr << "Projector: " << glfwGetMonitorName(projector) << " " << mode->width << "x" << mode->height << endl;
	} else {
		cerr << "No projector found, running windowed" << endl;
		window = glfwCreateWindow(winWidth, winHeight, "SandSlope", nullptr, nullptr);
	}
	if (!window) {
		cerr << "Window wasn't created" << endl;
		glfwTerminate();
		return -1;
	}
	glfwMakeContextCurrent(window);
	glfwSwapInterval(1);	// Vsync: swap between projector refreshes, so frames never tear
	// Load OpenGL function pointers using Glad
	if (!gladLoadGL(glfwGetProcAddress)) {
		cerr << "Failed to load OpenGL via glad" << endl;
		glfwTerminate();
		return -1;
	}

	// Register callbacks
	glfwSetFramebufferSizeCallback(window, framebufferSizeCallback);
	glfwSetKeyCallback(window, keyCallback);

	// Set initial rendering target size (pixel dimensions; the callback only fires on later resizes)
	int fbW, fbH;
	glfwGetFramebufferSize(window, &fbW, &fbH);
	glViewport(0, 0, fbW, fbH);

	// Initialize state
	try {
		initState();
		initOpenGL();
		initQuad();
		initTextures();
		initKinect();
	} catch (const exception& e) {
		cerr << "Fatal error: " << e.what() << endl;
		cleanup();
		glfwTerminate();
		return -1;
	}

	// Render loop (the main loop)
	while (!glfwWindowShouldClose(window)) {
		glClear(GL_COLOR_BUFFER_BIT);	// Start each frame from a blank slate

		try {
			render();
		} catch (const exception& e) {
			cerr << "Fatal error: " << e.what() << endl;
			glfwSetWindowShouldClose(window, GLFW_TRUE);
		}

		{ // DEBUG-TEMP: report frames received per stream once per second
			static double last = glfwGetTime();
			if (kinect && glfwGetTime() - last >= 1.0) {
				last = glfwGetTime();
				cerr << "DEBUG video=" << kinect->videoFrameCount() << " depth=" << kinect->depthFrameCount() << endl;
			}
		}

		glfwSwapBuffers(window);	// Show the frame just drawn
		glfwPollEvents();			// Process window-system events (runs keyCallback on key presses)
	}

	cleanup();
	glfwTerminate();
	return 0;
}

void initState() {
	// Saved projector/Kinect alignment, or the default (full Kinect image, shown upright; v is flipped because Kinect row 0 lands at texture v = 0)
	if (calib.load(CALIBRATION_PATH))
		cerr << "Loaded " << CALIBRATION_PATH << endl;
	else
		cerr << "No " << CALIBRATION_PATH << ", using default calibration (press C to calibrate)" << endl;
	calib.print();
	updateTerrainRegion();
	logGridSize();
}

void initOpenGL() {
	// Set clear color
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);

	terrainShader = buildProgram(SHADER_DIR "terrain_v.glsl", SHADER_DIR "terrain_f.glsl");

	// Locate uniforms
	uniXform = glGetUniformLocation(terrainShader, "xform");
	uniViewmode = glGetUniformLocation(terrainShader, "viewmode");
	uniHeightRange = glGetUniformLocation(terrainShader, "heightRange");
	uniContourSpacing = glGetUniformLocation(terrainShader, "contourSpacing");
	uniShowContours = glGetUniformLocation(terrainShader, "showContours");
	uniPlainColor = glGetUniformLocation(terrainShader, "plainColor");

	// Bind texture image unit
	glUseProgram(terrainShader);
	GLuint texLoc = glGetUniformLocation(terrainShader, "tex");
	glUniform1i(texLoc, 0);
	glUseProgram(0);

	overlay.init();
	skierRenderer.init();
}

void initQuad() {
	// Create a textured quad
	struct vert {
		vert(vec2 p, vec2 u) : pos(p), uv(u) {}
		vec2 pos;	// Vertex position
		vec2 uv;	// Screen uv (0..1 across the projector frame); the shader maps it to Kinect uv
	};
	vector<vert> verts;
	verts.push_back(vert(vec2(-1.0f, -1.0f), vec2(0.0, 0.0)));
	verts.push_back(vert(vec2( 1.0f, -1.0f), vec2(1.0, 0.0)));
	verts.push_back(vert(vec2( 1.0f,  1.0f), vec2(1.0, 1.0)));
	verts.push_back(vert(vec2( 1.0f,  1.0f), vec2(1.0, 1.0)));
	verts.push_back(vert(vec2(-1.0f,  1.0f), vec2(0.0, 1.0)));
	verts.push_back(vert(vec2(-1.0f, -1.0f), vec2(0.0, 0.0)));
	terrainVcount = verts.size();

	// Create vertex array object
	glGenVertexArrays(1, &terrainVao);
	glBindVertexArray(terrainVao);

	// Create vertex buffer and copy vertices array into it
	glGenBuffers(1, &terrainVbuf);
	glBindBuffer(GL_ARRAY_BUFFER, terrainVbuf);
	glBufferData(GL_ARRAY_BUFFER, terrainVcount * sizeof(vert), verts.data(), GL_STATIC_DRAW);
	
	// Specify vertex attributes
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, sizeof(vert), 0);
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 2, GL_FLOAT, GL_FALSE, sizeof(vert), (GLvoid*)sizeof(vec2));

	glBindVertexArray(0);
	glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void initTextures() {
	// Create textures to hold kinect data
	colorData = vector<GLubyte>(KINECT_WIDTH * KINECT_HEIGHT * 4, 255);
	rawDepth = vector<uint16_t>(KINECT_WIDTH * KINECT_HEIGHT, 0);

	// Color texture
	glGenTextures(1, &colorTex);
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, KINECT_WIDTH, KINECT_HEIGHT, 0, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
	// Filtering: linear, so the warped camera image (~3x enlarged on the projector, see sampleHeight in terrain_f.glsl) isn't blocky (no NaNs here, unlike the height map)
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	// Unbinding
	glBindTexture(GL_TEXTURE_2D, 0);

	// Height map texture: one 32-bit float per pixel, millimeters above the sandbox floor
	// (starts as all NaN = "no reading" until the first depth frame arrives)
	glGenTextures(1, &heightTex);
	glBindTexture(GL_TEXTURE_2D, heightTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, KINECT_WIDTH, KINECT_HEIGHT, 0, GL_RED, GL_FLOAT, terrain.heights().data());
	// Filtering
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	// Unbinding
	glBindTexture(GL_TEXTURE_2D, 0);
}

void initKinect() {
	// Create the libfreenect context (also starts its USB event thread)
	freenect = make_unique<Freenect::Freenect>();

	// Count the Kinects connected to the computer
	int sensorCount = freenect->deviceCount();
	if (sensorCount <= 0) throw runtime_error("No connected Kinects!");

	// Try each Kinect until one opens successfully
	for (int i = 0; i < sensorCount; i++) {
		try {
			kinect = &freenect->createDevice<KinectDevice>(i);
			break;	// No need to check further Kinects
		} catch (const runtime_error&) {
			kinect = nullptr;
		}
	}

	// Fail if no Kinect was good
	if (kinect == nullptr) throw runtime_error("Could not connect to Kinect!");

	// Configure streams: 640x480 RGB color, 640x480 depth in mm aligned to the color image
	kinect->setVideoFormat(FREENECT_VIDEO_RGB, FREENECT_RESOLUTION_MEDIUM);
	kinect->setDepthFormat(FREENECT_DEPTH_REGISTERED, FREENECT_RESOLUTION_MEDIUM);

	// Start the streams (throws on failure)
	kinect->startVideo();
	kinect->startDepth();
}

void render() {
	// Terrain is always kept current (the simulation will need it in every view);
	// the color image is only fetched when it is being shown
	updateTerrain();
	// Skiers move every frame, before anything below can return early (the camera snapshot), so they never stall
	updateSkiers();

	// The Resort view overrides what the terrain pass draws, for this frame only: plain gray in the height view,
	// whatever Space selected. Nothing it overrides is changed (viewmode, showContours), so turning it off brings
	// the normal view back exactly. Not in calibration mode, which needs the camera image.
	const bool resortActive = showResortView && !calibrating;
	const int drawViewmode = resortActive ? 1 : viewmode;
	// Every camera view (calibration and Space) shows a frozen snapshot, never the live feed
	if (drawViewmode != 0) {
		snapState = SNAP_NONE;	// Not shown: the next camera view takes a fresh snapshot
	} else {
		if (snapState == SNAP_NONE) startSnapshot();
		if (snapState != SNAP_FROZEN) {
			// Taking a snapshot: project nothing (the frame was already cleared to black) and throw away
			// camera frames that may still show the projection, then freeze the first clean one
			if (glfwGetTime() - snapStart < SNAP_BLANK_SEC) {
				if (kinect) kinect->getColor(colorData);
				return;
			}
			if (!kinectGetColor()) return;	// Wait for the first frame after blanking
			snapState = SNAP_FROZEN;
			cerr << "Camera snapshot taken (F = retake)" << endl;
		}
	}

	// Get ready to draw
	glUseProgram(terrainShader);
	glBindVertexArray(terrainVao);

	// Activate texture
	glActiveTexture(GL_TEXTURE0 + 0);
	glBindTexture(GL_TEXTURE_2D, drawViewmode == 0 ? colorTex : heightTex);

	// Send uniforms to the terrain shader
	// Screen uv -> Kinect uv. The live camera view (Space) shows the whole Kinect frame, upright, rather than
	// the calibrated crop; calibration mode keeps the crop, since that is what the corners are lined up against
	const bool fullCameraView = drawViewmode == 0 && !calibrating;
	mat3 xform = fullCameraView ? Calibration().homography() : calib.homography();
	glUniformMatrix3fv(uniXform, 1, GL_FALSE, value_ptr(xform));
	glUniform1i(uniViewmode, drawViewmode);
	glUniform2f(uniHeightRange, TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM, TERRAIN_MAX_HEIGHT_MM);	// Deepest dig .. tallest pile (base sand lands mid-ramp)
	glUniform1f(uniContourSpacing, contourSpacing);
	glUniform1i(uniShowContours, showContours ? 1 : 0);
	glUniform1i(uniPlainColor, resortActive ? 1 : 0);	// Elevation colors would compete with the tints

	// Draw the textured quad
	glDrawArrays(GL_TRIANGLES, 0, terrainVcount);

	// Revert context state
	glBindTexture(GL_TEXTURE_2D, 0);
	glBindVertexArray(0);
	glUseProgram(0);

	// Overlay pass: shapes in screen uv, blended on top of the terrain
	overlay.clear();
	if (calibrating)	// Outline on the selected corner, so the camera image under it stays visible while lining up
		overlay.addRing(Calibration::SCREEN_CORNERS[calibSelection], CALIB_MARKER_RADIUS_MM, CALIB_MARKER_COLOR);
	// The runs show in the normal view (over the height map) and in the Resort view; not in calibration or the camera view
	const bool runsShown = resortActive || (!calibrating && viewmode != 0);
	if (resortActive) addResortView();
	else if (runsShown) {	// The normal view: the bases, then the runs coming down into them (then the skiers, below)
		addBaseMarkers();
		addRunStrips();
	}
	if (showDebugMarkers) addDebugMarkers();	// After the Resort view, so the grid markers stay on top
	overlay.draw();
	if (runsShown) skierRenderer.draw(skiers);	// Wherever the runs are, after them: on top of the strips
}

void updateSkiers() {
	// Real time since the last frame: skiers move by speed x elapsed time, so they ski at the same speed at any frame
	// rate. The first frame has nothing to measure from, so it moves nobody
	const double now = glfwGetTime();
	const float dt = lastFrameTime < 0.0 ? 0.0f : float(now - lastFrameTime);
	lastFrameTime = now;
	skiers.update(dt, runFade());	// The same fade as the run strips, so skiers fade exactly with their runs

	if (!showSkierStats) return;
	static double statsFrom = now;	// Start of the current one-second window
	static int frames = 0;
	frames++;
	if (now - statsFrom >= 1.0) {
		cerr << "Skiers: " << skiers.all().size() << " on the sand, " << skierRenderer.lastInstances() << " drawn in "
			 << skierRenderer.lastDrawCalls() << " draw call(s); " << frames / (now - statsFrom) << " fps" << endl;
		statsFrom = now;
		frames = 0;
	}
}

bool kinectGetColor() {
	// Upload the latest color frame, if the Kinect delivered a new one; returns whether it did
	if (!kinect || !kinect->getColor(colorData)) return false;
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, KINECT_WIDTH, KINECT_HEIGHT, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
	glBindTexture(GL_TEXTURE_2D, 0);
	return true;
}

void startSnapshot() {
	// render() blanks the projector, then freezes the next clean camera frame
	snapState = SNAP_BLANKING;
	snapStart = glfwGetTime();
}

void updateTerrain() {
	// Feed the latest depth frame to the stability filter, if the Kinect delivered a new one
	if (!kinect || !kinect->getDepth(rawDepth)) return;
	terrain.update(rawDepth, glfwGetTime());

	// Upload the stable height map for rendering (or the raw one, to compare against with D)
	const vector<float> &heights = showRawHeights ? terrain.rawHeights() : terrain.heights();
	glBindTexture(GL_TEXTURE_2D, heightTex);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, KINECT_WIDTH, KINECT_HEIGHT, GL_RED, GL_FLOAT, heights.data());
	glBindTexture(GL_TEXTURE_2D, 0);

	// Rebuild only once the sand has settled into a new shape (hands out, version changed), not every frame:
	// the analysis can only change when the sand does, and mid-dig shapes aren't worth analyzing
	if (terrain.version() != terrainGrid.builtVersion() && terrain.isCalm(glfwGetTime()))
		rebuildAnalysis();
}

void rebuildAnalysis() {
	// The one place the terrain grid and the resort analysis are rebuilt, always together, so the
	// analysis describes exactly the grid it was built from.
	// Why, for the log (read before the rebuild overwrites the grid's version)
	const string why = terrainGrid.empty() ? "first grid"
		: terrainGrid.builtVersion() < 0 ? "calibration changed"
		: "terrain version " + to_string(terrainGrid.builtVersion()) + " -> " + to_string(terrain.version()) + " (each step: "
		  + to_string(FILTER_VERSION_MIN_PIXELS) + "+ Kinect pixels moved " + to_string((int)FILTER_VERSION_MIN_CHANGE_MM) + "+ mm)";
	const auto start = chrono::steady_clock::now();
	terrainGrid.rebuild(terrain, calib.homography());
	terrain.clearPendingChanges();	// The grid now holds every committed change: count only what moves after it
	// The result on screen fades out: if a fade was still running, the one fading in becomes the old one and the
	// fade restarts, and anything older is dropped (this assignment releases it)
	fadingOut = resort;
	fadeStart = glfwGetTime();
	resort = buildResortAnalysis(terrainGrid, resort);	// New result swapped in whole; the old one goes to the hysteresis
	skiers.onResultSwap(resort);	// Same moment the strips' cross-fade starts: carry skiers over, or fade them with their runs
	logRebuild(why, chrono::duration<double, milli>(chrono::steady_clock::now() - start).count());
}

// The rebuild log: one block, a label column on the left and one fact per line, e.g.
//
//   ── Rebuild: terrain version 33 (81.4 ms) ──────────────────────────────────────────────
//   Why      terrain version 30 -> 33 (each step: 400+ Kinect pixels moved 5+ mm)
//   Grid     94.6 to 236.4 mm, mean 152.8 mm; highest cell (107, 47)
//   Bases    1 base
//              camp 1  (83, 436) mm, -22 mm vs base sand, relief 8 mm      4725 cm³ drains to it   near miss (N rings it): 29% of the best camp (a base needs 40%)
//              camp 2  (413, 473) mm, -9 mm vs base sand, relief 12 mm    16033 cm³ drains to it   base 1
//   Summits  2 (1.7 ms)
//              #1   at (508, 224) mm      +116 mm above base sand   relief 90 mm
//              not summits: 20 low relief, closest 49 mm at (272, 125), 48 mm at (2, 2), 47 mm at (650, 2)
//              merged: none
//   Runs     3 kept of 12 traced (31.1 ms); 4787 of 20480 cells reach no base (23.4%)
//              #1   6/6 starts reach a base
//                     slot 0  green 31 deg,  441 mm long (430 smoothed), fall line 83 mm, to base 1, climbs 0.8 mm
//
// The numbers to tune with:
//  - Bases: each camp's relief against kCampMaxReliefMm (a camp at the limit means the low ground is barely flat
//    enough); the near-miss base (a camp that isn't one), its percentage of the best camp's drainage against
//    kBaseOnRatio: lower kBaseOnRatio under it and that camp becomes a base too.
//  - Summits: relief is what kSummitMinReliefMm is compared against; the closest low-relief rejections are the
//    near misses (only 3, since most rejections are ~1 mm noise bumps); merged lists every candidate the merge
//    removed and how far it was from the summit that absorbed it (the nearest), against kSummitMergeRadiusMm.
//  - Runs: few starts reaching a base, or many cells reaching none, on a pile means kMaxRunSlopeDeg is too strict
//    for real sand (or kMaxClimbMm too tight for its noise); a fall line under 80 mm stopped on a local dip
//    before kLeadInMm; a run much longer than the straight line to its base wandered to avoid steepness.
void logRebuild(const string &why, double totalMs) {
	ostringstream out;		// Own stream, so the number formatting doesn't stick to cerr
	out << fixed << setprecision(0);
	const string indent = "           ";	// Under the label column
	auto label = [&](const char *name) { out << left << setw(9) << name << right; };
	auto mmOf = [](int idx) { return TerrainGrid::cellCenterMM(TerrainGrid::cellOf(idx)); };
	auto mmPoint = [](vec2 p) { ostringstream s; s << fixed << setprecision(0) << "(" << p.x << ", " << p.y << ")"; return s.str(); };
	auto rule = [](int n) { string r; for (int k = 0; k < n; k++) r += "─"; return r; };	// "─" is 3 bytes: no string(n, c)
	auto cellPoint = [](ivec2 c) { return "(" + to_string(c.x) + ", " + to_string(c.y) + ")"; };

	ostringstream head;
	head << fixed << setprecision(1) << "Rebuild: terrain version " << resort->version << " (" << totalMs << " ms) ";
	out << '\n' << rule(2) << ' ' << head.str() << rule(std::max(3, 85 - (int)head.str().size())) << '\n';

	label("Why");
	out << why << '\n';

	label("Grid");
	const ivec2 peak = terrainGrid.highestCell();
	out << setprecision(1) << terrainGrid.lowestMm() << " to " << terrainGrid.highestMm() << " mm, mean "
		<< terrainGrid.meanMm() << " mm; highest cell " << cellPoint(peak) << setprecision(0) << '\n';

	// Bases: both camps found, and whether each became a base
	const vector<int> &camps = resort->debug.camps;
	label("Bases");
	out << resort->bases.size() << (resort->bases.size() == 1 ? " base" : " bases");
	if (resort->summits.empty()) out << ": no summits, so no resort";
	else if (camps.empty()) out << ": no flat ground for a camp (relief over " << kCampMaxReliefMm << " mm everywhere)";
	out << '\n';
	const vector<float> &score = resort->debug.campScores;
	const float best = score.empty() ? 0.0f : *max_element(score.begin(), score.end());
	for (size_t k = 0; k < camps.size(); k++) {
		const CampStats &s = resort->debug.campStats[k];
		ostringstream where;
		where << fixed << setprecision(0) << mmPoint(mmOf(camps[k])) << " mm, " << showpos << s.meanMm - TERRAIN_BASE_MM
			  << noshowpos << " mm vs base sand, relief " << s.reliefMm << " mm";
		out << indent << "camp " << k + 1 << "  " << left << setw(50) << where.str() << right << setw(6) << score[k] << " cm³ drains to it";
		int baseNum = -1;
		for (size_t b = 0; b < resort->bases.size(); b++)
			if (resort->bases[b].centerIdx == camps[k]) baseNum = int(b);
		if (baseNum >= 0) out << "   base " << baseNum + 1;
		else out << "   near miss (N rings it): " << 100.0f * score[k] / best << "% of the best camp (a base needs "
				 << 100.0f * kBaseOnRatio << "%)";
		out << '\n';
	}

	// Summits, then what almost became one (log only; the Resort view draws final summits only)
	label("Summits");
	out << resort->summits.size() << setprecision(1) << " (" << resort->debug.summitsMs << " ms)" << setprecision(0) << '\n';
	for (size_t k = 0; k < resort->summits.size(); k++) {
		const Summit &s = resort->summits[k];
		ostringstream height;
		height << fixed << setprecision(0) << showpos << s.heightMm - TERRAIN_BASE_MM << " mm";
		out << indent << "#" << left << setw(3) << k + 1 << " at " << setw(16) << mmPoint(vec2(s.xMm, s.yMm)) + " mm"
			<< right << setw(7) << height.str() << " above base sand   relief " << s.reliefMm << " mm\n";
	}
	vector<SummitCandidate> near = resort->debug.summits.lowRelief;
	sort(near.begin(), near.end(), [](const SummitCandidate &a, const SummitCandidate &b) {
		return a.reliefMm != b.reliefMm ? a.reliefMm > b.reliefMm : a.idx < b.idx;	// Most relief first; fixed order on ties
	});
	out << indent << "not summits: " << near.size() << " low relief";
	for (size_t k = 0; k < std::min<size_t>(near.size(), 3); k++)
		out << (k == 0 ? ", closest " : ", ") << near[k].reliefMm << " mm at " << mmPoint(mmOf(near[k].idx));
	out << '\n' << indent << "merged: ";
	const auto &merged = resort->debug.summits.merged;
	if (merged.empty()) out << "none";
	for (size_t k = 0; k < merged.size(); k++) {
		size_t by = 0;	// The absorbing summit: the nearest one (always within the merge radius)
		for (size_t s = 1; s < resort->summits.size(); s++)
			if (distance(mmOf(merged[k].idx), mmOf(resort->summits[s].idx)) < distance(mmOf(merged[k].idx), mmOf(resort->summits[by].idx)))
				by = s;
		out << (k == 0 ? "" : "; ") << mmPoint(mmOf(merged[k].idx)) << " into #" << by + 1 << ", "
			<< distance(mmOf(merged[k].idx), mmOf(resort->summits[by].idx)) << " mm away";
	}
	out << '\n';

	// Runs: the totals, then each summit's starts and kept runs
	const auto &rawRuns = resort->debug.rawRuns;
	const auto &chosen = resort->debug.chosenRuns;
	const int unreached = countUnreached(resort->debug.runSearch);
	label("Runs");
	out << chosen.size() << " kept of " << rawRuns.size() << " traced" << setprecision(1) << " (" << resort->debug.runsMs
		<< " ms); " << unreached << " of " << GRID_W * GRID_H << " cells reach no base ("
		<< 100.0f * unreached / (GRID_W * GRID_H) << "%)" << setprecision(0);
	if (resort->bases.empty()) out << "; no bases, so no runs";
	out << '\n';
	int keptBefore = 0;		// Runs kept from taller summits: tells "cap reached" apart from "all overlapped"
	for (int si = 0; si < (int)resort->summits.size(); si++) {
		int reached = 0;
		for (const RawRun &r : rawRuns) reached += r.summitIdx == si;
		vector<int> mine;	// This summit's kept runs (indices into rawRuns), in slot order
		for (int k : chosen) if (rawRuns[k].summitIdx == si) mine.push_back(k);

		out << indent << "#" << left << setw(3) << si + 1 << right << " " << reached << "/" << kStartSlots
			<< " starts reach a base";
		if (mine.empty())
			out << "; none kept (" << (keptBefore >= kMaxRunsTotal ? "cap reached" : reached == 0 ? "no start reaches a base"
									  : "every run overlaps one already kept") << ")";
		out << '\n';
		for (int k : mine) {
			const RawRun &r = rawRuns[k];
			const size_t n = std::find(chosen.begin(), chosen.end(), k) - chosen.begin();	// Same place in all three lists
			const SmoothRun &sm = resort->debug.smoothRuns[n];
			const Run &run = resort->runs[n];
			static const char *GRADE_NAME[3] = { "green", "blue", "black" };
			out << indent << "       slot " << r.slot << "  " << left << setw(5) << GRADE_NAME[int(run.grade)] << right << " "
				<< setw(2) << steepnessDeg(run.steepness) << " deg, " << setw(4) << r.lengthMm() << " mm long ("
				<< sm.lengthMm() << " smoothed), fall line " << r.arcMm[r.leadInCells - 1] << " mm, to base " << r.baseId + 1
				<< ", climbs " << setprecision(1) << maxClimbMm(sm.zMm) << setprecision(0) << " mm";	// Must stay <= kMaxClimbMm
			if (sm.fellBack) out << "; smoothing climbed " << setprecision(1) << sm.smoothClimbMm << setprecision(0)
								 << " mm, so it's the raw path";
			out << '\n';
		}
		keptBefore += (int)mine.size();
	}
	cerr << out.str() << flush;
}

// ---- Resort view (R) ---------------------------------------------------------------------------
// The resort analysis on plain gray, one layer per phase. Two kinds of layer:
//  - per-cell layers (paint...Layer) color grid cells. They are painted, bottom first, into the overlay's one
//    image, which is repainted only when the result or the drainage toggle changes and is drawn every frame
//    as a single full-frame square;
//  - marker layers (add...Layer) add overlay shapes every frame, on top of the image, in call order.
// Adding a phase means adding its layer function and one call in addResortView. Only final results are drawn
// (chosen bases, later final summits and runs), never the candidates that lost.

void addResortView() {
	if (!resort) return;

	if (overlayImageFrom != resort || overlayImageDrainage != showDrainage) {
		vector<u8vec4> image(GRID_W * GRID_H, u8vec4(0));	// Fully transparent: the gray background shows through
		if (showDrainage) paintDrainageLayer(image);		// Phase 3, bottom: the backdrop
		paintBaseCampLayer(image);						// Phase 3, over the drainage
		overlay.setImage(image, GRID_W, GRID_H);
		overlayImageFrom = resort;	// Holding the result (not just its address) keeps a later one from passing for it
		overlayImageDrainage = showDrainage;
	}
	overlay.addImage();

	if (showRawRuns) addRawRunLayer();	// Phase 5 debug, under the smoothed runs
	addRunStrips();			// Phase 5, as in the normal view. First of the markers, so base and summit dots stay on top
	addBaseCenterLayer();	// Phase 3
	addSummitLayer();		// Phase 4
	if (showNearMiss) addNearMissLayer();	// Phase 3 debug, last so nothing hides it
}

// Drainage (Phase 3): every cell tinted by the base its sand drains to, gray if it drains to a camp that isn't a base
void paintDrainageLayer(vector<u8vec4> &image) {
	const vector<int> &camps = resort->debug.camps;
	vector<int> baseOfCamp(camps.size(), -1);		// Which base each camp became, if any
	for (size_t k = 0; k < camps.size(); k++)
		for (size_t b = 0; b < resort->bases.size(); b++)
			if (resort->bases[b].centerIdx == camps[k]) baseOfCamp[k] = int(b);
	for (int idx = 0; idx < GRID_W * GRID_H; idx++) {
		vec4 color = NEITHER_COLOR;
		const int camp = resort->debug.drainsTo.empty() ? -1 : resort->debug.drainsTo[idx];
		if (camp >= 0 && baseOfCamp[camp] >= 0) color = vec4(BASE_RGB[baseOfCamp[camp]], DRAIN_ALPHA);
		image[idx] = u8vec4(round(color * 255.0f));
	}
}

// Base camps (Phase 3): each camp's disk, in its base's hue, more opaque than the drainage
void paintBaseCampLayer(vector<u8vec4> &image) {
	for (int k = 0; k < (int)resort->bases.size(); k++)
		for (int idx : resort->bases[k].cells)
			image[idx] = u8vec4(round(vec4(BASE_RGB[k], REGION_ALPHA) * 255.0f));	// Replaces the drainage tint there
}

// Near-miss base (Phase 3, debug, N): the camp that was found but didn't become a base, because too little sand drains
// to it (see nearMissBase). A tuning aid for kBaseOnRatio, so it is off by default: the view otherwise shows final
// results only.
void addNearMissLayer() {
	const int camp = nearMissBase(*resort);
	if (camp < 0) return;
	const vec2 uv = Calibration::mmToUV(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(camp)));
	overlay.addRing(uv, 0.5f * kCampDiameterMm, NEAR_MISS_COLOR);
	overlay.addDot(uv, NEAR_MISS_DOT_MM, NEAR_MISS_COLOR);
}

// Base centers (Phase 3): a dot in the base's hue with a white rim, at the center of its camp
void addBaseCenterLayer() {
	for (int k = 0; k < (int)resort->bases.size(); k++) {
		const vec2 uv = Calibration::mmToUV(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(resort->bases[k].centerIdx)));
		overlay.addDot(uv, BASE_RIM_MM, vec4(1.0f));
		overlay.addDot(uv, BASE_DOT_MM, vec4(BASE_RGB[k], 1.0f));
	}
}

// Summits (Phase 4): a ring around a white-rimmed dot on each final summit. Only the summits themselves: the
// rejected and merged candidates stay in the result's debug lists (their counts are in the log), not on screen.
void addSummitLayer() {
	for (const Summit &s : resort->summits) {
		const ivec2 c = TerrainGrid::cellOf(s.idx);
		const vec2 uv = TerrainGrid::cellCenterUV(c.x, c.y);
		overlay.addRing(uv, SUMMIT_RING_MM, vec4(SUMMIT_RGB, 1.0f));
		overlay.addDot(uv, SUMMIT_RIM_MM, vec4(1.0f));
		overlay.addDot(uv, SUMMIT_DOT_MM, vec4(SUMMIT_RGB, 1.0f));
	}
}

// The runs' cross-fade after the last rebuild: 0 at the swap, rising to 1 over kRunFadeSec, 1 once it's done (and before
// the first rebuild). One clock for the strips and the skiers, so a skier fades exactly as its run's strip does.
float runFade() {
	return glm::clamp(float((glfwGetTime() - fadeStart) / kRunFadeSec), 0.0f, 1.0f);
}

// The bases in the normal view, over the height map: each camp as a soft disk in its base's hue, with the white-rimmed
// dot at its center, as in the Resort view. Drawn before the runs, so the runs come down into the camp over it.
// Cross-faded with the runs on a rebuild: a base that moved fades out while the new one fades in; one that stayed (the
// same center cell) is drawn once at full strength, so unchanged rebuilds don't blink.
void addBaseMarkers() {
	if (!resort) return;
	const float f = runFade();
	auto inResult = [](const Base &base, const ResortAnalysis *other) {
		if (other)
			for (const Base &o : other->bases)
				if (o.centerIdx == base.centerIdx) return true;
		return false;
	};
	auto draw = [](const Base &base, int k, float strength) {
		const vec2 uv = Calibration::mmToUV(TerrainGrid::cellCenterMM(TerrainGrid::cellOf(base.centerIdx)));
		overlay.addDot(uv, 0.5f * kCampDiameterMm, vec4(BASE_RGB[k], BASE_DISK_ALPHA * strength));
		overlay.addDot(uv, BASE_RIM_MM, vec4(1.0f, 1.0f, 1.0f, strength));
		overlay.addDot(uv, BASE_DOT_MM, vec4(BASE_RGB[k], strength));
	};
	if (fadingOut)	// Old bases first, under the new ones
		for (int k = 0; k < (int)fadingOut->bases.size(); k++)
			if (!inResult(fadingOut->bases[k], resort.get())) draw(fadingOut->bases[k], k, 1.0f - f);
	for (int k = 0; k < (int)resort->bases.size(); k++)
		draw(resort->bases[k], k, inResult(resort->bases[k], fadingOut.get()) ? 1.0f : f);
}

// Every finished run as a graded strip: greens first, then blues, then blacks, so where runs overlap the steepest
// sit on top. Shared by the normal view and the Resort view's run layer.
// For kRunFadeSec after a rebuild, the old result's runs fade out (alpha x (1 - f)) while the new ones fade in
// (alpha x f), f going 0 -> 1. A run that's in both results (sameRun: unchanged sand) is drawn once, at full
// strength: two copies at (1 - f) and f don't blend back to full, so it would visibly dim mid-fade.
void addRunStrips() {
	if (!resort) return;
	const float f = runFade();
	if (f >= 1.0f) fadingOut.reset();	// Fade done: let the old result go
	auto inResult = [](const Run &run, const ResortAnalysis *other) {
		if (other)
			for (const Run &o : other->runs)
				if (sameRun(run, o)) return true;
		return false;
	};
	auto draw = [](const Run &run, float strength) {
		vector<vec2> uv;
		for (const vec2 &p : run.pts) uv.push_back(Calibration::mmToUV(p));
		const vec3 rgb = GRADE_RGB[int(run.grade)];
		overlay.addRunStrip(uv, kRunStripWidthMm, vec4(rgb, kRunEdgeAlpha * strength), kRunFillAlpha * strength);
	};
	for (int g = 0; g < 3; g++) {
		if (fadingOut)	// Old runs first, under the new ones of the same grade; unchanged ones are drawn from the new result
			for (const Run &run : fadingOut->runs)
				if (int(run.grade) == g && !inResult(run, resort.get())) draw(run, 1.0f - f);
		for (const Run &run : resort->runs)
			if (int(run.grade) == g) draw(run, inResult(run, fadingOut.get()) ? 1.0f : f);
	}
}

// Raw runs (Phase 5 debug, on by default, X toggles): each chosen run's cell path, how the search itself sees the sand, drawn thin and half
// see-through under the smoothed run, to compare the two. One strip per step, a dot at each cell for the 45-degree turns.
void addRawRunLayer() {
	for (int k : resort->debug.chosenRuns) {
		const RawRun &r = resort->debug.rawRuns[k];
		const vec4 color(RUN_RGB[r.summitIdx % 6], RAW_RUN_ALPHA);
		auto uvOf = [](int idx) { const ivec2 c = TerrainGrid::cellOf(idx); return TerrainGrid::cellCenterUV(c.x, c.y); };
		for (size_t i = 0; i < r.cells.size(); i++) {
			overlay.addDot(uvOf(r.cells[i]), 0.5f * RAW_RUN_LINE_MM, color);
			if (i > 0) overlay.addStrip(uvOf(r.cells[i - 1]), uvOf(r.cells[i]), RAW_RUN_LINE_MM, color);
		}
	}
}

// Save the grid the current resort analysis was built from, to replay in resort_test (any command that takes a
// terrain name takes the file's path). The grid, not the live sand: it's what the on-screen result and the last
// log lines describe. Each save gets a new file, named by time so saves from different runs never collide.
void saveGrid() {
	if (terrainGrid.empty()) { cerr << "No terrain grid yet (it's built on the first calm rebuild)" << endl; return; }
	const string dir = PROJECT_DIR "tests/grids/";	// Ignored by git: saves are scratch
	error_code ec;
	filesystem::create_directories(dir, ec);	// Fine if it already exists; a real failure shows up as the save failing

	char stamp[32];
	const time_t now = time(nullptr);
	strftime(stamp, sizeof stamp, "%Y%m%d-%H%M%S", localtime(&now));
	const string path = dir + "grid_" + stamp + "_v" + to_string(terrainGrid.builtVersion()) + ".txt";
	if (saveGridHeights(path, terrainGrid.heights(), terrainGrid.builtVersion()))
		cerr << "Saved terrain grid (version " << terrainGrid.builtVersion() << ") to " << path
			 << "\n  replay: ./build/resort_test choose " << path << endl;
	else
		cerr << "Could not save the terrain grid to " << path << endl;
}

void logGridSize() {
	cerr << "Terrain grid " << GRID_W << "x" << GRID_H << ", cell " << CELL_W_MM << " x " << CELL_H_MM
		 << " mm (10 cells = " << 10 * CELL_W_MM << " x " << 10 * CELL_H_MM << " mm)" << endl;
}

void addDebugMarkers() {
	// Checks for the Done-when of the terrain grid: compare these against the projected image and a ruler
	const vec4 PEAK_COLOR(1.0f, 0.45f, 0.0f, 0.9f);	// Orange
	const float CORNER_RADIUS_MM = 15.0f;			// Only a quarter of each corner dot is on screen
	const float TICK_RADIUS_MM = 3.0f;
	const float TICK_INSET_MM = 10.0f;				// Ticks sit this far in from the edge they measure along
	const float PEAK_RADIUS_MM = 8.0f;

	// Grid corners = corners of the projected image
	for (vec2 c : Calibration::SCREEN_CORNERS) overlay.addDot(c, CORNER_RADIUS_MM, CALIB_MARKER_COLOR);

	// Ruler ticks on every 10th cell boundary: tick k is k * 10 cells from the left / bottom edge
	vec2 inset = Calibration::mmToUV(vec2(TICK_INSET_MM));
	for (int i = 10; i < GRID_W; i += 10)
		overlay.addDot(vec2(float(i) / GRID_W, inset.y), TICK_RADIUS_MM, CALIB_MARKER_COLOR);
	for (int j = 10; j < GRID_H; j += 10)
		overlay.addDot(vec2(inset.x, float(j) / GRID_H), TICK_RADIUS_MM, CALIB_MARKER_COLOR);

	// Highest cell: should sit on top of the tallest sand peak (checks the grid's homography sampling)
	if (!terrainGrid.empty()) {
		ivec2 peak = terrainGrid.highestCell();
		overlay.addDot(TerrainGrid::cellCenterUV(peak.x, peak.y), PEAK_RADIUS_MM, PEAK_COLOR);
	}
}

void updateTerrainRegion() {
	// Only Kinect pixels inside the projected area count toward the terrain's activity and version
	terrain.setRegion(calib.kinectRegion(KINECT_WIDTH, KINECT_HEIGHT));
	int inside = terrain.regionPixels();
	cerr << "Terrain counting region: " << inside << " Kinect pixels ("
		 << 100.0 * inside / (KINECT_WIDTH * KINECT_HEIGHT) << "% of the image)" << endl;
}

void cleanup() {
	// Release all resources
	if (terrainShader) { glDeleteProgram(terrainShader); terrainShader = 0; }
	if (terrainVao) { glDeleteVertexArrays(1, &terrainVao); terrainVao = 0; }
	if (terrainVbuf) { glDeleteBuffers(1, &terrainVbuf); terrainVbuf = 0; }
	if (colorTex) { glDeleteTextures(1, &colorTex); colorTex = 0; }
	if (heightTex) { glDeleteTextures(1, &heightTex); heightTex = 0; }
	overlay.destroy();
	skierRenderer.destroy();

	// Shut down the Kinect
	if (kinect) {
		// Separate try blocks: a stream that never started throws, and must not skip the other
		try { kinect->stopVideo(); } catch (const runtime_error&) {}
		try { kinect->stopDepth(); } catch (const runtime_error&) {}
		kinect = nullptr;					// Owned (and deleted) by freenect
	}
	freenect.reset();	// Closes the device, joins the event thread, shuts down libfreenect
}

void framebufferSizeCallback(GLFWwindow* window, int width, int height) {
	glViewport(0, 0, width, height);
}

// Calibration-mode keys; returns true if the key was handled
bool calibrationKey(int key, int action, int mods) {
	bool isArrow = key == GLFW_KEY_LEFT || key == GLFW_KEY_RIGHT || key == GLFW_KEY_UP || key == GLFW_KEY_DOWN;
	if (action == GLFW_REPEAT && !isArrow) return false;	// Only arrows auto-repeat while held

	// 1..4 = corners in reading order (TL, TR, BR, BL)
	static const int CORNER_FOR_KEY[4] = { Calibration::TL, Calibration::TR, Calibration::BR, Calibration::BL };
	if (key >= GLFW_KEY_1 && key <= GLFW_KEY_4) { calibSelection = CORNER_FOR_KEY[key - GLFW_KEY_1]; return true; }

	if (isArrow) {
		// Move the projected picture at the selected corner in the arrow's screen direction
		float mult = (mods & GLFW_MOD_SHIFT) ? COARSE_MULT : 1.0f;
		vec2 dir(key == GLFW_KEY_RIGHT ? 1.0f : key == GLFW_KEY_LEFT ? -1.0f : 0.0f,
				 key == GLFW_KEY_UP    ? 1.0f : key == GLFW_KEY_DOWN ? -1.0f : 0.0f);
		calib.nudgeCorner(calibSelection, dir * CORNER_STEP * mult);
		calib.print();
		return true;
	}

	switch (key) {
	case GLFW_KEY_H: calib.flipHorizontal(); break;
	case GLFW_KEY_V: calib.flipVertical(); break;
	case GLFW_KEY_R: calib.rotate90(); break;
	case GLFW_KEY_BACKSPACE: calib.reset(); break;
	case GLFW_KEY_F: startSnapshot(); return true;	// Retake the frozen camera snapshot
	case GLFW_KEY_S:
		if (calib.save(CALIBRATION_PATH)) cerr << "Saved " << CALIBRATION_PATH << endl;
		else cerr << "Could not write " << CALIBRATION_PATH << endl;
		return true;
	default: return false;
	}
	calib.print();
	return true;
}

void keyCallback(GLFWwindow *window, int key, int scancode, int action, int mods) {
	if (action == GLFW_RELEASE) return;
	if (calibrating && calibrationKey(key, action, mods)) return;
	if (action != GLFW_PRESS) return;	// Ignore key repeat for everything else

	switch (key) {
	case GLFW_KEY_C:	// Toggle calibration mode (shows the camera image, which is easiest to line up)
		calibrating = !calibrating;
		if (calibrating) {
			viewmodeBeforeCalib = viewmode;
			viewmode = 0;
			startSnapshot();
			cerr << "Calibration mode: 1-4 corners, arrows (+Shift) nudge, "
					"H/V flip, R rotate, F retake snapshot, Backspace reset, S save, C exit" << endl;
			calib.print();
		} else {
			viewmode = viewmodeBeforeCalib;	// Back to the camera view keeps the snapshot; render() drops it otherwise
			updateTerrainRegion();	// The projected area may have moved
			terrainGrid.invalidate();	// New mapping, same terrain version: resample the grid once calm
			cerr << "Calibration mode off (press S in calibration mode to save)" << endl;
		}
		break;
	case GLFW_KEY_ESCAPE:
		glfwSetWindowShouldClose(window, GLFW_TRUE);
		break;
	case GLFW_KEY_SPACE:
		viewmode = !viewmode;	// Toggle camera snapshot / height map (render() takes the snapshot)
		break;
	case GLFW_KEY_F:	// Retake the camera snapshot (calibration mode handles F itself)
		if (viewmode == 0) startSnapshot();
		break;
	case GLFW_KEY_EQUAL:	// Wider contour spacing (fewer lines)
	case GLFW_KEY_MINUS:	// Tighter contour spacing (more lines)
		contourSpacing += (key == GLFW_KEY_EQUAL ? CONTOUR_SPACING_STEP : -CONTOUR_SPACING_STEP);
		contourSpacing = glm::clamp(contourSpacing, CONTOUR_SPACING_MIN, CONTOUR_SPACING_MAX);
		cerr << "Contour spacing: " << contourSpacing << " mm" << endl;
		break;
	case GLFW_KEY_L:	// Toggle contour lines
		showContours = !showContours;
		cerr << "Contour lines " << (showContours ? "on" : "off") << endl;
		break;
	case GLFW_KEY_D:	// Debug: compare raw and stable height maps
		showRawHeights = !showRawHeights;
		cerr << "Showing " << (showRawHeights ? "raw" : "stable") << " heights" << endl;
		break;
	case GLFW_KEY_R:	// Debug: Resort view; Shift+R: its drainage tint
		if (mods & GLFW_MOD_SHIFT) {
			showDrainage = !showDrainage;
			cerr << "Resort view: drainage tint " << (showDrainage ? "on" : "off") << endl;
		} else {
			showResortView = !showResortView;
			cerr << "Resort view " << (showResortView ? "on" : "off") << endl;
		}
		break;
	case GLFW_KEY_N:	// Debug: Resort view, ring the near-miss base
		showNearMiss = !showNearMiss;
		cerr << "Resort view: near-miss base " << (showNearMiss ? "on" : "off") << endl;
		break;
	case GLFW_KEY_K:	// Debug: log the skiers once a second (count, draw calls, frame rate)
		showSkierStats = !showSkierStats;
		cerr << "Skier stats " << (showSkierStats ? "on" : "off") << endl;
		break;
	case GLFW_KEY_X:	// Debug: Resort view, the raw runs under the smoothed ones
		showRawRuns = !showRawRuns;
		cerr << "Resort view: raw runs " << (showRawRuns ? "on" : "off") << endl;
		break;
	case GLFW_KEY_G:	// Debug: terrain grid markers (corners, ruler ticks, highest cell); Shift+G: save the grid
		if (mods & GLFW_MOD_SHIFT) { saveGrid(); break; }
		showDebugMarkers = !showDebugMarkers;
		cerr << "Debug markers " << (showDebugMarkers ? "on" : "off") << endl;
		if (showDebugMarkers) logGridSize();
		break;
	}
}

