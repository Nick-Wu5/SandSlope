#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <iostream>
#include <memory>
#include <vector>
#include "util.hpp"
#include "kinect.hpp"
#include "terrain.hpp"
#include "calibration.hpp"

using namespace std;
using namespace glm;

// Global state
GLuint terrainShader;			// Terrain shader program (terrain_v/f.glsl)
GLuint uniXform;		        // Matrix location in terrain shader
GLuint uniViewmode;		        // Viewmode location in terrain shader
GLuint uniHeightRange;	        // Height display range location in terrain shader
GLuint uniContourSpacing;	    // Contour spacing location in terrain shader
GLuint uniShowContours;			// Contour on/off flag location in terrain shader
GLuint uniCalibrating;			// Calibration mode flag location in terrain shader
GLuint uniSelection;			// Selected calibration corner location in terrain shader
GLuint terrainVao;				// Terrain quad vertex array object
GLuint terrainVbuf;				// Terrain quad vertex buffer
GLsizei terrainVcount;			// Terrain quad vertex count

// Texture data
GLuint colorTex;			    		// OpenGL texture holding color data
GLuint heightTex;			    		// OpenGL texture holding the terrain height map (mm, float)
const GLint texWidth = KINECT_WIDTH;	// Kinect image dimensions
const GLint texHeight = KINECT_HEIGHT;
vector<GLubyte> colorData;	    		// Color data from kinect
vector<uint16_t> rawDepth;	    		// Latest raw depth frame from kinect (mm)
Terrain terrain(KINECT_WIDTH, KINECT_HEIGHT);	// Sand height map built from rawDepth
int viewmode;				    		// 0 = show color, 1 = show height map
float contourSpacing = 10.0f;			// Height between contour lines (mm); adjust live with - / =
const float CONTOUR_SPACING_MIN = 4.0f, CONTOUR_SPACING_MAX = 50.0f, CONTOUR_SPACING_STEP = 2.0f;
bool showContours = true;				// Draw contour lines on the height map; toggle with L
bool showRawHeights = false;			// Debug: render the unfiltered height map instead of the stable one; toggle with D

// Kinect (libfreenect) state
unique_ptr<Freenect::Freenect> freenect;	// libfreenect context + event thread (owns the device)
KinectDevice *kinect = nullptr;				// Opened Kinect device

// Display configurations
const int winWidth = 1024, winHeight = 768;	// Windowed fallback when no projector is connected

// Projector <-> Kinect calibration (see README for the procedure)
const char *CALIBRATION_PATH = "calibration.txt";	// Relative to the working directory (project root)
Calibration calib;
bool calibrating = false;		// Calibration mode: color view, overlays, corner editing keys
int calibSelection = Calibration::TL;	// 0..3 = corner (BL, BR, TR, TL)
int viewmodeBeforeCalib = 1;	// Restored when leaving calibration mode
const float CORNER_STEP = 0.002f;	// Corner nudge per arrow press (screen uv, ~2-3 projector px)
const float COARSE_MULT = 10.0f;	// Shift + arrow multiplier

// Calibration shows a frozen camera snapshot: projecting the live camera image would let the camera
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
void updateTerrainRegion();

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
	// Initialize global state
	terrainShader = 0;
	uniXform = 0;
	uniViewmode = 0;
	uniHeightRange = 0;
	uniContourSpacing = 0;
	uniShowContours = 0;
	terrainVao = 0;
	terrainVbuf = 0;
	terrainVcount = 0;
	colorTex = 0;
	heightTex = 0;
	viewmode = 1;	// Draw height map

	// Saved projector/Kinect alignment, or the default (full Kinect image, shown upright; v is flipped because Kinect row 0 lands at texture v = 0)
	if (calib.load(CALIBRATION_PATH))
		cerr << "Loaded " << CALIBRATION_PATH << endl;
	else
		cerr << "No " << CALIBRATION_PATH << ", using default calibration (press C to calibrate)" << endl;
	calib.print();
	updateTerrainRegion();
}

void initOpenGL() {
	// Set clear color
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);

	// Compile and link the terrain shader program
	vector<GLuint> shaders;
	shaders.push_back(compileShader(GL_VERTEX_SHADER, "terrain_v.glsl"));
	shaders.push_back(compileShader(GL_FRAGMENT_SHADER, "terrain_f.glsl"));
	terrainShader = linkProgram(shaders);

	// Release shader sources
	for (auto s = shaders.begin(); s != shaders.end(); ++s)
		glDeleteShader(*s);
	shaders.clear();

	// Locate uniforms
	uniXform = glGetUniformLocation(terrainShader, "xform");
	uniViewmode = glGetUniformLocation(terrainShader, "viewmode");
	uniHeightRange = glGetUniformLocation(terrainShader, "heightRange");
	uniContourSpacing = glGetUniformLocation(terrainShader, "contourSpacing");
	uniShowContours = glGetUniformLocation(terrainShader, "showContours");
	uniCalibrating = glGetUniformLocation(terrainShader, "calibrating");
	uniSelection = glGetUniformLocation(terrainShader, "selection");

	// Bind texture image unit
	glUseProgram(terrainShader);
	GLuint texLoc = glGetUniformLocation(terrainShader, "tex");
	glUniform1i(texLoc, 0);
	glUseProgram(0);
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
	colorData = vector<GLubyte>(texWidth * texHeight * 4, 255);
	rawDepth = vector<uint16_t>(texWidth * texHeight, 0);

	// Color texture
	glGenTextures(1, &colorTex);
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, texWidth, texHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
	// Filtering: linear, so the warped camera image (~3x enlarged on the projector, see sampleHeight in terrain_f.glsl) isn't blocky (no NaNs here, unlike the height map)
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
	// Unbinding
	glBindTexture(GL_TEXTURE_2D, 0);

	// Height map texture: one 32-bit float per pixel, millimeters above the sandbox floor
	// (starts as all NaN = "no reading" until the first depth frame arrives)
	glGenTextures(1, &heightTex);
	glBindTexture(GL_TEXTURE_2D, heightTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_R32F, texWidth, texHeight, 0, GL_RED, GL_FLOAT, terrain.heights().data());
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
	if (calibrating && snapState != SNAP_FROZEN) {
		// Taking a snapshot: project nothing (the frame was already cleared to black) and throw away
		// camera frames that may still show the projection, then freeze the first clean one
		if (glfwGetTime() - snapStart < SNAP_BLANK_SEC) {
			if (kinect) kinect->getColor(colorData);
			return;
		}
		if (!kinectGetColor()) return;	// Wait for the first frame after blanking
		snapState = SNAP_FROZEN;
		cerr << "Calibration snapshot taken (F = retake)" << endl;
	} else if (!calibrating && viewmode == 0) {
		kinectGetColor();	// Live camera view outside calibration
	}

	// Get ready to draw
	glUseProgram(terrainShader);
	glBindVertexArray(terrainVao);

	// Activate texture
	glActiveTexture(GL_TEXTURE0 + 0);
	glBindTexture(GL_TEXTURE_2D, viewmode == 0 ? colorTex : heightTex);

	// Send uniforms to the terrain shader
	mat3 xform = calib.homography();	// Screen uv -> Kinect uv
	glUniformMatrix3fv(uniXform, 1, GL_FALSE, value_ptr(xform));
	glUniform1i(uniCalibrating, calibrating ? 1 : 0);
	glUniform1i(uniSelection, calibSelection);
	glUniform1i(uniViewmode, viewmode);
	glUniform2f(uniHeightRange, TERRAIN_BASE_MM - TERRAIN_DIG_DEPTH_MM, TERRAIN_MAX_HEIGHT_MM);	// Deepest dig .. tallest pile (base sand lands mid-ramp)
	glUniform1f(uniContourSpacing, contourSpacing);
	glUniform1i(uniShowContours, showContours ? 1 : 0);

	// Draw the textured quad
	glDrawArrays(GL_TRIANGLES, 0, terrainVcount);

	// Revert context state
	glBindTexture(GL_TEXTURE_2D, 0);
	glBindVertexArray(0);
	glUseProgram(0);
}

bool kinectGetColor() {
	// Upload the latest color frame, if the Kinect delivered a new one; returns whether it did
	if (!kinect || !kinect->getColor(colorData)) return false;
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, texWidth, texHeight, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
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
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, texWidth, texHeight, GL_RED, GL_FLOAT, heights.data());
	glBindTexture(GL_TEXTURE_2D, 0);
}

void updateTerrainRegion() {
	// Only Kinect pixels inside the projected area count toward the terrain's activity and version.
	// A pixel is inside if the inverse homography (Kinect uv -> screen uv) lands it within the screen (0..1).
	mat3 kinectToScreen = inverse(calib.homography());
	vector<uint8_t> region(texWidth * texHeight);
	int inside = 0;
	for (int y = 0; y < texHeight; y++) {
		for (int x = 0; x < texWidth; x++) {
			vec3 p = kinectToScreen * vec3((x + 0.5f) / texWidth, (y + 0.5f) / texHeight, 1.0f);	// Pixel center
			vec2 screenUV = vec2(p) / p.z;
			bool in = p.z > 0.0f	// z <= 0: beyond the quad's horizon, never on screen
				&& all(greaterThanEqual(screenUV, vec2(0.0f))) && all(lessThanEqual(screenUV, vec2(1.0f)));
			region[y * texWidth + x] = in ? 1 : 0;
			inside += in ? 1 : 0;
		}
	}
	terrain.setRegion(region);
	cerr << "Terrain counting region: " << inside << " Kinect pixels ("
		 << 100.0 * inside / (texWidth * texHeight) << "% of the image)" << endl;
}

void cleanup() {
	// Release all resources
	if (terrainShader) { glDeleteProgram(terrainShader); terrainShader = 0; }
	uniXform = 0;
	if (terrainVao) { glDeleteVertexArrays(1, &terrainVao); terrainVao = 0; }
	if (terrainVbuf) { glDeleteBuffers(1, &terrainVbuf); terrainVbuf = 0; }
	terrainVcount = 0;
	if (colorTex) { glDeleteTextures(1, &colorTex); colorTex = 0; }
	if (heightTex) { glDeleteTextures(1, &heightTex); heightTex = 0; }
	colorData.clear();
	rawDepth.clear();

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
			viewmode = viewmodeBeforeCalib;
			snapState = SNAP_NONE;
			updateTerrainRegion();	// The projected area may have moved
			cerr << "Calibration mode off (press S in calibration mode to save)" << endl;
		}
		break;
	case GLFW_KEY_ESCAPE:
		glfwSetWindowShouldClose(window, GLFW_TRUE);
		break;
	case GLFW_KEY_SPACE:
		viewmode = !viewmode;	// Toggle color / height map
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
	}
}

