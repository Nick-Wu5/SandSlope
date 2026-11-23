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

using namespace std;
using namespace glm;

// Global state
GLuint shader;			        // Shader program
GLuint uniXform;		        // Matrix location in shader
GLuint uniViewmode;		        // Viewmode location in shader
GLuint uniHeightRange;	        // Height display range location in shader
GLuint vao;				        // Vertex array object
GLuint vbuf;			        // Vertex buffer
GLsizei vcount;			        // Number of vertices

// Texture data
GLuint colorTex;			    		// OpenGL texture holding color data
GLuint heightTex;			    		// OpenGL texture holding the terrain height map (mm, float)
const GLint texWidth = KINECT_WIDTH;	// Kinect image dimensions
const GLint texHeight = KINECT_HEIGHT;
vector<GLubyte> colorData;	    		// Color data from kinect
vector<uint16_t> rawDepth;	    		// Latest raw depth frame from kinect (mm)
Terrain terrain(KINECT_WIDTH, KINECT_HEIGHT);	// Sand height map built from rawDepth
int viewmode;				    		// 0 = show color, 1 = show height map

// Kinect (libfreenect) state
unique_ptr<Freenect::Freenect> freenect;	// libfreenect context + event thread (owns the device)
KinectDevice *kinect = nullptr;				// Opened Kinect device

// Display configurations
const int winWidth = 1024, winHeight = 768;

// Sandbox bounds within the Kinect image, in texture coordinates [0, 1]
// (0/1 = use the full depth image; tune these to fit the projection to the sandbox)
float kpLeft = 0.0f, kpRight = 1.0f;
float kpBottom = 0.0f, kpTop = 1.0f;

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
void kinectGetColor();
void updateTerrain();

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

	GLFWwindow *window = glfwCreateWindow(winWidth, winHeight, "SandSlope", nullptr, nullptr);
	if (!window) {
		cerr << "Window wasn't created" << endl;
		glfwTerminate();
		return -1;
	}
	glfwMakeContextCurrent(window);
	glfwSetWindowAspectRatio(window, 16, 9);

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
	shader = 0;
	uniXform = 0;
	uniViewmode = 0;
	uniHeightRange = 0;
	vao = 0;
	vbuf = 0;
	vcount = 0;
	colorTex = 0;
	heightTex = 0;
	viewmode = 1;	// Draw height map
}

void initOpenGL() {
	// Set clear color
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);

	// Compile and link shader program
	vector<GLuint> shaders;
	shaders.push_back(compileShader(GL_VERTEX_SHADER, "sh_v.glsl"));
	shaders.push_back(compileShader(GL_FRAGMENT_SHADER, "sh_f.glsl"));
	shader = linkProgram(shaders);

	// Release shader sources
	for (auto s = shaders.begin(); s != shaders.end(); ++s)
		glDeleteShader(*s);
	shaders.clear();

	// Locate uniforms
	uniXform = glGetUniformLocation(shader, "xform");
	uniViewmode = glGetUniformLocation(shader, "viewmode");
	uniHeightRange = glGetUniformLocation(shader, "heightRange");

	// Bind texture image unit
	glUseProgram(shader);
	GLuint texLoc = glGetUniformLocation(shader, "tex");
	glUniform1i(texLoc, 0);
	glUseProgram(0);
}

void initQuad() {
	// Create a textured quad
	struct vert {
		vert(vec2 p, vec2 u) : pos(p), uv(u) {}
		vec2 pos;	// Vertex position
		vec2 uv;	// Texture coordinates
	};
	vector<vert> verts;
	verts.push_back(vert(vec2(-1.0f, -1.0f), vec2(0.0, 0.0)));
	verts.push_back(vert(vec2( 1.0f, -1.0f), vec2(1.0, 0.0)));
	verts.push_back(vert(vec2( 1.0f,  1.0f), vec2(1.0, 1.0)));
	verts.push_back(vert(vec2( 1.0f,  1.0f), vec2(1.0, 1.0)));
	verts.push_back(vert(vec2(-1.0f,  1.0f), vec2(0.0, 1.0)));
	verts.push_back(vert(vec2(-1.0f, -1.0f), vec2(0.0, 0.0)));
	vcount = verts.size();

	// Create vertex array object
	glGenVertexArrays(1, &vao);
	glBindVertexArray(vao);

	// Create vertex buffer and copy vertices array into it
	glGenBuffers(1, &vbuf);
	glBindBuffer(GL_ARRAY_BUFFER, vbuf);
	glBufferData(GL_ARRAY_BUFFER, vcount * sizeof(vert), verts.data(), GL_STATIC_DRAW);
	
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
	// Filtering
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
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
	if (viewmode == 0)
		kinectGetColor();

	// Get ready to draw
	glUseProgram(shader);
	glBindVertexArray(vao);

	// Activate texture
	glActiveTexture(GL_TEXTURE0 + 0);
	glBindTexture(GL_TEXTURE_2D, viewmode == 0 ? colorTex : heightTex);

	// Transform texture coordinates to fit projection to sandbox
	mat4 xform(1.0f);
	xform[0][0] = kpRight - kpLeft;
	xform[3][0] = kpLeft;
	xform[1][1] = kpTop - kpBottom;
	xform[3][1] = kpBottom;

	// Send uniforms to shader
	glUniformMatrix4fv(uniXform, 1, GL_FALSE, value_ptr(xform));
	glUniform1i(uniViewmode, viewmode);
	glUniform2f(uniHeightRange, 0.0f, TERRAIN_MAX_HEIGHT_MM);	// Floor = black, tallest pile = white

	// Draw the textured quad
	glDrawArrays(GL_TRIANGLES, 0, vcount);

	// Revert context state
	glBindTexture(GL_TEXTURE_2D, 0);
	glBindVertexArray(0);
	glUseProgram(0);
}

void kinectGetColor() {
	// Upload the latest color frame, if the Kinect delivered a new one
	if (!kinect || !kinect->getColor(colorData)) return;
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, texWidth, texHeight, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
	glBindTexture(GL_TEXTURE_2D, 0);
}

void updateTerrain() {
	// Rebuild the height map from the latest depth frame, if the Kinect delivered a new one
	if (!kinect || !kinect->getDepth(rawDepth)) return;
	terrain.update(rawDepth);

	// Upload the height map for rendering
	glBindTexture(GL_TEXTURE_2D, heightTex);
	glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, texWidth, texHeight, GL_RED, GL_FLOAT, terrain.heights().data());
	glBindTexture(GL_TEXTURE_2D, 0);
}

void cleanup() {
	// Release all resources
	if (shader) { glDeleteProgram(shader); shader = 0; }
	uniXform = 0;
	if (vao) { glDeleteVertexArrays(1, &vao); vao = 0; }
	if (vbuf) { glDeleteBuffers(1, &vbuf); vbuf = 0; }
	vcount = 0;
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

void keyCallback(GLFWwindow *window, int key, int scancode, int action, int mods) {
	// Ignore key repeat
	if (action != GLFW_PRESS) return;

	switch (key) {
	case GLFW_KEY_ESCAPE:
		glfwSetWindowShouldClose(window, GLFW_TRUE);
		break;
	case GLFW_KEY_SPACE:
		viewmode = !viewmode;	// Toggle color / height map
		break;
	}
}

