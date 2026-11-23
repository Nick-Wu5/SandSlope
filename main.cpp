#include <glad/gl.h>
#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>
#include <iostream>
#include <memory>
#include <vector>
#include "util.hpp"
#include "kinect.hpp"

using namespace std;
using namespace glm;

// Global state
GLuint shader;			        // Shader program
GLuint uniXform;		        // Matrix location in shader
GLuint vao;				        // Vertex array object
GLuint vbuf;			        // Vertex buffer
GLsizei vcount;			        // Number of vertices

// Texture data
GLuint colorTex;			    		// OpenGL texture holding color data
GLuint depthTex;			    		// OpenGL texture holding depth data
const GLint texWidth = KINECT_WIDTH;	// Kinect image dimensions
const GLint texHeight = KINECT_HEIGHT;
vector<GLubyte> colorData;	    		// Color data from kinect
vector<GLubyte> depthData;	    		// Depth data from kinect
int viewmode;				    		// 0 = show color, 1 = show depth

// Kinect (libfreenect) state
unique_ptr<Freenect::Freenect> freenect;	// libfreenect context + event thread (owns the device)
KinectDevice *kinect = nullptr;				// Opened Kinect device

// Display configurations
const int winWidth = 1024, winHeight = 768;

// Initialization functions
void initState();
void initOpenGL();
void initQuad();
void initTextures();
void initKinect();

// Callback functions (these run whenever specific events occur)
void cleanup();
void framebufferSizeCallback(GLFWwindow* window, int width, int height);
void processInput(GLFWwindow *window);

// Drawing
void render();

int main() {
    GLFWwindow *window = nullptr;

    if (!glfwInit()) {
        cout << "GLFW Not Initialized" << endl;
        cleanup();
        return -1;
    }

    // Setup OpenGL context
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 1);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
	glfwWindowHint(GLFW_RESIZABLE, GLFW_TRUE);
    glfwWindowHint(GLFW_DEPTH_BITS, 24);

    window = glfwCreateWindow(winWidth, winHeight, "SandSlope", nullptr, nullptr);

    if (!window) {
        cout << "Window was't created" << endl;
        glfwTerminate();
        return -1;
    }
    glfwMakeContextCurrent(window);

	// Load OpenGL function pointers using Glad
    if (!gladLoadGL(glfwGetProcAddress)) {
        cout << "Failed to load OpenGL via glad" << endl;
        glfwTerminate();
        return -1;
    }

	// Rendering target represented by pixel dimensions
	int fbW, fbH;
	glfwSetFramebufferSizeCallback(window, framebufferSizeCallback);
	glfwGetFramebufferSize(window, &fbW, &fbH);
	glViewport(0, 0, fbW, fbH);

    // Initialize State
    try {
        initState();
        initOpenGL();
		initQuad();
		initTextures();
		initKinect();
    } catch (const exception& e) {
        // Handle any errors
		cerr << "Fatal error: " << e.what() << endl;
		cleanup();
		glfwTerminate();
		return -1;
    }

    // Render loop (the main loop)
    while (!glfwWindowShouldClose(window)) {
		glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);     // Wipes black buffer so you can draw on blank slate

		// Input
		processInput(window);

		// Rendering
		render();

		// Check and call events and swap the buffers
        glfwSwapBuffers(window);                                // Swaps color buffers to produce updated window
		glfwPollEvents();                                       // Process window-system events
    }

    cleanup();
    glfwTerminate();
	return 0;
}

void initState() {
	// Initialize global state
	shader = 0;
	uniXform = 0;
	vao = 0;
	vbuf = 0;
	vcount = 0;
	colorTex = 0;
	depthTex = 0;
	viewmode = 1;	// Draw depth
}

void initOpenGL() {
	// Set clear color and depth
	glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
	glClearDepth(1.0f);

	// Enable depth testing
	glEnable(GL_DEPTH_TEST);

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
	depthData = vector<GLubyte>(texWidth * texHeight, 255);

	// Color texture
	glGenTextures(1, &colorTex);
	glBindTexture(GL_TEXTURE_2D, colorTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, texWidth, texHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE, colorData.data());
	// Filtering
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
	glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
	// Unbinding
	glBindTexture(GL_TEXTURE_2D, 0);

	// Depth texture
	glGenTextures(1, &depthTex);
	glBindTexture(GL_TEXTURE_2D, depthTex);
	glTexImage2D(GL_TEXTURE_2D, 0, GL_RED, texWidth, texHeight, 0, GL_RED, GL_UNSIGNED_BYTE, depthData.data());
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
	return;
}

void cleanup() {
    // Release all resources
	if (shader) { glDeleteProgram(shader); shader = 0; }
	uniXform = 0;
	if (vao) { glDeleteVertexArrays(1, &vao); vao = 0; }
	if (vbuf) { glDeleteBuffers(1, &vbuf); vbuf = 0; }
	vcount = 0;
	if (colorTex) { glDeleteTextures(1, &colorTex); colorTex = 0; }
	if (depthTex) { glDeleteTextures(1, &depthTex); depthTex = 0; }
	colorData.clear();
	depthData.clear();

	// Shut down the Kinect
	if (kinect) {
		try {
			kinect->stopVideo();
			kinect->stopDepth();
		} catch (const runtime_error&) {}	// Streams may not have started
		kinect = nullptr;					// Owned (and deleted) by freenect
	}
	freenect.reset();	// Closes the device, joins the event thread, shuts down libfreenect
    return;
}

void framebufferSizeCallback(GLFWwindow* window, int width, int height) {
	glViewport(0, 0, width, height);
}

void processInput(GLFWwindow *window) {
	if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS) {
		glfwSetWindowShouldClose(window, 1);
	}
}

