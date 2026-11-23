#include "kinect.hpp"
#include <algorithm>

using namespace std;

KinectDevice::KinectDevice(freenect_context *ctx, int index)
	: Freenect::FreenectDevice(ctx, index),
	  colorBuf(KINECT_WIDTH * KINECT_HEIGHT * 4, 255),
	  depthBuf(KINECT_WIDTH * KINECT_HEIGHT, 0),
	  newColor(false), newDepth(false) {}

void KinectDevice::VideoCallback(void *rgb, uint32_t timestamp) {
	const uint8_t *src = static_cast<const uint8_t*>(rgb);
	lock_guard<mutex> lock(mtx);
	for (int i = 0; i < KINECT_WIDTH * KINECT_HEIGHT; i++) {
		colorBuf[i * 4 + 0] = src[i * 3 + 0];
		colorBuf[i * 4 + 1] = src[i * 3 + 1];
		colorBuf[i * 4 + 2] = src[i * 3 + 2];
		colorBuf[i * 4 + 3] = 255;
	}
	newColor = true;
}

void KinectDevice::DepthCallback(void *depth, uint32_t timestamp) {
	const uint16_t *src = static_cast<const uint16_t*>(depth);
	lock_guard<mutex> lock(mtx);
	for (int i = 0; i < KINECT_WIDTH * KINECT_HEIGHT; i++) {
		uint16_t mm = src[i];
		depthBuf[i] = (mm == FREENECT_DEPTH_MM_NO_VALUE) ? 0 :
			(uint8_t)(255 - min<uint32_t>(mm, FREENECT_DEPTH_MM_MAX_VALUE) * 255 / FREENECT_DEPTH_MM_MAX_VALUE);
	}
	newDepth = true;
}

bool KinectDevice::getColor(vector<uint8_t> &out) {
	lock_guard<mutex> lock(mtx);
	if (!newColor) return false;
	out = colorBuf;
	newColor = false;
	return true;
}

bool KinectDevice::getDepth(vector<uint8_t> &out) {
	lock_guard<mutex> lock(mtx);
	if (!newDepth) return false;
	out = depthBuf;
	newDepth = false;
	return true;
}
