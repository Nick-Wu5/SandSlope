#ifndef KINECT_HPP
#define KINECT_HPP

#include <libfreenect.hpp>
#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

// Kinect v1 frame dimensions (FREENECT_RESOLUTION_MEDIUM)
constexpr int KINECT_WIDTH = 640;
constexpr int KINECT_HEIGHT = 480;

// Kinect device using the libfreenect C++ wrapper.
// libfreenect calls VideoCallback/DepthCallback from its own event thread,
// so frame data is copied into private buffers under a mutex and copied
// out by the main thread with getColor()/getDepth().
class KinectDevice : public Freenect::FreenectDevice {
public:
	KinectDevice(freenect_context *ctx, int index);

	// New color frame (640x480 RGB) -> RGBA
	void VideoCallback(void *rgb, uint32_t timestamp) override;

	// New depth frame (640x480 uint16, millimeters) -> stored as-is
	void DepthCallback(void *depth, uint32_t timestamp) override;

	// Copy the latest color frame (RGBA) into out; returns false if no new frame since last call
	bool getColor(std::vector<uint8_t> &out);

	// Copy the latest depth frame (millimeters from the sensor, 0 = no reading) into out;
	// returns false if no new frame since last call
	bool getDepth(std::vector<uint16_t> &out);

	// Total frames received per stream since the device opened
	int videoFrameCount() const { return videoFrames.load(); }
	int depthFrameCount() const { return depthFrames.load(); }

private:
	std::atomic<int> videoFrames{0}, depthFrames{0};	// Written by the event thread, read by the main thread
	std::mutex mtx;
	std::vector<uint8_t> colorBuf;
	std::vector<uint16_t> depthBuf;
	bool newColor, newDepth;
};

#endif
