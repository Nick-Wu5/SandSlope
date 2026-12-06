# SandSlope

AR Sandbox Ski Resort with Terrain-Driven Ski Runs

## Setup (macOS only)

### 1. Install dependencies

```sh
brew install cmake pkg-config glfw glm libfreenect
```

`pkg-config` is how CMake finds libfreenect (its own CMake config provides no
target). libfreenect's dependency, `libusb`, is installed automatically by Homebrew.

### 2. Build and run

From the project root:

```sh
cmake -S . -B build     # configure (run once, or after changing CMakeLists.txt or adding source files)
cmake --build build     # compile
./build/SandSlope       # run from the project root
```

### 3. Projector

Connect the projector as an **extended** display at its native resolution
(1400x1050 for mine) with the projector's aspect setting on 1:1/native. The app
opens fullscreen on the first non-primary display at its current resolution, or
in a 1024x768 window if there is only one display. Physically position the
projector so its lit area best fits the sandbox on every side.

### 4. Calibrate (projector <-> Kinect alignment)

The app maps each projector pixel to the Kinect pixel that sees the same spot on
the sand (a 4-corner homography). It is saved to `calibration.txt` and loaded on
startup.

1. Rake the sand flat at its base level and put a small object on the sand near
   each corner. The mapping is exact for one plane, so calibrate at sand level,
   not on the raised wooden rim.
2. Press **C**. The projector goes black for a second while the camera takes a
   snapshot of the sand, then that still image is projected. (A live image would
   film its own projection and recurse.) Press **F** to retake it after moving
   things. Use **H** / **V** (mirror) or **R** (rotate 90) until it is the right
   way round.
3. Select a corner with **1-4** (TL, TR, BR, BL; marked in magenta) and use the
   **arrows** to slide the projected picture there until each object's image lands
   on the object. Hold **Shift** for 10x steps.
4. Press **S** to save, then **C** to return to the height map.

**Backspace** resets to the default (full Kinect image, shown upright; v is flipped because
Kinect row 0 lands at texture v = 0).

### Keys

| Key   | Action                                 |
| ----- | -------------------------------------- |
| Space | Toggle camera / height map view        |
| - / = | Tighter / wider contour spacing        |
| L     | Toggle contour lines                   |
| D     | Toggle raw / stable height map (debug) |
| C     | Toggle calibration mode                |
| Esc   | Quit                                   |
