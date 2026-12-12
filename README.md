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
./build/SandSlope       # run (works from any directory)
```

### 3. Projector

Connect the projector as an **extended** display at its native resolution
(1400x1050 for mine) with the projector's aspect setting on 1:1/native. The app
opens fullscreen on the first non-primary display at its current resolution, or
in a 1024x768 window if there is only one display. Physically position the
projector so its lit area best fits the sandbox on every side.

### 4. Calibrate (projector <-> Kinect alignment and scale)

The physical setup is described by two independent settings, both in
`src/sensor/calibration.hpp/.cpp`. Redo both after moving or zooming the projector.

- **Alignment (corner pin):** maps each projector pixel to the Kinect pixel that
  sees the same spot on the sand (a 4-corner homography). It works entirely in
  image fractions (uv), so it needs no real-world units. Set it with the keys
  below; it is saved to `calibration.txt` in the project root and loaded on startup.
- **Scale (projected size):** the physical width and height of the lit image on
  the sand, `PROJ_WIDTH_MM` / `PROJ_HEIGHT_MM` in `src/sensor/calibration.hpp`. Alignment
  does not use it. It converts horizontal uv distances to millimeters, so slopes
  can compare horizontal run against the Kinect's heights (already in mm) and
  overlay shapes keep their true size and stay round. Measure the lit area at
  sand level, update the two values and rebuild. At 1:1 projector aspect, the
  width / height ratio should match the projector's resolution (4:3 for
  1400x1050); if it doesn't, re-measure or check the projector's aspect and
  keystone settings.

To set the alignment:

1. Rake the sand flat at its base level and put a small object on the sand near
   each corner. The mapping is exact for one plane, so calibrate at sand level,
   not on the raised wooden rim.
2. Press **C**. The projector goes black for a second while the camera takes a
   snapshot of the sand, then that still image is projected. (A live image would
   film its own projection and recurse.) Press **F** to retake it after moving
   things. Use **H** / **V** (mirror) or **R** (rotate 90) until it is the right
   way round.
3. Select a corner with **1-4** (TL, TR, BR, BL; a magenta dot marks the selected
   one) and use the **arrows** to slide the projected picture there until each
   object's image lands on the object. Hold **Shift** for 10x steps.
4. Press **S** to save, then **C** to return to the height map. Leaving calibration
   mode applies the new alignment to the terrain's activity region and resamples
   the terrain grid once the sand is calm. Unsaved changes last until you quit.

**Backspace** resets to the default (full Kinect image, shown upright; v is flipped because
Kinect row 0 lands at texture v = 0).

To check both settings, press **G** outside calibration mode:

- Magenta quarter-dots should sit exactly in the four corners of the lit area.
- Magenta ticks along the bottom and left edges are 10 grid cells apart (about
  47 mm). If a ruler disagrees, the scale (`PROJ_WIDTH_MM` / `PROJ_HEIGHT_MM`)
  is off.
- An orange dot should sit on top of the tallest sand pile. If it lands beside
  the pile, the alignment is off.

### Keys

| Key     | Action                                                   |
| ------- | -------------------------------------------------------- |
| Space   | Toggle camera snapshot (full frame) / height map view    |
| F       | Camera view: retake the snapshot                         |
| - / =   | Tighter / wider contour spacing                          |
| L       | Toggle contour lines                                     |
| D       | Toggle raw / stable height map (debug)                   |
| G       | Toggle terrain grid markers (debug)                      |
| Shift+G | Save the analyzed grid to tests/grids/ (for resort_test) |
| R       | Toggle Resort view (debug): bases, summits, runs on gray |
| Shift+R | Resort view: toggle the drainage tint                    |
| N       | Resort view: ring the near-miss base (debug)             |
| X       | Resort view: hide / show raw runs under the smoothed ones |
| K       | Log skiers once a second: count, draw calls, frame rate (debug) |
| C       | Toggle calibration mode                                  |
| Esc     | Quit                                                     |
