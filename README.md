# SandSlope

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![OpenGL 3.3](https://img.shields.io/badge/OpenGL-3.3%20core-5586A4?logo=opengl&logoColor=white)
![GLSL](https://img.shields.io/badge/GLSL-330-5586A4)
![CMake 3.18+](https://img.shields.io/badge/CMake-3.18%2B-064F8C?logo=cmake&logoColor=white)
![Platform: macOS](https://img.shields.io/badge/platform-macOS-000000?logo=apple&logoColor=white)
![Sensor: Kinect v1](https://img.shields.io/badge/sensor-Kinect%20v1-107C10)
![GLFW](https://img.shields.io/badge/GLFW-3-orange)
![GLM](https://img.shields.io/badge/GLM-header--only-lightgrey)
![libfreenect](https://img.shields.io/badge/libfreenect-OpenKinect-blue)

An augmented-reality sandbox that turns whatever you sculpt into a ski resort. Inspired by the
[UC Davis Augmented Reality Sandbox](https://web.cs.ucdavis.edu/~okreylos/ResDev/SARndbox/) (see [References](#references)).

A Kinect v1 above the box reads the height of the sand, and a projector paints the result back onto it: an elevation
color map with contour lines, plus a resort laid out to fit the terrain. Whenever the sand settles into a new
shape, SandSlope works out where the resort goes:

- **Summits**: the peaks that stand out from the ground around them.
  - A candidate is the highest grid cell within 40 mm.
  - It must rise at least 60 mm above the lowest cell within 200 mm. Measuring against nearby ground, not a fixed
    floor level, means uneven or dug-out sand doesn't throw it off.
  - Candidates are then taken highest first, and any within 180 mm of a summit already kept is dropped, so one
    mountain gets one summit.
- **Bases**: up to two flat, low camps where the sand drains.
  - A camp is an 80 mm disk that fits inside the box and varies in height by at most 15 mm. The first goes on the
    lowest such spot, the second on the lowest one at least 250 mm away.
  - A Priority-Flood grown from the camps labels each cell with the camp it drains to. A camp's score is the volume of
    sand above it that drains to it.
  - A camp becomes a base if it scores at least 30% of the best camp's score, and stays one until it falls below 15%.
    This gap keeps bases from flickering between rebuilds.
- **Ski runs**: smooth paths from each summit down to a base, graded green, blue or black.
  - **Search**: one Dijkstra search grows outward from all the bases at once. It won't cross steps of 38° or more, or
    let a run climb more than 7.5 mm above its lowest point so far. Steeper steps cost more, so runs favor gentler ground.
  - **Candidates**: each summit has six possible starts, 60° apart on a 30 mm ring. Each run follows the steepest way
    down for about 80 mm, so it descends its own face, then takes the search's cheapest path to a base.
  - **Selection**: up to three runs per summit and six in total, tallest summits first. Two runs from a summit can't
    both be kept if they meet within 80 mm of their starts, and no two kept runs can overlap by more than 75%. Among
    the sets that remain, the one with the most runs wins, then the one spread widest around the summit.
  - **Smoothing and grading**: Chaikin corner cutting rounds the path into a curve. Runs are ranked by their steepest
    50 mm stretch: the gentlest third are green, the middle blue and the steepest black. Grades are therefore relative
    to the other runs on the sand.
- **Skiers**: animated skiers carve their way down each run.
  - A new run starts with two skiers partway down. After that, one spawns at the top every 3–7 seconds, up to 4 per run
    and 24 in total, each with a random character.
  - Speed depends on the grade (30, 45 or 65 mm/s for green, blue or black), varied by up to 15% per skier.
  - The carving is a sine wave across the run, tied to distance traveled, so its shape is the same at any speed.
  - When the terrain changes, skiers carry on if their run still exists in nearly the same place. Otherwise they fade
    out with it.

These values are the defaults in [params.hpp](src/analysis/params.hpp), where they can be tuned.

Build a mountain and runs appear on its faces. Dig a valley and they reroute. When the terrain changes, the old
layout fades out as the new one fades in.

## Demos

https://github.com/user-attachments/assets/7275c175-2b07-4f7f-b9c8-3f39bbbbf555

<table>
  <tr>
    <td><img src="docs/demos/sandSlopeLiveDemo.gif" width="400" alt="SandSlope live demo with an audience around the sandbox"></td>
    <td><img src="docs/demos/sandSlopeLiveDemo2.gif" width="400" alt="Close-up of the sandbox with the projected terrain, ski runs and base camps"></td>
  </tr>
  <tr>
    <td align="center">Live demo with an audience</td>
    <td align="center">Live demo pt.2</td>
  </tr>
</table>

## System Architecture

How a depth frame becomes a ski resort on the sand. Every frame, the Kinect's depth data is filtered and drawn as the
terrain. Once the sand has changed and hands are out of the box, the resort analysis is rebuilt: summits, then
bases, then runs. The new result is swapped in whole and cross-faded on screen.

<p align="center">
  <img src="docs/sandslope_architecture_overview.png" width="600" alt="SandSlope system architecture: sensor thread, per-frame main thread, rebuild-only analysis, and GPU passes">
</p>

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

## References

- **Augmented Reality Sandbox (SARndbox)**: Oliver Kreylos, UC Davis.
  <https://web.cs.ucdavis.edu/~okreylos/ResDev/SARndbox/>.
  This project was inspired by it. The depth stability filter that ignores hands and sensor noise
  ([terrain.cpp](src/sensor/terrain.cpp)) is modeled on its `FrameFilter`.
- **Purdue CGVLab AR sandbox**: Built on the Purdue CGVLab's AR sandbox. The basic Kinect input began as Windows
  starter code provided by Professor Daniel Aliaga, which I rewrote for macOS using GLFW and libfreenect.
- **Priority-Flood**: R. Barnes, C. Lehman, D. Mulla. "Priority-Flood: An Optimal Depression-Filling and
  Watershed-Labeling Algorithm for Digital Elevation Models." *Computers & Geosciences* 62 (2014): 117–127.
  [arXiv:1511.04463](https://arxiv.org/abs/1511.04463).
  The drainage flood that picks the bases (`flood()` in [bases.cpp](src/analysis/bases.cpp)) adapts its
  watershed-labeling variant.
