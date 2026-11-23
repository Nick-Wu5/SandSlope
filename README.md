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
