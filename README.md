# project-marionette (`rsim`)

A from-scratch C++17 robotics simulator featuring rigid-body math, forward kinematics for general tree-structured robots, and an interactive OpenGL 3.3 Core + Dear ImGui 3D viewer.

## Features

- **Core Math & Kinematics (`rsim`)**:
  - `Vec3`, row-major `Mat3`, and SE(3) `Transform` (`rotX`, `rotY`, `rotZ`, `translate`, `axisAngle` via Rodrigues' formula).
  - General `Robot` model supporting `Revolute`, `Prismatic`, and `Fixed` joints in topological order, with single-pass `forwardKinematics(q)`.
  - 5-DOF serial arm factory (`makeArm5Dof`) with optional flipped pitch axes.
  - Zero third-party dependencies for the core library and core tests (`-DRSIM_BUILD_VIEWER=OFF`).
- **Interactive 3D Viewer (`rsim_viewer`)**:
  - Right-handed `+Z`-up world, `Z = 0` ground grid, and colored world/link frame triads.
  - Orbit camera (`Left-drag` orbit, `Middle-drag` or `Shift+Left-drag` pan, `Scroll` zoom, `R` reset).
  - Dear ImGui control panel with per-joint sliders (degrees for revolute, meters for prismatic), reset-to-zero, display toggles, FPS counter, and live end-effector position and 3x3 rotation readout.
  - Dependencies fetched automatically via CMake `FetchContent`: GLFW `3.4`, `glew-cmake` `2.2.0`, Dear ImGui `v1.91.6`.

## Repository Layout

```text
CMakeLists.txt
core/
  vec3.hpp             3D vector operations
  mat3.hpp             Row-major 3x3 matrix operations
  transform.hpp/.cpp   SE(3) rigid transforms and elementary rotations/translations
model/
  joint.hpp            JointType enum and Link description
  robot.hpp/.cpp       Robot tree model and forward kinematics
robots/
  arm5dof.hpp/.cpp     5-DOF arm factory
examples/
  print_fk.cpp         Console FK example for 3 configurations
tests/
  test_main.cpp        Self-written test suite (core + headless viewer math)
viewer/
  mat4f.hpp/.cpp       Column-major float 4x4 matrix, perspective, lookAt, Transform conversion
  camera.hpp/.cpp      Z-up orbit camera
  shader.hpp/.cpp      GLSL shader compile/link helper
  mesh.hpp/.cpp        Unit cube and line mesh generators
  renderer.hpp/.cpp    3D robot, grid, and triad renderer
  gui.hpp/.cpp         Dear ImGui control panel
  main.cpp             GLFW window, input handling, and main loop
```

## Build & Run

### Windows (MSYS2 UCRT64)

```powershell
$env:PATH = "C:\msys64\ucrt64\bin;$env:PATH"
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_CXX_COMPILER=g++.exe
cmake --build build -j4
.\build\rsim_tests.exe
.\build\print_fk.exe
.\build\rsim_viewer.exe
```

*(MinGW executables are statically linked against the C/C++ runtime so they run standalone without MSYS2 on `PATH`.)*

### Linux

```sh
cmake -S . -B build
cmake --build build -j
./build/rsim_tests
./build/print_fk
./build/rsim_viewer
```

### Core Only (No Third-Party Dependencies)

```sh
cmake -S . -B build-core -DRSIM_BUILD_VIEWER=OFF
cmake --build build-core
./build-core/rsim_tests
./build-core/print_fk
```
