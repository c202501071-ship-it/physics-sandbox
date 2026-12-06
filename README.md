# Box2D Starter

A C++20 and OpenGL boilerplate for Box2D projects. It opens an
800x600 window, draws one orange rectangle, and closes when you press `Esc`.
The mouse is polled each frame and a left click prints its position to the
console. Box2D v2.4.2 is vendored and built into a static library, but nothing
uses it yet.

GLAD and Box2D are vendored. GLFW is bundled for Windows and must be installed
as a development package on Linux or macOS.

## Prerequisites

- **CMake 3.20 or newer** and a C++20 compiler.
- **Windows:** MinGW-w64 via MSYS2, with the `mingw-w64-x86_64-gcc` and
  `mingw-w64-x86_64-make` packages on `PATH`. The repository includes the
  MinGW GLFW library and runtime DLL.
- **Linux:** GLFW 3 development files, OpenGL development files, and
  `pkg-config` if GLFW does not provide a CMake package.
- **macOS:** GLFW 3 development files and `pkg-config` if GLFW does not provide
  a CMake package.

## Build and run

On Windows, run these commands from an MSYS2 MinGW64 shell:

```sh
cmake -S . -B build -G "MinGW Makefiles"
cmake --build build
./build/PhysicsSandbox.exe
```

On Linux or macOS:

```sh
cmake -S . -B build
cmake --build build
./build/PhysicsSandbox
```

The build compiles Box2D automatically and copies the bundled `glfw3.dll` next
to the executable on Windows. Press `Esc` to close the window.

## Rebuild the Box2D library

Box2D is built from `src/box2d/` as part of the CMake build. To build just that
target, run `cmake --build build --target box2d`.

## Project structure

```
.vscode/tasks.json        legacy VS Code build tasks
CMakeLists.txt            cross-platform CMake build
glfw3.dll                 bundled Windows GLFW runtime
lib/libglfw3dll.a         GLFW import library
src/
  main.cpp                window, input polling, one rectangle
  draw.h/.cpp             gfx::drawBox and shader setup
  glad.c                  vendored GLAD loader
  core/                   GLFW context, window and keyboard input (gfx namespace)
  box2d/                  vendored Box2D v2.4.2 sources and its LICENSE
include/
  box2d/                  Box2D headers
  glad/, GLFW/, KHR/      vendored GLAD and GLFW headers
scripts/
  build_box2d.bat         legacy Box2D build script
```

## Troubleshooting

- **CMake cannot find a compiler on Windows.** Run it from an MSYS2 MinGW64
  shell and make sure the MinGW `bin` folder is on `PATH`.
- **CMake cannot find GLFW on Linux or macOS.** Install the GLFW 3 development
  package (and OpenGL development files on Linux).
- **The Windows executable cannot find GLFW at runtime.** The build copies
  `glfw3.dll` beside the executable; copy it there manually if you moved the
  executable.
