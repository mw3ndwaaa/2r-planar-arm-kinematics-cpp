# Robotics Algorithms in Modern C++

A modular C++ robotics project implementing core geometry, kinematics, motion-planning, and navigation algorithms from first principles.

The project is designed as an engineering portfolio repository rather than a collection of isolated coding exercises. Each algorithm is paired with mathematical documentation, executable examples, verification tests, and visual output where useful.

## Current Release — v0.1.0

Version 0.1 focuses on **2D robot geometry and two-link manipulator kinematics**.

![Two-link robot arm reachable workspace](assets/workspace.svg)

### Implemented

- `Vector2D` geometry utility
- `Pose2D` representation
- 2D rigid transformations
- Two-link planar robot-arm model
- Analytical forward kinematics
- Analytical inverse kinematics
- Elbow-up and elbow-down IK solutions
- Workspace reachability detection
- Dependency-free SVG workspace visualization
- Automated numerical tests using CTest
- Cross-platform CMake build
- GitHub Actions continuous integration

## Project Structure

```text
robotics-algorithms-cpp/
├── .github/workflows/       # Continuous integration
├── include/robotics/
│   ├── geometry/            # Vector, pose, and transform primitives
│   └── kinematics/          # Public kinematics interfaces
├── src/
│   └── kinematics/          # Kinematics implementations
├── examples/                # Executable demonstrations
├── tests/                   # Numerical verification tests
├── docs/                    # Mathematical documentation
├── assets/                  # README images / future demo media
├── CMakeLists.txt
├── ROADMAP.md
├── CHANGELOG.md
└── LICENSE
```

## Two-Link Robot Arm

For link lengths `L1` and `L2`, the end-effector position is

```text
x = L1 cos(theta1) + L2 cos(theta1 + theta2)
y = L1 sin(theta1) + L2 sin(theta1 + theta2)
```

The project also solves the inverse problem: given a Cartesian target `(x, y)`, calculate both valid joint configurations when they exist.

See [`docs/MATHEMATICS.md`](docs/MATHEMATICS.md) for the complete derivation.

## Build

### Requirements

- C++17-compatible compiler
- CMake 3.16 or newer

Tested through GitHub Actions on Linux and Windows.

### Linux / macOS / Git Bash

```bash
cmake -S . -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

### Windows PowerShell

```powershell
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

## Run the Kinematics Demo

After building:

### Linux / single-config generators

```bash
./build/two_link_arm_demo
```

### Windows with Visual Studio generator

```powershell
.\build\Release\two_link_arm_demo.exe
```

The program accepts link lengths and joint angles, calculates the end-effector position, and then solves inverse kinematics for a requested Cartesian target.

Example interaction:

```text
Two-Link Planar Robot Arm Demo
--------------------------------
Link 1 length [m]: 0.50
Link 2 length [m]: 0.35
Joint 1 angle [deg]: 30
Joint 2 angle [deg]: 45

Forward kinematics
End-effector X: 0.5236 m
End-effector Y: 0.5881 m

Target X for inverse kinematics [m]: 0.40
Target Y for inverse kinematics [m]: 0.30

Inverse kinematics solutions
Elbow-up:   theta1 = ... deg, theta2 = ... deg
Elbow-down: theta1 = ... deg, theta2 = ... deg
```

## Generate the Workspace Visualization

Build the project, then run:

### Linux / single-config generators

```bash
./build/workspace_svg
```

### Windows with Visual Studio generator

```powershell
.\build\Release\workspace_svg.exe
```

This creates `workspace.svg` using only the C++ standard library. The SVG samples the arm's joint space and visualizes every reachable end-effector position.

## Testing Strategy

The current test suite checks:

- vector magnitude and distance calculations
- forward/inverse rigid transformations
- known forward-kinematics configurations
- reachable and unreachable targets
- inverse-kinematics solutions by feeding them back into forward kinematics
- invalid robot parameters

Run tests with:

```bash
ctest --test-dir build --output-on-failure
```

## Design Goals

1. Implement robotics mathematics from first principles.
2. Keep algorithm interfaces modular and reusable.
3. Separate public interfaces from implementation details.
4. Verify numerical algorithms instead of relying on visual inspection alone.
5. Produce examples that make algorithm behavior easy to understand.
6. Keep the core library lightweight and portable.

## Roadmap

The next releases will add:

- **v0.2:** occupancy grids, Dijkstra, and A* path planning
- **v0.3:** collision checking, RRT, and RRT*
- **v0.4:** differential-drive kinematics and path-following simulation

See [`ROADMAP.md`](ROADMAP.md) for the full development plan.

## Why This Project Exists

Robotics software combines mathematics, algorithm design, software architecture, and physical-system reasoning. This repository documents the implementation and verification of those ideas in modern C++ while building toward a small reusable robotics algorithms library.

## License

This project is released under the MIT License. See [`LICENSE`](LICENSE).
