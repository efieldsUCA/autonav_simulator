# AutoNav Sim

A 2D autonomous mobile robot simulator written from scratch in C++17 with [raylib](https://www.raylib.com/).

The goal is a full autonomy stack in one small, readable codebase: a differential-drive robot that senses its environment with a simulated LiDAR, plans a path around obstacles, and drives it on its own. I built this to sharpen my C++ after doing most of my robotics work (sensor-driven autonomous navigation with LiDAR and sonar) in Python.

## Roadmap

- [x] **1. Differential-drive kinematics**: wheel-level model with inverse/forward kinematics, wheel speed limits, and an acceleration-limited motor model
- [ ] **2. PID go-to-goal**: click a target, robot drives there autonomously with tunable gains
- [ ] **3. Map + simulated LiDAR**: grid map loaded from file, ray-cast range sensor
- [ ] **4. A\* path planning**: shortest collision-free path on an occupancy grid
- [ ] **5. Pure pursuit path following**: smooth tracking of the planned path
- [ ] **6. Occupancy grid mapping**: robot builds the map from LiDAR as it explores
- [ ] **7. Live telemetry HUD**: real-time plots of control error and sensor data

## Build

Requires a C++17 compiler and raylib.

**Windows (MSYS2 UCRT64):**

```
pacman -S mingw-w64-ucrt-x86_64-gcc mingw-w64-ucrt-x86_64-raylib mingw-w64-ucrt-x86_64-make
mingw32-make run
```

In VS Code, `Ctrl+Shift+B` builds and runs.

**Linux:**

```
make run
```

## Controls (Milestone 1)

| Key   | Action               |
|-------|----------------------|
| W / S | Drive forward / back |
| A / D | Turn left / right    |
| R     | Reset robot          |
| ESC   | Quit                 |

## Project Structure

```
src/
  main.cpp     main loop, input, HUD
  robot.h/cpp  differential-drive model and rendering
  view.h       world (meters, y-up) <-> screen (pixels, y-down) transform
```

## Model Notes

The robot is modeled in SI units in a standard math frame (x right, y up, heading counterclockwise from +x).

- Inverse kinematics: `vL = v - w*L/2`, `vR = v + w*L/2`
- Forward kinematics: `v = (vR + vL)/2`, `w = (vR - vL)/L`
- If a commanded wheel speed exceeds the limit, both wheels are scaled equally so the path curvature is preserved.
- Pose is integrated with the midpoint heading each step for better accuracy at high turn rates.
