# Autonomous Drone Navigation: Quadcopter Motion Planning and Duckiedrone Integration

## Physical flight entry points

The commissioned hardware application is `python3 scripts/run_drone.py`; the external Mac interface is `python3 scripts/run_hand_control.py --host <PI_IP>`. Keyboard controls include S, A, T, Space, L, E, D and Q. Startup never arms or takes off.

Use the [operator guide](docs/OPERATOR_GUIDE.md) for the unified Mac application, interactive stereo calibration, diagnostics, commissioning records, readiness, dashboard, session export and deployment recovery.

The primary physical controller implementation targets **Cleanflight MSP on the original controller architecture**; actual board/firmware identity and physical compatibility require verification. PX4/MAVROS remains an optional isolated integration. Configuration templates intentionally prevent flight until measured calibration, controller identity, vehicle limits and commissioning evidence are supplied. See [physical operation and commissioning](docs/physical_flight.md) for the exact supported firmware contract, limitations and required hardware checks.


This repository is one ROS 2 Jazzy workspace for autonomous Duckiedrone
navigation. Performance- and timing-sensitive code runs in native C++17
libraries; Python remains responsible for mission coordination, experiments,
analysis, and the existing deterministic regression simulations. Physical
hardware output, arming, takeoff, and motor commands are disabled by
default. [Pi deployment procedures](docs/PI_DEPLOYMENT.md) cover the
Pi 5 image, physical stereo calibration, read-only telemetry, and diagnostics.

The native simulation launch connects C++ stereo acquisition/synchronization, OpenCV
rectification/SGBM/depth, metric clouds, voxel ray integration, stereo PnP
odometry and state estimation to the existing native navigation stack.
The mission manager waits for localization/map readiness before sending an action.
The software-only ROS path has a native planner, optimizer, trajectory sampler,
tracker, perception, mapping, and state estimator. The separate Python
geometric planner, voxel arrays, and waypoint/MuJoCo runners support offline
simulation and visualization; ROS navigation nodes do not import them.

```bash
# Inside the development container:
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to robotics_bringup --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch robotics_bringup perception_navigation.launch.py
```

See [native stereo implementation](docs/STEREO_PERCEPTION.md) for camera,
recorded-input, frame, and launch details. Pi 5 physical validation remains
separate from the software build. Physical flight remains disabled.

The native stack in `robotics_core` includes 6-D double-integrator
Kinodynamic A*, clamped B-splines with analytical derivatives, an ESDF-free
EGO-inspired control-point optimizer, feed-forward PD tracking, and bounded
double-integrator dynamics. Run the hardware-inert system with:

```bash
docker compose build
docker compose run --rm robotics_stack bash -lc \
  'source /opt/ros/jazzy/setup.bash && source /opt/robotics/install/setup.bash && \
   ros2 launch robotics_bringup autonomy_sim.launch.py scenario:=static'
```

Scenarios are `free`, `static`, `constrained`, `dynamic`, and `failure`.
Commands remain simulated acceleration references; this launch has no serial
or MSP command publisher.

## ROS 2 Jazzy quick start

On macOS, open the repository in VS Code and choose **Dev Containers: Reopen in
Container**. This builds Ubuntu 24.04 with ROS 2 Jazzy; the repository may stay
in `~/PycharmProjects`. Docker Desktop cannot be assumed to pass through USB
cameras or serial hardware, so use a native Ubuntu machine or VM for hardware
bench work.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon list --base-paths src
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
source install/setup.bash
colcon test --base-paths src
colcon test-result --verbose
ros2 launch robotics_bringup diagnostics.launch.py
```

The launch is deliberately inert: it publishes status but does not activate,
open, arm, or command flight hardware. See
[ROS 2 architecture](docs/ROS2_ARCHITECTURE.md) and the
[migration report](docs/MIGRATION_REPORT.md).

## Recovered Duckiedrone simulation

The repository now includes a hardware-disabled, ROS-independent integration
for the recovered Duckietown Duckiedrone. It reuses the existing 3-D A*, map
inflation, collision checking, and shortcut smoothing, then closes the loop
through a waypoint state machine and bounded point-mass tracking model.

```bash
python -m pytest -q
MPLBACKEND=Agg python scripts/run_duckiedrone_sim.py --scenario baseline
MPLBACKEND=Agg python scripts/run_duckiedrone_sim.py --scenario obstacle
```

Results and figures are written below `benchmark_results/duckiedrone/` (ignored
generated output). Configuration is in `config/duckiedrone_simulation.yaml`.
Hardware publication defaults to false; no test imports ROS, opens serial
devices, arms, or commands motors.

## Unified package and advanced navigation

All active Python code is installed beneath the single `robotics_tools` package.
The recovered ROS package is a read-only provenance snapshot at
`archive/duckiedrone_pidrone_pkg/`, not a second runtime application. Tested
native replacements include MSP v1 packet framing and feedback/feedforward tracking;
the original flight node and failsafe remain reference material until hardware
behavior can be verified.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robotics_bringup autonomy_sim.launch.py scenario:=free
ros2 launch robotics_bringup autonomy_sim.launch.py scenario:=static
ros2 launch robotics_bringup autonomy_sim.launch.py scenario:=dynamic
```

The advanced path is a real acceleration-primitive Kinodynamic A* followed by
an ESDF-free, EGO-Planner-inspired B-spline optimizer and feed-forward PD
tracking of a delayed/noisy estimated state. The optimizer implements EGO's
broad control-point cost structure but is not a port of, or equivalent to, the
reference C++ rebound optimizer.

Stereo modules provide bounded OpenCV/recorded acquisition, timestamp pairing,
calibration persistence and chessboard calibration, rectification,
StereoSGBM, metric depth, point clouds, and voxel ray integration. No physical
OV9281 calibration, synchronization, rate, or accuracy result is claimed.

See [architecture](docs/DUCKIEDRONE_ARCHITECTURE.md),
[audit](docs/INTEGRATION_AUDIT.md), [simulation guide](docs/SIMULATION.md), and
[advanced navigation](docs/ADVANCED_NAVIGATION.md), [stereo guide](docs/STEREO_PERCEPTION.md),
and [hardware checklist](docs/HARDWARE_READINESS.md). Software simulation does not
establish safe physical flight.

Executed numerical results and limitations are recorded in
[BENCHMARKS.md](docs/BENCHMARKS.md). Generated JSON and PNG artifacts are in
`results/advanced_navigation/`.

## Project Overview

This unified platform plans and simulates autonomous 3-D navigation for the
recovered Duckietown Duckiedrone while preserving earlier hand-guided F450 and
MuJoCo experiments as optional inputs/simulators. Stereo is the intended
environment sensor. Recovered source describes an SP Racing F3/MSP stack;
the connected board, firmware and physical control interface remain unverified,
and physical output remains blocked.

## Motion-Planning Objective

The focus is configuration-space modeling, occupancy mapping, collision
checking, planning, smoothing, time-parameterized trajectories, and replanning.
The initial configuration is `q = [x, y, z]`.

## System Architecture

```mermaid
flowchart LR
  H[Hand / MediaPipe] --> G[Bounded 3-D goal]
  S[Drone state] --> P[A* planner]
  G --> P
  C[Stereo pair] --> D[Disparity / depth]
  D --> M[Voxel map]
  M --> I[Inflated C-obstacles]
  I --> P
  P --> Q[Collision-free path]
  Q --> SM[Validated smoothing]
  SM --> T[Limited trajectory]
  T --> MJ[Double-integrator / MuJoCo simulation]
  MJ --> HV[Future Duckiedrone bench validation]
```

Frames are explicit. OpenCV camera is +x right, +y down, +z forward; body FLU
is +x forward, +y left, +z up; planning uses local ENU. The recovered
Duckiedrone controller-frame conversion remains unverified and blocked.

## Repository Structure

```text
config/             YAML settings
scripts/            executable tools and simulations
simulation/models/  MuJoCo F450 MJCF
simulation/worlds/  planner YAML and MuJoCo worlds
src/robotics_tools/robotics_tools/common/        frame-aware shared messages
src/robotics_core/            native planning, mapping, trajectories, tracking, and simulation
src/stereo_perception/        native stereo, visual odometry, and estimation
src/flight_mission/           Python mission orchestration
src/robotics_tools/robotics_tools/planning/      offline geometric A* tooling
src/robotics_tools/robotics_tools/trajectory/    offline stop-at-waypoint profiles
src/robotics_tools/robotics_tools/perception/    camera and calibration tooling
src/robotics_tools/robotics_tools/mapping/       offline world fixtures and inflation
src/robotics_tools/robotics_tools/simulation/    offline waypoint and MuJoCo runners
archive/                   recovered provenance snapshots
tests/              hardware-free tests
results/            generated metrics and figures
```

## Installation

Python 3.11+ is required.

```bash
conda env create -f environment.yml
conda activate robotics-drone
python scripts/setup_environment.py
```

Or use a virtual environment:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
```

In PyCharm, select that interpreter and use the repository root as the working
directory. Raspberry Pi dependencies and optional PX4 integrations remain separate.

## Quick Start

```bash
python scripts/run_planning_sim.py --planner astar
python scripts/run_mujoco_sim.py --planner astar --show-path
```

Headless Matplotlib figure:

```bash
MPLBACKEND=Agg python scripts/run_planning_sim.py --planner astar \
  --no-show --save benchmark_results/astar.png
```

RRT/RRT* remain reserved options but fail clearly until implemented.

## Configuration

- `planning.yaml`: planner, connectivity, heuristic, future RRT settings
- `mapping.yaml`: bounds, resolution, vehicle radius, safety margin, unknown policy
- `trajectory.yaml`: horizontal/vertical velocity, acceleration, update rate
- `simulation.yaml`: world, start/goal, perception mode
- `hand.yaml`: smoothing, dead zones, sensitivity, timeouts, goal limits
- `stereo.yaml`: cameras, valid depth interval, StereoSGBM settings
- `flight.yaml`: future flight envelope; hardware mode defaults false

## Motion Planning

World YAML creates a raw `VoxelMap`. Ground-truth simulations mark known empty
cells free; perception maps begin unknown. Inflated obstacles, start, and goal
use a common `MotionPlanner` boundary and local-ENU frame.

## Configuration Space

The F450 is approximated by a collision sphere. Obstacles are dilated by
`r_inflation = r_drone + r_safety`. Point planning through the complement of
inflated voxels is planning in `C_free`; inflated occupied space is `C_obs`.
`FREE`, `OCCUPIED`, and `UNKNOWN` remain distinct; unknown collides by default.

## A*

A* uses `f(n) = g(n) + h(n)`, admissible Euclidean `h`, exact 3-D neighbor
costs, and configurable 6/18/26 connectivity. It reports elapsed time and
expanded/generated nodes and exposes explored cells for visualization.

## Collision Checking

Outside-map positions collide. Point, segment, path, and trajectory checks are
implemented. Segment sampling includes endpoints and is denser than a voxel so
edges cannot jump through occupied cells. Start, goal, edges, and smoothed paths
are checked.

## Path Smoothing

Greedy line-of-sight shortcutting connects each waypoint to its farthest visible
successor. The entire shortened path is collision checked again.

## Trajectory Generation

A path is geometric; a trajectory adds position, velocity, acceleration, and
time. The initial generator uses continuously sampled linear segments with
bounded horizontal speed, vertical speed, and acceleration. Minimum-snap and
dynamics-aware generation remain future work.

## MuJoCo Simulation

MuJoCo is the interactive robotics simulator, not a PX4 replacement. Stage A
uses continuous kinematic trajectory following to unblock planning, hand,
stereo, mapping, and replanning integration. Stage B will later model mass,
inertia, gravity, rotor thrust `T_i = k_f * omega_i^2`, torque, and control.

The primitive model approximates a 0.45 m motor-to-motor frame, compact central
body, four arms/rotors, collision geometry, an obvious front marker, and a rigid
forward stereo pair. These are simulation approximations, not manufacturing
specifications.

## Hand Tracking

The hand subsystem adapts proven ECE 3161 ideas: normalized MediaPipe landmarks,
wrist-to-middle-MCP scale, MCP-based palm roll, EMA filtering, persisted
calibration, latest-frame capture, bounded mappings, and stale-input handling.
Its output is goal intent, never actuator commands.

## Hand Calibration

Calibration records neutral, left, right, up, down, and optional extension and
wrist ranges under `calibration_data/hand/`. Missing calibration produces an
actionable command rather than a low-level file error.

## Goal Mapping

Hand displacement is smoothed, dead-zoned, scaled, optionally inverted, and
saturated by goal-distance and altitude limits. Goal changes must exceed a
threshold and cooldown. Hand loss freezes updates and later requests hover.

## Stereo Vision

Real OpenCV cameras and simulated MuJoCo cameras share a synchronized frame
abstraction. Ground-truth and stereo-derived maps are explicit modes and must
never be misrepresented.

## Stereo Calibration

Real checkerboard calibration produces both intrinsics/distortions plus `R`,
`T`, essential/fundamental matrices, rectification/projection matrices, and `Q`.
Simulated cameras use known geometry through the same calibration API.

## Depth Estimation

StereoSGBM parameters live in `config/stereo.yaml`. Depth follows `Z = fB/d`.
Nonpositive/nonfinite disparity and out-of-range depth stay invalid and never
become zero-distance obstacles.

## Point Clouds

Valid depth is back-projected, filtered/downsampled, and explicitly transformed
camera → body FLU → local planning frame.

## Mapping

The local `VoxelMap` supports metric/index conversion, box insertion, point
updates, and separate raw/inflated copies. Stereo will update this existing map.

## Dynamic Replanning

The remaining trajectory is validated against map updates. An invalid route
causes hold, replanning from current state to the same goal, revalidation,
trajectory replacement, and recorded latency/count.

## PX4 SITL 

PX4 SITL/Gazebo will validate the flight-control boundary after the full MuJoCo
pipeline is stable. MuJoCo has no PX4 dependency.

```bash
python -m pytest -q
```

Tests avoid physical hardware. MuJoCo model loading and numerical progression
provide headless verification where GUI inspection is unavailable.

## Troubleshooting

- Missing `pytest`/`mujoco`: activate the environment and reinstall dependencies.
- Matplotlib cache unwritable: set `MPLCONFIGDIR` to a writable directory.
- No display: use Matplotlib `--no-show` and MuJoCo headless validation.
- Start/goal collision: inspect raw/inflated maps and the safety radius.
- Missing YAML: run from the repository root; custom paths must exist.
- Missing hand calibration: run `python scripts/calibrate_hand.py`.

## Project Status

Verified: types/transforms, voxel mapping/inflation, collision checks, 3-D A*,
shortcut smoothing, bounded trajectory generation, the Matplotlib planner,
MuJoCo F450 model loading, headless and launched-viewer kinematic execution, and
a synthetic hand-goal → A* → MuJoCo run. MediaPipe extraction, calibration, and
goal mapping are implemented and unit-tested; real webcam calibration/tracking
still requires an interactive validation session. Stereo and dynamic replanning
are not implemented. Later components are marked complete only after their
executable milestones pass.

