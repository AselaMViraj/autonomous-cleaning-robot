# Autonomous Cleaning Robot (ROS 2 simulation)

A home-cleaning robot that **maps an unknown apartment by itself, finds every table with a depth
camera, wipes each table top with a 6-DoF arm, then covers the entire floor**, with no
pre-programmed paths. It is built with ROS 2 Humble and Gazebo Fortress, and runs on a Jetson AGX Orin or an Ubuntu / WSL2 PC.

![Floor coverage, time-lapse]([https://github.com/user-attachments/assets/3b1aacc9-ad7e-4cf4-8b8d-73487762c7ec](https://github.com/AselaMViraj/autonomous-cleaning-robot/blob/main/docs/media/preview.mp4))

[![CI](https://github.com/AselaMViraj/autonomous-cleaning-robot/actions/workflows/tests.yml/badge.svg)](https://github.com/AselaMViraj/autonomous-cleaning-robot/actions/workflows/tests.yml)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-F58113)
![License: MIT](https://img.shields.io/badge/License-MIT-green)

> **Video:** the full run condensed to 2 minutes:https://github.com/user-attachments/assets/cc1df90b-8556-405a-98e1-7964994b1bdf



---

## What it does

| 1. Map | 2. Find tables | 3. Wipe tables | 4. Clean the floor |
|---|---|---|---|
| ![](docs/media/mapping.png) | ![](docs/media/finding_tables.png) | ![](docs/media/table_wiping.png) | ![](docs/media/final_run.png) |
| Frontier exploration (explore_lite) drives into unknown space while SLAM Toolbox builds the map. | The ZED depth camera visits every piece of furniture in the map, including furniture against walls, and finds flat table tops. Seats are recognised and skipped. | For each table: parks around it, lifts the arm to table height and wipes every reachable part of the top with collision-checked strokes. | Back-and-forth lanes in every room, then wall-following passes, then back to the start. |

Everything is decided at run time from the robot's own sensors. Nothing is hard-coded for this
apartment.

## The robot

| Part | In the simulation |
|---|---|
| Base | Differential drive, 0.77 x 0.75 m body, enclosure with front bumper |
| Arm | AgileX **PiPER** 6-DoF arm with gripper and sponge, on a **0-0.55 m prismatic lift** |
| Lidar | Unitree-style lidar, forward facing, 190° field of view |
| Depth camera | Stereolabs **ZED 2i** on the tower, 1.08 m high, pitched 30° down |
| Compute | Jetson AGX Orin (JetPack 6) or any Ubuntu 22.04 / WSL2 PC |

CAD (STL meshes and the SolidWorks URDF export) is in [`cad/`](cad).

## Quick start

Ubuntu 22.04 (or WSL2 on Windows, or JetPack 6 on a Jetson):

```bash
git clone https://github.com/AselaMViraj/autonomous-cleaning-robot.git ~/cleaning_robot
cd ~/cleaning_robot/setup && ./install_native.sh      # ROS 2 Humble, Gazebo Fortress, Nav2, ... + build
source /opt/ros/humble/setup.bash && source ~/cleaning_robot/install/setup.bash
ros2 launch cleaning_robot_showcase showcase.launch.py
```

Gazebo and RViz open, and the mission starts by itself. Docker, removal and Jetson tips are in
[`setup/README.md`](setup/README.md).

**On WSL2 or a PC without a GPU**, add this to `~/.bashrc` first:
```bash
export LIBGL_ALWAYS_SOFTWARE=1   # Gazebo's renderer crashes on the WSL GPU driver otherwise
export IGN_IP=127.0.0.1          # Gazebo and the terminal must find each other
export CLEANBOT_LITE=1           # lighter lidar and camera
```
Optional: `CLEANBOT_HEADLESS=1` runs without the Gazebo window, so you watch in RViz only (faster), and
`CLEANBOT_RENDER_ENGINE=ogre` falls back to the older renderer.

**Launch options:**
```bash
ros2 launch cleaning_robot_showcase showcase.launch.py \
    order:="[hello, explore, tables, floor, home]" explorer:=explore_lite rviz:=true auto_start:=true
```
`order` sets the mission steps (any subset, in any order). `explorer` is `explore_lite` or `builtin`.

## How it works

```mermaid
flowchart LR
  subgraph Sensors
    L[Lidar /scan] 
    Z[ZED depth /zed/points]
    O[Odometry]
  end
  L --> SLAM[SLAM Toolbox<br/>map + pose]
  O --> SLAM
  SLAM --> EX[explore_lite<br/>frontier goals]
  SLAM --> SD[surface_detector<br/>flat tops from depth]
  Z --> SD
  SD -->|/cleaning/surfaces| MC[coverage_cleaner<br/>mission]
  EX --> MC
  MC -->|goals| NAV[Nav2<br/>planner + RPP controller]
  MC -->|trajectories| ARM[lift + PiPER arm<br/>ros2_control]
  NAV --> BASE[diff-drive base]
  MC --> TR[coverage_tracker<br/>cleaned floor / wiped tops]
```

- **Mapping:** `explore_lite` picks frontiers (borders between known and unknown space), and Nav2
  drives there. It's followed by a second pass over small leftover frontiers. Once mapping is done the map is
  frozen, so it can't drift while cleaning.
- **Finding tables:** the depth points are stored in a 5 cm grid with a height histogram per cell.
  A table top is a region of cells that are mostly one height between 0.38 and 1.12 m. The robot's
  own arm is filtered out using its live joint positions. A candidate with a backrest beside it is a
  seat and gets skipped. Objects standing on a top (a TV, for example) are marked, so the arm keeps away from them.
  Furniture is found in the lidar map: free-standing obstacles, plus notches in the house outline for
  furniture against walls. The robot then drives to about 1.35 m from each one to look at it.
- **Wiping:** parking spots around the table are checked against the map. For each one, the lift is
  set to table height, an IK solver (built from the URDF) plans strokes over the reachable part of
  the top, and every move is collision-checked against the table and the objects on it.
- **Floor:** a boustrophedon (back-and-forth) planner covers every room the robot can drive to,
  then edge loops cover the strip along the walls.

Details and the design decisions behind them are in [`docs/how-it-works.md`](docs/how-it-works.md).

## Repository layout

```
src/
  cleaning_robot_showcase/     the autonomous mission: exploration, table finding, wiping, floor coverage (+ tests)
  cleaning_robot_description/  URDF/xacro: base, enclosure, lift, PiPER arm, lidar, ZED camera, ros2_control
  cleaning_robot_gazebo/       Gazebo launch, bridges, extra worlds (house, cafe, obstacles)
  cleaning_robot_navigation/   SLAM Toolbox and Nav2 configuration
  cleaning_robot_bringup/      top-level launch files and helper nodes (real-robot launch files kept for reference)
  m-explore-ros2/explore       explore_lite, modified (see its README)
cad/                           STL meshes and the SolidWorks URDF export
setup/                         one-command install/uninstall for Ubuntu / Jetson, and Docker
tools/                         camera switcher for recordings, video render kit
docs/                          how it works, troubleshooting, recording a demo
```

## Tests

The planning code (exploration, table detection, wiping coverage, floor coverage, arm poses) is
tested offline against a ray-cast model of the showcase apartment, with no ROS or Gazebo needed:

```bash
pip install numpy scipy pyyaml pillow pytest xacro
cd src/cleaning_robot_showcase && python3 -m pytest -q test
```

The tests run on every push (GitHub Actions). Among other things, they check that exploration
covers the apartment, that every table is found from the camera visits (including furniture against
walls, with seats skipped and the TV avoided), that wiping covers the reachable top, and that floor lanes cover
every room from any starting point.

## Status and roadmap

- [x] Full autonomous mission in simulation (Jetson AGX Orin, Ubuntu, WSL2)
- [ ] Real hardware: base motor drivers, lidar and ZED on the robot, arm calibration
- [ ] 3D map (RTAB-Map / ZED spatial mapping) and object recognition on the real camera
- [ ] Picking up clutter from the floor with the gripper

## More

- [Troubleshooting](docs/troubleshooting.md): WSL rendering, Gazebo not found, ROS not sourced, disk space on a Jetson
- [Recording a demo video](docs/recording-a-demo.md): automatic camera views, screen recording, render kit

## License

MIT, see [`LICENSE`](LICENSE). Third-party parts (explore_lite, Gazebo models) keep their own licences, listed in
[`THIRD_PARTY.md`](THIRD_PARTY.md).

**Author:** Asela Madhushanka ([github.com/AselaMViraj](https://github.com/AselaMViraj))
