# How it works

The mission node (`cleaning_robot_showcase/coverage_cleaner.py`) runs the steps in `order`
(default `hello, explore, tables, floor, home`). Each step only uses what the robot has sensed so far.

## 1. Mapping

- **SLAM Toolbox** (online, async) builds the occupancy map from the lidar.
  - In simulation the odometry comes straight from Gazebo and is exact, so SLAM uses it directly:
    `src/cleaning_robot_showcase/config/slam_params_sim.yaml` turns off scan matching and loop closure.
  - Scan matching with a forward-only lidar, during a spin in place, could rotate or double the map.
  - The real-robot settings (`cleaning_robot_navigation/config/mapper_params_online_async.yaml`)
    keep scan matching on.
- **explore_lite** (modified, `src/m-explore-ros2`):
  - It sends Nav2 to the most promising frontier.
  - The original goal hysteresis never matched, because it compared the frontier centroid with the
    middle point that goals are actually sent to. So the robot changed goal every cycle. Goals are now
    matched by distance and kept unless another frontier is 1.5x cheaper.
- **Leftovers:** explore_lite ignores frontiers under 1 m and goals it gave up on. A built-in
  explorer (`explorer.py`) does a second pass to finish those.
- **Freezing the map:** when mapping ends, the map is saved and SLAM is paused, so the map can't drift during cleaning.

## 2. Finding tables

The `surface_detector` node turns ZED depth points into table tops (`surfaces.py`).

- **Grid:** points are placed in the map frame in a 5 cm grid. Each cell keeps a **histogram of
  point heights in 1 cm bins**.
  - A cell is *flat* when at least 80% of its points lie within ±2 cm of one height.
  - An earlier version kept only the lowest and highest point per cell. One stray point (the arm
    passing over, a depth error at an edge) then spoiled the cell for good, and tables shrank or
    vanished the longer the robot watched.
- **Table tops:** neighbouring flat cells at one height between 0.38 and 1.12 m form a top.
  - Pieces at the same height that almost touch are joined.
  - A minimum-area rectangle is fitted. The flat cells must fill at least 55% of it, so smeared or
    joined-up junk is rejected.
- **Seats:** a top with a *backrest* along one long side, 0.25-0.9 m higher, is a seat and is skipped.
  - A backrest needs a horizontal top that the camera, mounted above it, looks down on.
  - A wall behind a sideboard only shows a vertical face, so it doesn't count as a backrest.
- **Objects on top:** cells with at least 3 points above the top are marked as objects (a TV, for
  example). Wiping keeps a margin around them.
- **The robot itself:** the base is removed with a box in `base_link`. The arm is removed along its
  links, using their live positions from TF.

**Where to look.** The camera only finds a top it has looked at, so after mapping the robot visits
every *furniture candidate* in the lidar map (`explorer.py`):

- Free-standing obstacles: groups of occupied cells, with table legs joined into one table.
- Furniture against a wall, which the lidar sees only from the front. The wall behind it is never
  seen, so it leaves a notch in the house outline. The outline is smoothed, the unknown space inside
  it counts as solid, and a 30 cm opening removes the thin walls but keeps the deeper furniture.

For each candidate it picks a reachable spot about 1.35 m away facing it, waits 4 s for camera
frames, and tries a second side if nothing was found.

## 3. Wiping

`table_wiping.py` and `kinematics.py` handle this.

1. **Parking spots** around the table: 0.46 m from the edge, every 0.48 m along each side, kept only
   if the robot fits there in the map.
2. At each spot: Nav2 drives to 0.35 m further back. The robot then lines up with the table edge using
   the lidar and creeps in until the front range is 0.10 m.
3. The **lift** goes to table height. An **IK solver built from the URDF** (scipy least squares)
   plans rows of strokes 6 cm apart over the part of the top the arm can reach.
4. Every move, including approach, strokes and retreat, is checked for collisions against the table and
   the objects on it.
5. After each move the mission waits until every joint is within 0.015 rad of its target. In Gazebo
   the controller reports success when the planned time is over, while the joints are still behind.
6. `coverage_tracker` paints what the sponge actually wiped (green in RViz). The run stops early
   once 98% is covered.

## 4. Floor coverage

`coverage.py` plans the floor.

- **Lanes:** back-and-forth lanes 0.45 m apart, for a 0.50 m cleaning head. They're planned in every
  room the robot can drive to. Lanes keep 0.66 m from obstacles so the robot can turn at the ends.
  At that margin doorways close up, so reachability is worked out with the driving clearance instead
  (0.45 m).
- **Edges:** wall-following loops at 0.45 m from obstacles cover the strip the lanes leave.
- Lanes are sent to Nav2 a few at a time (`goThroughPoses`), with the Regulated Pure Pursuit controller.
- A watchdog skips a goal when the robot makes no progress for a while (measured in simulation time).

## Timing

Every timeout in the mission uses **simulation time**. On a Jetson or a laptop without a GPU, Gazebo
runs slower than real time, and real-time timeouts were giving up on goals the robot would have reached.
