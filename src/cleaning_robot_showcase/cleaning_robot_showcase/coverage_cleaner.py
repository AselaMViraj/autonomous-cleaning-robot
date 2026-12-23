#!/usr/bin/env python3
"""The whole autonomous cleaning run. Nothing is pre-programmed about the apartment: the robot maps
it, finds the tables with its depth camera and plans every path itself. Steps (parameter `order`):

  hello    lift up, unfold the PiPER, wave, fold back
  explore  map the area with SLAM: drive to the nearest unexplored edge of the map (frontier),
           look around, repeat until nothing reachable is left unexplored; then save the map
  tables   for every flat surface the depth camera found (surface_detector), park all around it
           and wipe every part of the top the arm can reach, row by row
  floor    plan back-and-forth lanes over all reachable floor, then drive along the walls and
           around furniture to get the strip next to them
  home     drive back to where the run started

Topics out: /cleaning/active (Bool), /cleaning/state (String), /cleaning/lanes (Marker),
            /cleaning/table_wiped (Marker: wiped parts of the table tops)
"""
import json
import math
import os
import subprocess
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from .arm_show import ArmShow
from .coverage import edge_loops, lane_poses, plan_coverage
from .explorer import furniture_candidates, next_goal, view_point
from .kinematics import ArmModel
from .table_wiping import APPROACH, TableCoverage, lift_for, move_is_clear, park_candidates, plan_strokes

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
BUMPER_STOP = 0.10        # stop driving in when the front lidar reads this (bumper ~4 cm from the furniture)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class CoverageCleaner(BasicNavigator):
    def __init__(self):
        super().__init__(node_name="coverage_cleaner")
        self.declare_parameter("robot_radius", 0.66)       # lane ends far enough from walls to turn
        self.declare_parameter("edge_half_width", 0.45)    # wall-following distance (robot half width + margin)
        self.declare_parameter("lane_width", 0.45)         # cleaning head 0.50 m wide -> 5 cm overlap
        self.declare_parameter("lanes_per_request", 6)
        self.declare_parameter("min_lane", 0.8)            # skip lanes shorter than this (the edge pass gets them)
        self.declare_parameter("explorer", "explore_lite")  # explore_lite (m-explore-ros2 in this repo) | builtin
        self.declare_parameter("explore_timeout", 1200.0)  # s
        self.declare_parameter("explore_look_around", False)  # builtin explorer: full turn at every goal
        self.declare_parameter("explore_planner_frequency", 0.2)  # explore_lite re-picks its frontier every 5 s
        self.declare_parameter("inspect_furniture", True)  # visit every furniture-like obstacle with the camera
        self.declare_parameter("freeze_map", True)         # stop SLAM updates once mapped (no drift while cleaning)
        self.declare_parameter("min_table_area", 0.15)     # m2
        self.declare_parameter("save_map", "showcase_map")  # name for slam_toolbox's save_map ("" = don't)
        self.declare_parameter("start_delay", 3.0)
        self.declare_parameter("return_home", True)
        self.declare_parameter("order", ["hello", "explore", "tables", "floor", "home"])
        self.declare_parameter("arm_poses", os.path.join(get_package_share_directory("cleaning_robot_showcase"),
                                                         "config", "arm_poses.yaml"))
        self.arm = ArmShow(self, self.get_parameter("arm_poses").value)
        self.pub_cmd = self.create_publisher(Twist, "/cmd_vel", 10)
        self.pub_active = self.create_publisher(Bool, "/cleaning/active", LATCHED)
        self.pub_state = self.create_publisher(String, "/cleaning/state", LATCHED)
        self.pub_lanes = self.create_publisher(Marker, "/cleaning/lanes", LATCHED)
        self.pub_wiped = self.create_publisher(Marker, "/cleaning/table_wiped", LATCHED)
        self.tf = Buffer()
        # TF and sensor callbacks on a helper node with its own thread: BasicNavigator spins this
        # node itself while waiting for Nav2, so callbacks here would otherwise stall
        self._tf_node = rclpy.create_node("coverage_cleaner_tf", parameter_overrides=[
            Parameter("use_sim_time", value=self.get_parameter("use_sim_time").value)])
        self.map = None
        self.surfaces = []
        self.model = None
        self.front_range = float("inf")      # closest lidar return within +-12 deg of straight ahead
        self.front_points = []
        self._tf_node.create_subscription(OccupancyGrid, "/map", self._map_cb, LATCHED)
        self._tf_node.create_subscription(String, "/cleaning/surfaces", self._surf_cb, LATCHED)
        self._tf_node.create_subscription(String, "/robot_description", self._urdf_cb, LATCHED)
        self._tf_node.create_subscription(LaserScan, "/scan", self._scan_cb, qos_profile_sensor_data)
        self.tfl = TransformListener(self.tf, self._tf_node, spin_thread=True)

    # ------------------------------------------------------------------ inputs
    def _scan_cb(self, msg):
        best, pts = float("inf"), []
        for i, r in enumerate(msg.ranges):
            a = msg.angle_min + i * msg.angle_increment
            if not msg.range_min < r < msg.range_max:
                continue
            if abs(a) < 0.21:
                best = min(best, r)
            if abs(a) < 0.6 and r < 1.5:
                pts.append((r * math.cos(a), r * math.sin(a)))
        self.front_range, self.front_points = best, pts

    def _map_cb(self, msg):
        self.map = msg

    def _surf_cb(self, msg):
        try:
            self.surfaces = json.loads(msg.data)
        except ValueError:
            pass

    def _urdf_cb(self, msg):
        if self.model is None:
            try:
                self.model = ArmModel(msg.data)
            except Exception as e:  # noqa: BLE001
                self.warn(f"could not read the arm from robot_description: {e}")

    def grid(self):
        m = self.map
        g = np.asarray(m.data, dtype=np.int16).reshape(m.info.height, m.info.width)
        return g, m.info.resolution, (m.info.origin.position.x, m.info.origin.position.y)

    # ------------------------------------------------------------------ helpers
    def wait_nav2_active(self, nodes=("controller_server", "planner_server", "bt_navigator")):
        """Like BasicNavigator.waitUntilNav2Active, but every state query has a timeout and is retried:
        on a busy Jetson a lifecycle reply can get lost, and the library call then waits forever."""
        from lifecycle_msgs.srv import GetState
        for name in nodes:
            cli = self.create_client(GetState, f"/{name}/get_state")
            while rclpy.ok():
                if not cli.wait_for_service(timeout_sec=2.0):
                    self.info(f"waiting for {name}")
                    continue
                fut = cli.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
                if fut.done() and fut.result() is not None and fut.result().current_state.label == "active":
                    break
                if not fut.done():
                    fut.cancel()
                time.sleep(1.0)
            self.destroy_client(cli)
        self.info("Nav2 is ready")

    def now(self):
        """Simulation time in seconds (falls back to wall time until /clock arrives). Gazebo on a
        Jetson often runs slower than real time, so every timeout here is in simulation seconds."""
        t = self._tf_node.get_clock().now().nanoseconds * 1e-9
        return t if t > 0 else time.time()

    def say(self, text):
        self.info(text)
        self.pub_state.publish(String(data=text))

    def pose(self, frame="map", wait=10.0):
        """Latest robot pose. Retries for a while: right after start-up (or when SLAM resets its
        buffer) the transform can be briefly unavailable."""
        # wait in simulation time (a slow PC runs the simulation far slower than real time, and the
        # odometry may need a few simulated seconds to catch up with SLAM), but at least a minute
        sim_end, wall_end = self.now() + wait, time.time() + max(wait, 60.0)
        while True:
            try:
                t = self.tf.lookup_transform(frame, "base_link", Time(), timeout=Duration(seconds=0.5))
                return t.transform.translation.x, t.transform.translation.y, yaw_of(t.transform.rotation)
            except Exception:  # noqa: BLE001
                if self.now() > sim_end and time.time() > wall_end:
                    raise
                time.sleep(0.2)

    def stamped(self, x, y, yaw):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return p

    def publish_lanes(self, segments, colour=(1.0, 0.55, 0.1)):
        m = Marker(type=Marker.LINE_LIST, ns="lanes", id=0, action=Marker.ADD)
        m.header.frame_id = "map"
        m.scale.x = 0.03
        m.color = ColorRGBA(r=colour[0], g=colour[1], b=colour[2], a=0.9)
        m.pose.orientation.w = 1.0
        for (x0, y0), (x1, y1) in segments:
            m.points += [Point(x=float(x0), y=float(y0), z=0.02), Point(x=float(x1), y=float(y1), z=0.02)]
        self.pub_lanes.publish(m)

    def wait_task(self, stuck_after=45.0, timeout=None):
        """Wait for the Nav2 task. If the robot hasn't moved 15 cm for `stuck_after` seconds (e.g. Nav2
        keeps spinning in a recovery loop), cancel it so the mission carries on with the next step."""
        last_pos, last_move, t0 = None, self.now(), self.now()
        while not self.isTaskComplete():
            time.sleep(0.2)
            if timeout is not None and self.now() - t0 > timeout:
                self.cancelTask()
                return False
            try:
                x, y, _ = self.pose()
            except Exception:  # noqa: BLE001
                continue
            if last_pos is None or math.dist((x, y), last_pos) > 0.15:
                last_pos, last_move = (x, y), self.now()
            elif self.now() - last_move > stuck_after:
                self.warn(f"no progress for {stuck_after:.0f} s at ({x:.2f}, {y:.2f}) - skipping this goal")
                self.cancelTask()
                return False
        return self.getResult() == TaskResult.SUCCEEDED

    def drive_straight(self, distance, speed=0.08, stop_range=None):
        """Slow straight move measured on odometry. Forward moves stop early when the front lidar
        reads stop_range. Returns the distance driven."""
        x0, y0, _ = self.pose("odom")
        sign = 1.0 if distance > 0 else -1.0
        tw, done = Twist(), 0.0
        t_end = self.now() + abs(distance) / speed * 3 + 5.0
        while self.now() < t_end:
            x, y, _ = self.pose("odom")
            done = math.dist((x, y), (x0, y0))
            if done >= abs(distance) or (sign > 0 and stop_range is not None and self.front_range <= stop_range):
                break
            tw.linear.x = sign * speed
            self.pub_cmd.publish(tw)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        time.sleep(0.5)
        return done

    def rotate_by(self, angle, max_w=0.4):
        """Turn in place by `angle` (rad), measured on odometry."""
        _, _, y0 = self.pose("odom")
        turned, last = 0.0, y0
        t_end = self.now() + abs(angle) / 0.05 + 10.0
        tw = Twist()
        while self.now() < t_end:
            _, _, y = self.pose("odom")
            turned += math.atan2(math.sin(y - last), math.cos(y - last))
            last = y
            err = angle - turned
            if abs(err) < 0.01:
                break
            tw.angular.z = math.copysign(min(max_w, max(0.06, 1.2 * abs(err))), err)
            self.pub_cmd.publish(tw)
            time.sleep(0.05)
        self.pub_cmd.publish(Twist())
        time.sleep(0.4)

    def face_angle(self):
        """Angle of the furniture face's normal seen by the front lidar (0 = square to it), or None."""
        if not math.isfinite(self.front_range) or len(self.front_points) < 15:
            return None
        pts = np.array(self.front_points)
        near = pts[np.abs(pts[:, 0] - self.front_range) < 0.12]
        if len(near) < 10 or np.ptp(near[:, 1]) < 0.25:
            return None
        m, _ = np.polyfit(near[:, 1], near[:, 0], 1)
        return -math.atan(m)

    # ------------------------------------------------------------------ explore
    def map_contains_robot(self):
        m = self.map
        x, y, _ = self.pose()
        ox, oy = m.info.origin.position.x, m.info.origin.position.y
        return ox + 0.5 < x < ox + m.info.width * m.info.resolution - 0.5 and \
            oy + 0.5 < y < oy + m.info.height * m.info.resolution - 0.5

    def look_around(self):
        """Full turn on the spot (the lidar only sees forward, the camera sees the tables)."""
        for _ in range(4):
            self.rotate_by(math.pi / 2)

    def initial_turns(self):
        """The first map only holds what the forward lidar saw: turn until the map is all around the
        robot, otherwise Nav2 can't plan from where it stands (and explorers find no frontier)."""
        for _ in range(3):
            self.look_around()
            time.sleep(2.0)                              # SLAM publishes the map once a second
            if self.map_contains_robot():
                break

    def explore(self):
        if self.get_parameter("explorer").value == "explore_lite":
            self.explore_lite()                          # does its own 360 deg spin first
            # explore_lite ignores frontiers under 1 m and goals it gave up on: finish those here
            self.say("Checking for unexplored corners")
            self.explore_builtin(timeout=600.0, retries=1)
        else:
            self.initial_turns()
            self.explore_builtin()
        if self.get_parameter("inspect_furniture").value:
            self.inspect_furniture()
        grid, res, _ = self.grid()
        self.say(f"Map finished: {float(((grid >= 0) & (grid < 50)).sum()) * res * res:.0f} m2 of free floor, "
                 f"{len(self.usable_surfaces())} surfaces to wipe")
        for s in self.surfaces:
            kind = "seat, skipped" if s.get("seat") else ("too small, skipped" if s not in self.usable_surfaces() else "to wipe")
            self.info(f"  surface at ({s['center'][0]:.1f}, {s['center'][1]:.1f}): {s['size'][0]:.2f} x "
                      f"{s['size'][1]:.2f} m, {s['height']:.2f} m high - {kind}")
        self.save_map()
        if self.get_parameter("freeze_map").value:
            self.freeze_map()

    def freeze_map(self):
        """Stop SLAM adding scans: the map stays as mapped and map->odom stays fixed, so the map can't
        shift during cleaning (in the sim odometry is exact; on the robot use localization mode)."""
        try:
            from slam_toolbox.srv import Pause
        except ImportError:
            return
        cli = self.create_client(Pause, "/slam_toolbox/pause_new_measurements")
        if not cli.wait_for_service(timeout_sec=3.0):
            self.warn("slam_toolbox pause service not available - map stays live")
            return
        fut = cli.call_async(Pause.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        self.say("Map frozen for cleaning")

    def inspect_furniture(self):
        """The camera only finds a table top it has looked at. Drive to every furniture-like obstacle
        in the lidar map that no surface has been found for yet and look at it."""
        grid, res, org = self.grid()
        cands = furniture_candidates(grid, res, org)
        x, y, _ = self.pose()
        cands.sort(key=lambda c: math.dist(c[:2], (x, y)))
        todo = [c for c in cands if not any(math.dist(c[:2], s["center"]) < 1.0 for s in self.surfaces)]
        self.say(f"Looking at furniture: {len(cands)} candidates, {len(todo)} not seen by the camera yet")
        seen = []
        while todo:
            x, y, _ = self.pose()
            todo.sort(key=lambda c: math.dist(c[:2], (x, y)))
            c = todo.pop(0)
            if any(math.dist(c[:2], s["center"]) < 1.0 for s in self.surfaces) or \
                    any(math.dist(c[:2], v) < 0.8 for v in seen):
                continue
            tried = []
            for attempt in range(2):                     # a second side if the first view finds nothing
                grid, res, org = self.grid()
                vp = view_point(grid, res, org, self.pose()[:2], c[:2], avoid=tried)
                if vp is None:
                    self.warn(f"furniture at ({c[0]:.1f}, {c[1]:.1f}): no reachable viewing spot")
                    break
                tried.append(vp[:2])
                self.goToPose(self.stamped(*vp))
                if not self.wait_task(stuck_after=30.0, timeout=120.0):
                    self.warn(f"furniture at ({c[0]:.1f}, {c[1]:.1f}): couldn't reach viewing spot "
                              f"({vp[0]:.1f}, {vp[1]:.1f})")
                    continue
                t = self.now() + 4.0                     # a few camera frames
                while self.now() < t:
                    time.sleep(0.2)
                found = [s for s in self.surfaces if math.dist(c[:2], s["center"]) < 1.0]
                if found:
                    seen.append(c[:2])
                    for s in found:
                        self.say(f"furniture at ({c[0]:.1f}, {c[1]:.1f}): {'seat' if s.get('seat') else 'table'} "
                                 f"{s['size'][0]:.2f} x {s['size'][1]:.2f} m at {s['height']:.2f} m")
                    break
                self.warn(f"furniture at ({c[0]:.1f}, {c[1]:.1f}): no flat top seen from "
                          f"({vp[0]:.1f}, {vp[1]:.1f})")

    def explore_lite(self):
        """Mapping with the repo's explore_lite (m-explore-ros2): it spins once, then keeps sending
        Nav2 goals to the best frontier and stops by itself when none is left."""
        self.say("Mapping the area (explore_lite)")
        params = os.path.join(get_package_share_directory("cleaning_robot_navigation"), "config", "explore_params.yaml")
        cmd = ["ros2", "run", "explore_lite", "explore", "--ros-args", "-r", "__node:=explore_node",
               "--params-file", params, "-p", "use_sim_time:=true", "-p", "return_to_init:=false",
               "-p", f"planner_frequency:={self.get_parameter('explore_planner_frequency').value}"]
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        done = threading.Event()

        def read():
            for line in proc.stdout:
                line = line.rstrip()
                if "Found" in line or "frontier" in line.lower() or "stopp" in line.lower() or "Spin" in line:
                    self.info("[explore_lite] " + line.split("]: ")[-1])
                if "No frontiers found" in line or "Exploration stopped" in line:
                    done.set()
            done.set()
        threading.Thread(target=read, daemon=True).start()
        t0 = self.now()
        while rclpy.ok() and not done.wait(1.0):
            if self.now() - t0 > self.get_parameter("explore_timeout").value:
                self.warn("exploration time limit reached")
                break
        proc.terminate()
        try:
            proc.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            proc.kill()
        self.cancelTask()

    def explore_builtin(self, timeout=None, retries=3):
        self.say("Mapping the area")
        timeout = timeout or self.get_parameter("explore_timeout").value
        t0, blacklist, goals, misses = self.now(), [], 0, 0
        while rclpy.ok() and self.now() - t0 < timeout:
            grid, res, org = self.grid()
            x, y, _ = self.pose()
            g = next_goal(grid, res, org, (x, y), blacklist=blacklist)
            if g is None:
                misses += 1                              # make sure: the map may just not be updated yet
                if misses >= retries:
                    break
                self.look_around()
                time.sleep(2.0)
                continue
            misses = 0
            goal, frontier = g
            blacklist.append(frontier)
            goals += 1
            self.say(f"Exploring: frontier {goals} at ({frontier[0]:.1f}, {frontier[1]:.1f})")
            self.goToPose(self.stamped(*goal))
            self.wait_task(stuck_after=30.0, timeout=180.0)
            if self.get_parameter("explore_look_around").value:
                self.look_around()
        self.info(f"explored {goals} frontiers")

    def save_map(self):
        name = self.get_parameter("save_map").value
        if not name:
            return
        try:
            from slam_toolbox.srv import SaveMap
            from std_msgs.msg import String as Str
        except ImportError:
            return
        cli = self.create_client(SaveMap, "/slam_toolbox/save_map")
        if not cli.wait_for_service(timeout_sec=3.0):
            return
        req = SaveMap.Request()
        req.name = Str(data=os.path.join(os.path.expanduser("~"), name))
        fut = cli.call_async(req)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        self.info(f"map saved as ~/{name}.pgm/.yaml")

    # ------------------------------------------------------------------ tables
    def usable_surfaces(self):
        a_min = self.get_parameter("min_table_area").value
        return [s for s in self.surfaces if not s.get("seat") and s["area"] >= a_min]

    def publish_wiped(self, coverages):
        m = Marker(type=Marker.CUBE_LIST, ns="wiped", id=0, action=Marker.ADD)
        m.header.frame_id = "map"
        m.scale.x = m.scale.y = 0.04
        m.scale.z = 0.006
        m.pose.orientation.w = 1.0
        m.color = ColorRGBA(r=0.2, g=0.9, b=0.4, a=0.85)
        for cov in coverages:
            s = cov.s
            ca, sa = math.cos(s["yaw"]), math.sin(s["yaw"])
            rr, cc = np.nonzero(cov.done[::2, ::2])
            for r, c in zip(rr, cc):
                u = (2 * c + 1) * cov.cell - s["size"][0] / 2
                v = (2 * r + 1) * cov.cell - s["size"][1] / 2
                m.points.append(Point(x=s["center"][0] + ca * u - sa * v, y=s["center"][1] + sa * u + ca * v,
                                      z=s["height"] + 0.005))
        self.pub_wiped.publish(m)

    def wipe_tables(self):
        if self.model is None:
            self.warn("no robot_description - can't plan arm motions, skipping the tables")
            return
        todo = self.usable_surfaces()
        if not todo:
            self.say("No tables found")
            return
        done = []
        x, y, _ = self.pose()
        while todo:
            todo.sort(key=lambda s: math.dist(s["center"], (x, y)))
            s = todo.pop(0)
            cov = TableCoverage(s)
            done.append(cov)
            self.wipe_table(s, cov, done)
            self.arm.stow()
            x, y, _ = self.pose()
            self.say(f"Table at ({s['center'][0]:.1f}, {s['center'][1]:.1f}), {s['height']:.2f} m high: "
                     f"{cov.percent():.0f}% wiped")

    def wipe_table(self, s, cov, all_cov):
        grid, res, org = self.grid()
        parks = park_candidates(s, grid, res, org)
        self.say(f"Table {s['size'][0]:.2f} x {s['size'][1]:.2f} m at {s['height']:.2f} m: {len(parks)} parking spots")
        x, y, _ = self.pose()
        while parks:
            parks.sort(key=lambda p: math.dist(p[3][:2], (x, y)))
            _, _, park, stand = parks.pop(0)
            if cov.percent() > 98:
                break
            self.goToPose(self.stamped(*stand))
            if not self.wait_task(stuck_after=30.0, timeout=150.0):
                continue
            time.sleep(1.0)
            _, _, yaw = self.pose()
            self.rotate_by(math.atan2(math.sin(park[2] - yaw), math.cos(park[2] - yaw)))
            a = self.face_angle()
            if a is not None and abs(a) < 0.2:
                self.rotate_by(a)
            self.arm.lift_to(lift_for(s["height"]))         # rest pose is above the top at this height
            driven = self.drive_straight(APPROACH + 0.05, stop_range=BUMPER_STOP)
            plan = plan_strokes(self.model, s, self.pose(), cov, self.arm.current)
            if plan is not None:
                rest = [plan["lift"]] + list(self.arm.poses["stow"][1:])
                if move_is_clear(self.model, rest, plan["via_in"], s["height"], plan["edge_x"]):
                    self.arm.gripper(0.03)
                    self.arm.move(plan["via_in"], 2.5)
                    self.arm.move(plan["hover_in"], 1.5)
                    self.arm.path(plan["points"], 0.5, first_dt=1.2)    # slower stroke: less lag in Gazebo
                    self.arm.move(plan["hover_out"], 1.2)
                    self.arm.move(plan["via_out"], 1.5)
                    self.arm.move(rest, 2.5)
                    cov.wipe(plan["xy"])
                    self.publish_wiped(all_cov)
            self.drive_straight(-driven)
            x, y, _ = self.pose()

    # ------------------------------------------------------------------ floor
    def drive_poses(self, poses, label, per=12):
        for k in range(0, len(poses), per):
            chunk = [self.stamped(*p) for p in poses[k:k + per]]
            self.say(f"{label} {k // per + 1}/{math.ceil(len(poses) / per)}")
            self.goThroughPoses(chunk)
            if not self.wait_task():
                self.warn("part of this path was not reachable, continuing")

    def clean_floor(self):
        grid, res, org = self.grid()
        x, y, _ = self.pose()
        lanes, _ = plan_coverage(grid, res, org, (x, y), self.get_parameter("robot_radius").value,
                                 self.get_parameter("lane_width").value,
                                 min_segment=self.get_parameter("min_lane").value,
                                 drive_radius=self.get_parameter("edge_half_width").value)
        loops = edge_loops(grid, res, org, lanes[-1][1] if lanes else (x, y),
                           half_width=self.get_parameter("edge_half_width").value)
        edges = [(a[:2], b[:2]) for lp in loops for a, b in zip(lp[:-1], lp[1:])]
        self.publish_lanes(list(lanes) + edges)
        length = sum(math.dist(a, b) for a, b in lanes) + sum(math.dist(a, b) for a, b in edges)
        self.say(f"Floor: {len(lanes)} lanes + {len(loops)} wall-following passes, {length:.0f} m")
        self.pub_active.publish(Bool(data=True))
        if lanes:
            self.drive_poses(lane_poses(lanes), "Cleaning lanes",
                             per=2 * self.get_parameter("lanes_per_request").value)
        for i, lp in enumerate(loops):
            self.drive_poses(lp, f"Along the walls, pass {i + 1}/{len(loops)}:", per=10)
        self.pub_active.publish(Bool(data=False))

    # ------------------------------------------------------------------ run
    def run(self):
        self.pub_active.publish(Bool(data=False))
        self.say("Waiting for Nav2 and SLAM")
        self.wait_nav2_active()
        while rclpy.ok() and (self.map is None or self.model is None):
            time.sleep(0.5)
        time.sleep(self.get_parameter("start_delay").value)
        home = self.pose()
        self.arm.stow()
        for step in self.get_parameter("order").value:
            if step == "hello":
                self.say("Hello!")
                self.arm.hello()
            elif step == "explore":
                self.explore()
            elif step == "tables":
                self.wipe_tables()
            elif step == "floor":
                self.clean_floor()
            elif step == "home" and self.get_parameter("return_home").value:
                self.say("Returning to the start")
                self.goToPose(self.stamped(*home))
                self.wait_task()
        self.say("Cleaning run complete")


def main():
    rclpy.init()
    node = CoverageCleaner()
    try:
        node.run()
        while rclpy.ok():                     # keep latched topics alive for RViz
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        node.cancelTask()
        node.pub_active.publish(Bool(data=False))
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
