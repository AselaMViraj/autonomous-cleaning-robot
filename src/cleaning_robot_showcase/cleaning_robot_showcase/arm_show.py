"""Lift + PiPER arm motions for the showcase, sent as joint trajectories to the
ros2_control controllers that Gazebo runs (arm_controller, gripper_controller).

Joint targets come from config/arm_poses.yaml (numeric IK done offline by
tools/gen_arm_poses.py), so no MoveIt is needed for the demo.
"""
import threading

import yaml
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def _dur(t):
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


class ArmShow:
    def __init__(self, node, poses_file):
        self.node = node
        with open(poses_file) as f:
            data = yaml.safe_load(f)
        self.joints = data["joints"]
        self.poses = data["poses"]
        self.sequences = data["sequences"]
        self.arm = ActionClient(node, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.grip = ActionClient(node, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")
        self.current = list(self.poses.get("home", self.poses["stow"]))
        self.measured = {}
        node.create_subscription(JointState, "/joint_states", self._js, qos_profile_sensor_data)

    def _js(self, msg):
        self.measured.update(zip(msg.name, msg.position))

    def _settle(self, target, timeout=3.0, tol=0.015, tol_lift=0.005):
        """Wait until every joint is at its target. The controller reports success when the planned
        time is over; in Gazebo the joints are still ~0.1 rad behind then, and the next move would
        start from there, cutting off the end of every stroke."""
        import rclpy
        clock = self.node.get_clock()
        end = clock.now().nanoseconds * 1e-9 + timeout
        while rclpy.ok():
            off = [abs(self.measured[n] - t) > (tol_lift if n == "arm_mount_joint" else tol)
                   for n, t in zip(self.joints, target) if n in self.measured]
            if off and not any(off):
                return True
            if clock.now().nanoseconds * 1e-9 > end:
                return False
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return False

    def _report(self, target):
        """Warn when a joint (above all the lift) did not get where it was sent."""
        bad = [f"{n} at {self.measured[n]:.3f} (wanted {t:.3f})" for n, t in zip(self.joints, target)
               if n in self.measured and abs(self.measured[n] - t) > (0.02 if n == "arm_mount_joint" else 0.08)]
        if bad:
            self.node.get_logger().warn("arm did not reach its target: " + ", ".join(bad))
    # ------------------------------------------------------------ low level
    def _send(self, client, names, points, timeout):
        if not client.wait_for_server(timeout_sec=10.0):
            self.node.get_logger().warn(f"{client._action_name} not available - is the controller spawned?")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = names
        t = 0.0
        for q, dt in points:
            t += dt
            goal.trajectory.points.append(JointTrajectoryPoint(positions=[float(v) for v in q], time_from_start=_dur(t)))
        done = threading.Event()
        box = {}

        def on_result(fut):
            box["ok"] = fut.result().result.error_code == 0
            done.set()

        def on_goal(fut):
            gh = fut.result()
            if not gh.accepted:
                done.set()
                return
            gh.get_result_async().add_done_callback(on_result)

        client.send_goal_async(goal).add_done_callback(on_goal)
        # the caller's executor (BasicNavigator spins itself) must process the callbacks
        import rclpy
        end = self.node.get_clock().now().nanoseconds * 1e-9 + t + timeout
        while not done.is_set() and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.node.get_clock().now().nanoseconds * 1e-9 > end:
                break
        return box.get("ok", False)

    def move(self, q, duration):
        ok = self._send(self.arm, self.joints, [(q, duration)], 5.0)
        self.current = list(q)
        self._settle(q)
        self._report(q)
        return ok

    def path(self, qs, dt, first_dt=2.5):
        pts = [(qs[0], first_dt)] + [(q, dt) for q in qs[1:]]
        ok = self._send(self.arm, self.joints, pts, 5.0)
        self.current = list(qs[-1])
        self._settle(qs[-1])
        self._report(qs[-1])
        return ok

    def gripper(self, opening_per_finger, duration=1.0):
        return self._send(self.grip, ["joint7", "joint8"], [([opening_per_finger, -opening_per_finger], duration)], 3.0)

    @staticmethod
    def _with_lift(q, lift):
        return [lift] + list(q[1:])

    # ------------------------------------------------------------ showcase moves
    def _folded(self):
        return all(abs(a - b) < 0.05 for a, b in zip(self.current[1:], self.poses["stow"][1:]))

    def lift_to(self, lift):
        """Fold the arm (upper arm up, gripper down - clear of the tower at any height), then move
        the lift. The lift never moves with the arm in any other pose."""
        if not self._folded():
            self.move(self._with_lift(self.poses["stow"], self.current[0]), 3.0)
        if abs(lift - self.current[0]) > 0.005:
            self.move(self._with_lift(self.poses["stow"], lift), max(2.0, abs(lift - self.current[0]) / 0.10))

    def stow(self):
        """Back to the PiPER home position (all joints 0, lift at the top)."""
        home = self.poses.get("home")
        if home is None:
            return self.lift_to(self.poses["stow"][0])
        self.lift_to(home[0])
        return self.move(home, 3.0)

    def hello(self):
        """Unfold, wave the wrist, fold back home."""
        self.gripper(0.03)
        hello = self.poses["hello"]
        self.lift_to(hello[0])
        self.move(hello, 2.5)
        wave = []
        for k in range(4):
            q = list(hello)
            q[1] = hello[1] + (0.35 if k % 2 == 0 else -0.35)       # joint1 swing
            q[6] = hello[6] + (0.6 if k % 2 == 0 else -0.6)         # wrist roll
            wave.append(q)
        wave.append(list(hello))
        self.path(wave, 1.2, first_dt=1.2)                           # slow enough not to rock the base
        return self.stow()

    def lift_for(self, name):
        """Arm folded (inside the robot outline), lift moved to the height for this surface.
        Done before driving up to the furniture, so nothing has to move up next to it."""
        return self.lift_to(self.sequences[name]["points"][0][0])

    def wipe(self, name, passes=1):
        """Unfold over the surface, wipe it in strokes, fold back (lift stays where it is).
        arm_poses.yaml: approach (stow -> hover, collision-checked), points (touch down + strokes),
        retreat (hover -> stow)."""
        seq = self.sequences[name]
        self.gripper(0.03)
        self.lift_for(name)
        for q in seq["approach"]:
            self.move(q, 2.5)
        for _ in range(passes):
            self.path(seq["points"], 0.45, first_dt=1.5)
        for q in seq["retreat"]:
            self.move(q, 2.0)
        return self.move(self._with_lift(self.poses["stow"], seq["points"][0][0]), 2.5)
