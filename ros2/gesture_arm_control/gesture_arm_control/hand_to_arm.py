"""
hand_to_arm - Phase 4. Your hand drives the arm.

  /hand/pose, /hand/enabled, /hand/grip  (from udp_bridge)
        |
  hand -> workspace target (mapping.py, clamped to a safe box)
        |
  Cartesian rate limit (max_tcp_speed)  -> no sudden jumps
        |
  analytic IK (ik.py), gripper pointing down
        |
  joint rate limit (max_joint_speed)    -> smooth even near singular poses
        |
  /arm_controller/joint_trajectory, /gripper_controller/joint_trajectory

Safety: the arm holds still while enabled=False (fist, no hand, or the
bridge watchdog fired) and when hand data is older than stale_timeout.
It starts from the measured joint positions, so it never jumps at start-up.

Run (normally via teleop.launch.py):
    ros2 run gesture_arm_control hand_to_arm --ros-args --params-file teleop.yaml
"""
import math
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from gesture_arm_control.ik import JOINT_NAMES, LIMITS, fk, ik
from gesture_arm_control.mapping import (HandCalibration, Workspace,
                                         hand_to_target, limit_joint_step,
                                         limit_step)

GRIP_JOINTS = ["finger_left", "finger_right"]


def _duration(seconds):
    return Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))


class HandToArm(Node):
    def __init__(self):
        super().__init__("hand_to_arm")
        p = self.declare_parameter
        self.rate = p("rate", 30.0).value
        self.max_tcp_speed = p("max_tcp_speed", 0.30).value      # m/s
        self.max_joint_speed = p("max_joint_speed", 1.5).value   # rad/s
        self.stale_timeout = p("stale_timeout", 0.5).value       # s
        self.roll_gain = p("roll_gain", 1.0).value
        self.max_hand_roll = p("max_hand_roll", 1.2).value       # rad
        self.grip_closed = p("grip_closed", 0.03).value          # m
        self.ws = Workspace(
            x_min=p("ws_x_min", 0.18).value, x_max=p("ws_x_max", 0.38).value,
            y_min=p("ws_y_min", -0.22).value, y_max=p("ws_y_max", 0.22).value,
            z_min=p("ws_z_min", 0.03).value, z_max=p("ws_z_max", 0.35).value)
        self.cal = HandCalibration(
            img_x_min=p("img_x_min", 0.15).value, img_x_max=p("img_x_max", 0.85).value,
            img_y_min=p("img_y_min", 0.15).value, img_y_max=p("img_y_max", 0.85).value,
            depth_far=p("depth_far", 0.10).value, depth_near=p("depth_near", 0.22).value)

        self.q_meas = None          # latest measured joints
        self.q_cmd = None           # last commanded joints
        self.tcp_cmd = None         # rate-limited tcp target
        self.hand = None            # (x, y, depth, roll)
        self.hand_t = 0.0
        self.enabled = False
        self.grip_sent = None
        self.last_status = 0.0
        self.last_ik = None

        self.create_subscription(JointState, "/joint_states", self.on_joints, 10)
        self.create_subscription(PoseStamped, "/hand/pose", self.on_pose, 10)
        self.create_subscription(Bool, "/hand/enabled", self.on_enabled, 10)
        self.create_subscription(Bool, "/hand/grip", self.on_grip, 10)
        self.arm_pub = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.grip_pub = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.target_pub = self.create_publisher(PointStamped, "/arm/target", 10)
        self.create_timer(1.0 / self.rate, self.step)
        self.get_logger().info("hand_to_arm ready - waiting for /joint_states")

    # ------------------------------------------------------------ inputs
    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in JOINT_NAMES):
            first = self.q_meas is None
            self.q_meas = [pos[n] for n in JOINT_NAMES]
            if first:
                self.q_cmd = list(self.q_meas)
                # start from the nearest point inside the safe box: every
                # point in the (convex) box is IK-solvable, and the joint
                # speed limit makes the first move gentle
                self.tcp_cmd = self.ws.clamp(*fk(self.q_meas))
                self.get_logger().info("Got joint states - move your hand")

    def on_pose(self, msg):
        o = msg.pose.orientation
        roll = 2.0 * math.atan2(o.z, o.w)
        roll = (roll + math.pi) % (2 * math.pi) - math.pi
        self.hand = (msg.pose.position.x, msg.pose.position.y,
                     msg.pose.position.z, roll)
        self.hand_t = time.monotonic()

    def on_enabled(self, msg):
        if msg.data != self.enabled:
            self.get_logger().info("ARM ACTIVE" if msg.data else "ARM HOLD")
        self.enabled = msg.data

    def on_grip(self, msg):
        if self.grip_sent is msg.data:
            return
        traj = JointTrajectory()
        traj.joint_names = GRIP_JOINTS
        pt = JointTrajectoryPoint()
        g = self.grip_closed if msg.data else 0.0
        pt.positions = [g, g]
        pt.time_from_start = _duration(0.5)
        traj.points = [pt]
        self.grip_pub.publish(traj)
        self.grip_sent = msg.data
        self.get_logger().info("GRIP CLOSE" if msg.data else "GRIP OPEN")

    # ------------------------------------------------------------ control
    def step(self):
        if self.q_cmd is None or self.hand is None:
            return
        fresh = time.monotonic() - self.hand_t < self.stale_timeout
        if not (self.enabled and fresh):
            return  # hold: the controller keeps the last commanded pose

        dt = 1.0 / self.rate
        hx, hy, depth, hroll = self.hand
        target = hand_to_target(hx, hy, depth, self.cal, self.ws)
        self.tcp_cmd = limit_step(self.tcp_cmd, target, self.max_tcp_speed * dt)

        x, y, z = self.tcp_cmd
        yaw = math.atan2(y, x)
        hroll = max(-self.max_hand_roll, min(self.max_hand_roll, hroll))
        # wrist_roll = yaw + gain*roll keeps the fingers' world orientation
        # independent of base rotation: only your hand tilt turns them.
        lo, hi = LIMITS["wrist_roll"]
        roll_cmd = max(lo, min(hi, yaw + self.roll_gain * hroll))

        res = ik(x, y, z, roll=roll_cmd)
        if res is None:  # cannot happen inside the workspace; be safe anyway
            self.get_logger().warn(f"No IK solution for {self.tcp_cmd}", throttle_duration_sec=2.0)
            return
        self.last_ik = res
        self.q_cmd = limit_joint_step(self.q_cmd, res.q, self.max_joint_speed * dt)

        traj = JointTrajectory()
        traj.joint_names = JOINT_NAMES
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in self.q_cmd]
        pt.time_from_start = _duration(2.0 * dt)
        traj.points = [pt]
        self.arm_pub.publish(traj)

        tgt = PointStamped()
        tgt.header.stamp = self.get_clock().now().to_msg()
        tgt.header.frame_id = "base_link"
        tgt.point.x, tgt.point.y, tgt.point.z = target
        self.target_pub.publish(tgt)

        now = time.monotonic()
        if now - self.last_status > 1.0:
            self.last_status = now
            self.get_logger().info(
                f"target x={target[0]:.2f} y={target[1]:+.2f} z={target[2]:.2f} m | "
                f"tilt {math.degrees(math.pi - res.tool_angle):.0f} deg | "
                f"{'ok' if res.reached else 'OUT OF REACH (clamped)'}")


def main():
    rclpy.init()
    node = HandToArm()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
