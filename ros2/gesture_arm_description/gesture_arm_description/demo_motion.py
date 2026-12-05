"""
demo_motion - Step 3 test: moves the arm through a few poses and opens/closes
the gripper, to prove the controllers work before hand control is added.

    ros2 run gesture_arm_description demo_motion
"""
import rclpy
from builtin_interfaces.msg import Duration
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

ARM_JOINTS = ["base_yaw", "shoulder", "elbow", "wrist_pitch", "wrist_roll"]
GRIP_JOINTS = ["finger_left", "finger_right"]

# (name, arm joint angles in rad, gripper closed?)
POSES = [
    ("home (straight up)", [0.0, 0.0, 0.0, 0.0, 0.0], False),
    ("reach forward",      [0.0, 0.8, 0.9, 0.9, 0.0], False),
    ("grab",               [0.0, 0.8, 0.9, 0.9, 0.0], True),
    ("lift + turn left",   [1.2, 0.3, 0.9, 0.9, 0.0], True),
    ("roll wrist",         [1.2, 0.3, 0.9, 0.9, 1.5], True),
    ("release",            [1.2, 0.3, 0.9, 0.9, 1.5], False),
    ("turn right",         [-1.2, 0.5, 1.0, 0.6, 0.0], False),
]
STEP_S = 3.0
GRIP_CLOSED = 0.03


class DemoMotion(Node):
    def __init__(self):
        super().__init__("demo_motion")
        self.arm_pub = self.create_publisher(
            JointTrajectory, "/arm_controller/joint_trajectory", 10)
        self.grip_pub = self.create_publisher(
            JointTrajectory, "/gripper_controller/joint_trajectory", 10)
        self.i = 0
        self.timer = self.create_timer(STEP_S, self.step)
        self.get_logger().info("Waiting for controllers...")

    def send(self, pub, joints, positions, seconds):
        msg = JointTrajectory()
        msg.joint_names = joints
        pt = JointTrajectoryPoint()
        pt.positions = [float(p) for p in positions]
        pt.time_from_start = Duration(sec=int(seconds),
                                      nanosec=int((seconds % 1) * 1e9))
        msg.points = [pt]
        pub.publish(msg)

    def step(self):
        if (self.arm_pub.get_subscription_count() == 0
                or self.grip_pub.get_subscription_count() == 0):
            self.get_logger().warn("Controllers not up yet - is sim.launch.py running?")
            return
        name, q, closed = POSES[self.i % len(POSES)]
        self.get_logger().info(f"Pose {self.i % len(POSES) + 1}/{len(POSES)}: {name}")
        self.send(self.arm_pub, ARM_JOINTS, q, STEP_S * 0.8)
        g = GRIP_CLOSED if closed else 0.0
        self.send(self.grip_pub, GRIP_JOINTS, [g, g], 0.8)
        self.i += 1


def main():
    rclpy.init()
    node = DemoMotion()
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
