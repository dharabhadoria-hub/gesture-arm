"""
udp_bridge - Step 2. Receives hand commands from hand_tracker.py over UDP
and publishes them as ROS 2 topics:

  /hand/pose     geometry_msgs/PoseStamped  position.x = image x (0..1)
                                            position.y = image y (0..1)
                                            position.z = depth (palm size)
                                            orientation = roll about z
  /hand/grip     std_msgs/Bool              True = close gripper
  /hand/enabled  std_msgs/Bool              False = hold still (fist, no
                                            hand, or packets stopped)
  /hand/gesture  std_msgs/String            open / pinch / fist / point / none

Safety watchdog: if no packet arrives for `timeout` seconds, it publishes
enabled=False so the arm stops instead of following stale data.

Run:  ros2 run gesture_arm_bridge udp_bridge --ros-args -p port:=5005
"""
import socket
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String

from gesture_arm_bridge.packet import parse_packet, yaw_to_quaternion


class UdpBridge(Node):
    def __init__(self):
        super().__init__("udp_bridge")
        self.declare_parameter("port", 5005)
        self.declare_parameter("timeout", 0.3)
        self.declare_parameter("frame_id", "camera")
        port = self.get_parameter("port").value
        self.timeout = float(self.get_parameter("timeout").value)
        self.frame_id = self.get_parameter("frame_id").value

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("0.0.0.0", port))
        self.sock.setblocking(False)

        self.pub_pose = self.create_publisher(PoseStamped, "hand/pose", 10)
        self.pub_grip = self.create_publisher(Bool, "hand/grip", 10)
        self.pub_enabled = self.create_publisher(Bool, "hand/enabled", 10)
        self.pub_gesture = self.create_publisher(String, "hand/gesture", 10)

        self.last_rx = 0.0
        self.timed_out = True
        self.n_rx = self.n_bad = 0
        self.lag_sum = 0.0

        self.create_timer(0.005, self.poll)      # 200 Hz socket poll
        self.create_timer(0.05, self.watchdog)   # 20 Hz
        self.create_timer(2.0, self.report)
        self.get_logger().info(f"Listening for hand commands on UDP {port}")

    def poll(self):
        latest = None
        while True:  # drain the socket; only the newest packet matters
            try:
                data, _ = self.sock.recvfrom(4096)
            except BlockingIOError:
                break
            cmd = parse_packet(data)
            if cmd is None:
                self.n_bad += 1
            else:
                latest = cmd
        if latest is None:
            return
        now = time.time()
        self.last_rx = now
        self.n_rx += 1
        self.lag_sum += now - latest["t"]
        if self.timed_out:
            self.get_logger().info("Hand commands received")
            self.timed_out = False
        self.publish(latest)

    def publish(self, c):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = c["x"]
        msg.pose.position.y = c["y"]
        msg.pose.position.z = c["depth"]
        q = yaw_to_quaternion(c["roll"])
        (msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = q
        self.pub_pose.publish(msg)
        self.pub_grip.publish(Bool(data=c["grip"]))
        self.pub_enabled.publish(Bool(data=c["enabled"]))
        self.pub_gesture.publish(String(data=c["gesture"]))

    def watchdog(self):
        if time.time() - self.last_rx > self.timeout:
            if not self.timed_out:
                self.get_logger().warn(
                    f"No hand commands for {self.timeout}s - arm disabled")
                self.timed_out = True
            self.pub_enabled.publish(Bool(data=False))

    def report(self):
        if self.n_rx:
            self.get_logger().info(
                f"{self.n_rx / 2.0:.1f} Hz, avg lag "
                f"{1000 * self.lag_sum / self.n_rx:.1f} ms, bad packets {self.n_bad}")
        self.n_rx = 0
        self.lag_sum = 0.0


def main():
    rclpy.init()
    node = UdpBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
