# GestureArm: hand-gesture teleoperation of a robot arm (ROS 2 + Gazebo)

Move your hand in front of a webcam and a simulated robot arm follows it. Pinch to grab a cube, open your hand to release it, and make a fist to freeze the arm.

```
 vision/ (Python venv)                     ROS 2 Humble
 ┌──────────────────────────┐   UDP/JSON   ┌───────────────────────────────────────────┐
 │ webcam → MediaPipe hands │ ───────────► │ udp_bridge → hand→workspace map → IK      │
 │ gestures + One Euro      │   localhost  │ → safety (deadman, limits) → ros2_control │
 │ filter (hand_tracker.py) │              │ → Gazebo arm + gripper → pick & place     │
 └──────────────────────────┘              │ metrics node (latency, success, time)     │
                                           └───────────────────────────────────────────┘
```

The vision code runs in its own Python virtual environment, apart from ROS, so MediaPipe/OpenCV and ROS 2 don't conflict over package versions. The two sides talk over UDP.

## Roadmap

- [x] **Phase 1: hand tracking.** MediaPipe HandLandmarker, gesture recognition, smoothing, UDP output
- [x] **Phase 2: ROS 2 bridge node** (`/hand/pose`, `/hand/grip`, `/hand/enabled`, `/hand/gesture`) with a watchdog
- [ ] Phase 3: 4-DOF arm + gripper (URDF/xacro) in Gazebo with ros2_control
- [ ] Phase 4: inverse kinematics, hand-to-workspace calibration, safety layer
- [ ] Phase 5: pick-and-place world, metrics (latency, success rate, task time), demo video

## Phase 1: hand tracker

Tested on Ubuntu 22.04, Python 3.10, MediaPipe 0.10.3x, and a 640×480 laptop webcam.

```bash
cd vision
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
python check_setup.py
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q   # 5 tests
python hand_tracker.py            # first run downloads the 7 MB model
```

`PYTEST_DISABLE_PLUGIN_AUTOLOAD=1` stops pytest from loading the ROS 2 pytest plugin when ROS is sourced in your shell.

To check the UDP stream, run `python udp_listener.py` in a second terminal.

| Gesture | Effect |
|---|---|
| Open hand, moving | Arm follows: left/right and up/down from palm position, reach from palm size (closer to the camera = further reach) |
| Pinch (thumb + index) | Close the gripper |
| Fist | Deadman: the arm holds still. Use it to reposition your hand |
| Hand tilt | Wrist roll (upright = 0 rad) |

### How it works

- **Landmarks:** the MediaPipe Tasks API `HandLandmarker` in VIDEO mode gives 21 hand points per frame. Current MediaPipe no longer includes the old `mp.solutions.hands` API.
- **Gestures** (`hand_features.py`): a finger counts as extended when its tip is clearly farther from the wrist than its knuckle, which works at any hand rotation. Pinch distance is divided by palm size, so it doesn't depend on how far the hand is from the camera.
- **Smoothing:** a One Euro filter on position, depth and roll. It removes jitter when the hand is still, with little lag when it moves fast.
- **Grip hysteresis:** the gripper closes when the pinch ratio drops below 0.35 and opens above 0.5, so it doesn't flicker on a borderline pinch.
- **Output:** one JSON packet per frame over UDP (`t, x, y, depth, roll, grip, enabled, gesture`).
- **Tests:** synthetic hands, so no camera is needed.

## Phase 2: ROS 2 bridge

The `ros2/gesture_arm_bridge` package (ament_python, ROS 2 Humble) contains the `udp_bridge` node. It receives the tracker's UDP packets and publishes them as ROS topics:

| Topic | Type | Meaning |
|---|---|---|
| `/hand/pose` | `geometry_msgs/PoseStamped` | x, y = palm position in the image (0–1), z = palm size (depth proxy), orientation = roll |
| `/hand/grip` | `std_msgs/Bool` | `true` = close the gripper |
| `/hand/enabled` | `std_msgs/Bool` | `false` = hold still (fist, no hand, or commands stopped) |
| `/hand/gesture` | `std_msgs/String` | open / pinch / fist / point / none |

- **Safety watchdog:** if no packet arrives for 0.3 s (parameter `timeout`), the node publishes `enabled=false`, so the arm never follows stale data.
- **Robust parsing:** malformed packets are counted and skipped, not allowed to crash the node. Image coordinates are clamped to 0–1.
- **Only the newest packet counts:** the socket is drained every cycle and only the latest command is published, so lag doesn't build up.

```bash
# build (the workspace lives outside this repo; colcon setup scripts can break on paths with spaces)
mkdir -p ~/gesture_arm_ws/src
ln -s "$PWD/ros2/gesture_arm_bridge" ~/gesture_arm_ws/src/
cd ~/gesture_arm_ws && colcon build --symlink-install && source install/setup.bash

ros2 run gesture_arm_bridge udp_bridge          # terminal 1
python vision/hand_tracker.py                   # terminal 2 (in the venv)
ros2 topic hz /hand/pose                        # terminal 3
```

## Author

Prithvi Singh Bhadoria, B.Tech Electronics & Telecommunication, MITS-DU Gwalior
