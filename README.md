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
- [x] **Phase 3: 5-DOF arm + 2-finger gripper** (URDF/xacro) in Gazebo Classic with ros2_control
- [x] **Phase 4: hand drives the arm**: analytic IK, hand-to-workspace mapping, safety layer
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

## Phase 3: robot arm in Gazebo

The `ros2/gesture_arm_description` package contains the arm model, its controllers and the simulation launch file.

| Joint | Type | Range | Role |
|---|---|---|---|
| `base_yaw` | revolute (z) | ±180° | turn left/right |
| `shoulder` | revolute (y) | ±97° | lean forward/back |
| `elbow` | revolute (y) | ±143° | |
| `wrist_pitch` | revolute (y) | ±115° | keep the gripper level |
| `wrist_roll` | revolute (z) | ±180° | follows your hand tilt |
| `finger_left`, `finger_right` | prismatic | 0–3 cm | 7 cm open → 1 cm closed |

- **Size:** links are 0.25 m and 0.22 m long, and the arm reaches about 0.75 m. A `tcp` frame between the fingertips is the target point for the IK in Phase 4.
- **Controllers** (`ros2_control` via `gazebo_ros2_control`, 100 Hz): `joint_state_broadcaster`, `arm_controller` and `gripper_controller` (both `JointTrajectoryController`, position interface).
- **Launch order:** Gazebo → spawn the robot → joint state broadcaster → arm and gripper controllers. Each step waits for the previous one, so the controllers never start before the robot exists.
- **Tests:** the URDF and `controllers.yaml` must agree (every controlled joint exists and has ros2_control interfaces), and every moving link must have inertia, which Gazebo requires.

```bash
ln -s "$PWD/ros2/gesture_arm_description" ~/gesture_arm_ws/src/
cd ~/gesture_arm_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch gesture_arm_description sim.launch.py        # terminal 1
ros2 run gesture_arm_description demo_motion             # terminal 2
```

## Phase 4: your hand drives the arm

The `ros2/gesture_arm_control` package contains the `hand_to_arm` node:

```
/hand/pose → hand_to_target (safe box) → Cartesian speed limit → analytic IK → joint speed limit → arm_controller
/hand/grip → gripper_controller (sent only when the grip changes)
```

| Hand | Robot (you stand behind it, webcam facing you) |
|---|---|
| Move right / left | Gripper moves right / left (y) |
| Move up / down | Gripper moves up / down (z) |
| Move closer to the camera | Gripper reaches further (x) |
| Tilt | Gripper rotates (independent of base rotation) |
| Pinch / open | Gripper closes / opens |
| Fist | Arm freezes |

- **Analytic IK** (`ik.py`): base yaw plus a 2-link planar solution for shoulder and elbow, with the wrist keeping the gripper pointing straight down. For high or far targets the wrist would hit its ±115° limit, so the gripper tilts only as much as needed (at most 0.9 rad). Out-of-reach targets are pulled back to the nearest reachable point.
- **Verification:** forward kinematics matches PyBullet on the real URDF to 0.0000 mm over 500 random poses. All 729 grid targets in the workspace are reached exactly, with no self-collision.
- **Safe workspace:** the gripper tip stays in x 0.18–0.38 m, y ±0.22 m, z 0.03–0.35 m. The box is convex and IK-solvable everywhere, so every command is valid.
- **Safety layer:**
  - gripper speed limit 0.30 m/s, joint speed limit 1.5 rad/s
  - the arm holds still on a fist, with no hand, or when hand data is older than 0.5 s
  - it starts from the measured joint positions, so there's no jump at start-up
- **Tuning:** all limits and the hand calibration are in `config/teleop.yaml`.
- **Tests:** 7 unit tests (FK/IK round trip over the whole workspace, joint limits on 2000 random targets, mapping directions, rate limiters).

```bash
bash ros2/clean_sim.sh                                   # stop leftovers first
ros2 launch gesture_arm_control teleop.launch.py         # terminal 1: Gazebo + bridge + hand_to_arm
cd vision && source .venv/bin/activate && python hand_tracker.py   # terminal 2
```

## Author

Dhara Bhadoria, Postgraduate Scholar, IIT Gandhinagar, Gujarat
