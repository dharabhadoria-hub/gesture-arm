# GestureArm: hand-gesture teleoperation of a robot arm (ROS 2 + Gazebo)

Move your hand in front of a webcam and a simulated robot arm follows it. Pinch to grab a cube, open your hand to release it, and make a fist to freeze the arm.

```
 WINDOWS                                   WSL2 (Ubuntu 24.04)
 ┌──────────────────────────┐   UDP/JSON   ┌───────────────────────────────────────────┐
 │ webcam → MediaPipe hands │ ───────────► │ udp_bridge → hand→workspace map → IK      │
 │ gestures + One Euro      │   ~30 Hz     │ → safety (deadman, limits) → ros2_control │
 │ filter (hand_tracker.py) │              │ → Gazebo arm + gripper → pick & place     │
 └──────────────────────────┘              │ metrics node (latency, success, time)     │
                                           └───────────────────────────────────────────┘
```

The vision code runs on Windows because using a webcam from inside WSL2 is unreliable. ROS 2 and Gazebo run in WSL2, and UDP connects the two sides.

## Step 1: hand tracker (Windows)

```powershell
cd windows_side
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
python check_setup.py          # paste the output back
python -m pytest -q            # 4 tests should pass
python hand_tracker.py         # first run downloads the 7 MB model
```

To check the commands arrive, run `python udp_listener.py` in a second terminal. It should show about 30 Hz. Pinch and the listener shows `grip=C`. Make a fist and it shows `en=0`.

| Gesture | Effect |
|---|---|
| Open hand, moving | Arm follows: left/right and up/down from palm position, reach from hand size (closer to the camera = further reach) |
| Pinch (thumb + index) | Close the gripper |
| Fist | Deadman: the arm holds still. Use it to reposition your hand |
| Hand rotation | Wrist roll |

Note: `hand_tracker.py` uses MediaPipe's **Tasks API**. Current MediaPipe (0.10.3x) no longer includes the old `mp.solutions.hands` API that most tutorials use.
