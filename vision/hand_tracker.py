"""
hand_tracker.py - Step 1 of the Gesture-Controlled Robot Arm project.

Runs in its own Python venv, separate from ROS 2, so MediaPipe/OpenCV and
ROS don't conflict over package versions. ROS receives commands over UDP.

  webcam -> MediaPipe HandLandmarker -> gestures + One Euro smoothing
         -> JSON over UDP (default 127.0.0.1:5005) -> ROS 2 bridge (Step 3)

Usage:
    python hand_tracker.py                    # webcam 0, send to localhost
    python hand_tracker.py --camera 1         # another camera
    python hand_tracker.py --host 192.168.x.x # send to another machine
    python hand_tracker.py --no-send          # just view the overlay

Keys: q = quit, r = start/stop recording commands to commands_log.jsonl
"""
import argparse
import json
import os
import socket
import time
import urllib.request

import cv2
import mediapipe as mp
from mediapipe.tasks import python as mp_python
from mediapipe.tasks.python import vision

from hand_features import HandCommandBuilder

MODEL_URL = ("https://storage.googleapis.com/mediapipe-models/hand_landmarker/"
             "hand_landmarker/float16/latest/hand_landmarker.task")
MODEL_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          "hand_landmarker.task")

# pairs of landmark indices to draw the hand skeleton
CONNECTIONS = [(0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
               (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14),
               (14, 15), (15, 16), (13, 17), (0, 17), (17, 18), (18, 19),
               (19, 20)]


def ensure_model():
    if os.path.exists(MODEL_PATH) and os.path.getsize(MODEL_PATH) > 1_000_000:
        return
    print("Downloading hand_landmarker.task (~7 MB)...")
    urllib.request.urlretrieve(MODEL_URL, MODEL_PATH)
    print("Saved", MODEL_PATH)


def draw(frame, lm_px, cmd, fps):
    h, w = frame.shape[:2]
    if lm_px:
        for a, b in CONNECTIONS:
            cv2.line(frame, lm_px[a], lm_px[b], (0, 255, 0), 2)
        for p in lm_px:
            cv2.circle(frame, p, 4, (255, 0, 255), -1)
        cv2.circle(frame, (int(cmd.x * w), int(cmd.y * h)), 10,
                   (0, 200, 255), 2)  # smoothed palm centre

    color = (0, 200, 0) if cmd.enabled else (0, 0, 255)
    lines = [
        f"FPS {fps:4.1f}",
        f"Gesture: {cmd.gesture.upper()}",
        f"Grip: {'CLOSED' if cmd.grip else 'OPEN'}",
        f"Arm: {'ACTIVE' if cmd.enabled else 'HOLD (fist / no hand)'}",
        f"x={cmd.x:.2f} y={cmd.y:.2f} depth={cmd.depth:.3f} roll={cmd.roll:+.2f}",
    ]
    for i, s in enumerate(lines):
        cv2.putText(frame, s, (10, 28 + i * 26), cv2.FONT_HERSHEY_SIMPLEX,
                    0.65, color, 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=5005)
    ap.add_argument("--no-send", action="store_true")
    args = ap.parse_args()

    ensure_model()
    options = vision.HandLandmarkerOptions(
        base_options=mp_python.BaseOptions(model_asset_path=MODEL_PATH),
        running_mode=vision.RunningMode.VIDEO,
        num_hands=1,
        min_hand_detection_confidence=0.6,
        min_hand_presence_confidence=0.6,
        min_tracking_confidence=0.5,
    )
    landmarker = vision.HandLandmarker.create_from_options(options)

    cap = cv2.VideoCapture(args.camera, cv2.CAP_DSHOW if os.name == "nt" else 0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    if not cap.isOpened():
        raise SystemExit(f"Could not open camera {args.camera}")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    builder = HandCommandBuilder()
    t0 = time.monotonic()
    last_ts_ms = -1
    fps, t_prev = 0.0, time.monotonic()
    log = None

    print(f"Sending to udp://{args.host}:{args.port}" if not args.no_send
          else "Not sending (--no-send)")
    while True:
        ok, frame = cap.read()
        if not ok:
            print("Camera frame grab failed")
            break
        frame = cv2.flip(frame, 1)  # mirror: move right -> arm moves right
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb)

        ts_ms = int((time.monotonic() - t0) * 1000)
        ts_ms = max(ts_ms, last_ts_ms + 1)  # VIDEO mode needs increasing ts
        last_ts_ms = ts_ms
        result = landmarker.detect_for_video(mp_image, ts_ms)

        h, w = frame.shape[:2]
        lm, lm_px = None, None
        if result.hand_landmarks:
            hand = result.hand_landmarks[0]
            lm = [(p.x, p.y) for p in hand]
            lm_px = [(int(p.x * w), int(p.y * h)) for p in hand]

        cmd = builder.update(lm, t=time.time())
        packet = json.dumps(cmd.to_dict())
        if not args.no_send:
            sock.sendto(packet.encode(), (args.host, args.port))
        if log:
            log.write(packet + "\n")

        now = time.monotonic()
        fps = 0.9 * fps + 0.1 * (1.0 / max(now - t_prev, 1e-6))
        t_prev = now
        draw(frame, lm_px, cmd, fps)
        if log:
            cv2.circle(frame, (w - 25, 25), 10, (0, 0, 255), -1)
        cv2.imshow("Hand Tracker (q = quit, r = record)", frame)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("r"):
            if log:
                log.close()
                log = None
                print("Recording stopped")
            else:
                log = open("commands_log.jsonl", "a")
                print("Recording to commands_log.jsonl")

    if log:
        log.close()
    cap.release()
    cv2.destroyAllWindows()
    landmarker.close()


if __name__ == "__main__":
    main()
