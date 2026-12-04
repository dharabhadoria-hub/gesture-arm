"""check_setup.py - run first. Paste the output back to Claude."""
import platform
import sys

print("Python:", sys.version.split()[0], "|", platform.platform())
ok = True
for name in ("cv2", "mediapipe", "numpy"):
    try:
        mod = __import__(name)
        print(f"[OK] {name} {getattr(mod, '__version__', '')}")
    except Exception as e:  # noqa: BLE001
        ok = False
        print(f"[MISSING] {name}: {e}  -> pip install -r requirements.txt")

try:
    import os
    import cv2
    backend = cv2.CAP_DSHOW if os.name == "nt" else cv2.CAP_ANY
    cap = cv2.VideoCapture(0, backend)
    got, frame = cap.read()
    cap.release()
    print("[OK] webcam 0:", frame.shape if got else "opened but no frame")
    ok &= bool(got)
except Exception as e:  # noqa: BLE001
    ok = False
    print("[FAIL] webcam:", e)

print("\nAll good - run: python hand_tracker.py" if ok else "\nFix the items above.")
