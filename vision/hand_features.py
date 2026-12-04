"""
hand_features.py - turns 21 MediaPipe hand landmarks into robot commands.

Kept separate from the webcam code so it can be unit-tested without a camera.

Landmark indices (MediaPipe):
  0 wrist | 4 thumb tip | 5 index MCP | 8 index tip | 9 middle MCP
  12 middle tip | 13 ring MCP | 16 ring tip | 17 pinky MCP | 20 pinky tip
"""
import math
import time
from dataclasses import dataclass, asdict

WRIST, THUMB_TIP, INDEX_MCP, INDEX_TIP = 0, 4, 5, 8
MIDDLE_MCP, MIDDLE_TIP, RING_MCP, RING_TIP = 9, 12, 13, 16
PINKY_MCP, PINKY_TIP = 17, 20


def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


# ---------------------------------------------------------------- One Euro filter
class OneEuroFilter:
    """Low-lag smoothing (Casiez et al., 2012). Removes hand jitter while
    still following fast motion. min_cutoff: lower = smoother when still;
    beta: higher = less lag when moving fast."""

    def __init__(self, min_cutoff=1.0, beta=0.05, d_cutoff=1.0):
        self.min_cutoff, self.beta, self.d_cutoff = min_cutoff, beta, d_cutoff
        self.x_prev = None
        self.dx_prev = 0.0
        self.t_prev = None

    @staticmethod
    def _alpha(cutoff, dt):
        tau = 1.0 / (2 * math.pi * cutoff)
        return 1.0 / (1.0 + tau / dt)

    def __call__(self, x, t):
        if self.x_prev is None:
            self.x_prev, self.t_prev = x, t
            return x
        dt = max(t - self.t_prev, 1e-6)
        dx = (x - self.x_prev) / dt
        a_d = self._alpha(self.d_cutoff, dt)
        dx_hat = a_d * dx + (1 - a_d) * self.dx_prev
        cutoff = self.min_cutoff + self.beta * abs(dx_hat)
        a = self._alpha(cutoff, dt)
        x_hat = a * x + (1 - a) * self.x_prev
        self.x_prev, self.dx_prev, self.t_prev = x_hat, dx_hat, t
        return x_hat

    def reset(self):
        self.x_prev, self.dx_prev, self.t_prev = None, 0.0, None


# ---------------------------------------------------------------- gestures
def palm_size(lm):
    """Wrist -> middle MCP length in image units. Grows as the hand moves
    toward the camera, so it works as a depth proxy."""
    return _dist(lm[WRIST], lm[MIDDLE_MCP])


def pinch_ratio(lm):
    """Thumb-tip to index-tip distance, normalised by palm size so it
    doesn't depend on how far the hand is from the camera."""
    return _dist(lm[THUMB_TIP], lm[INDEX_TIP]) / max(palm_size(lm), 1e-6)


def fingers_extended(lm):
    """[index, middle, ring, pinky] -> True if the finger is extended.
    A finger counts as extended when its tip is farther from the wrist
    than its MCP joint by a margin (works for any hand rotation)."""
    out = []
    for tip, mcp in ((INDEX_TIP, INDEX_MCP), (MIDDLE_TIP, MIDDLE_MCP),
                     (RING_TIP, RING_MCP), (PINKY_TIP, PINKY_MCP)):
        out.append(_dist(lm[tip], lm[WRIST]) > 1.3 * _dist(lm[mcp], lm[WRIST]))
    return out


def classify(lm):
    """Returns one of: 'fist' (deadman: arm holds still), 'open',
    'pinch', 'point'. Fist is checked first: in a fist the thumb rests
    on the curled index finger, which would otherwise look like a pinch."""
    ext = fingers_extended(lm)
    if not any(ext):
        return "fist"
    if pinch_ratio(lm) < 0.35:
        return "pinch"
    if ext[0] and not any(ext[1:]):
        return "point"
    return "open"


def wrist_roll(lm):
    """Hand rotation in the image plane (rad), from the wrist -> middle-MCP
    line. 0 = fingers pointing up, + = tilted right, - = tilted left.
    Same for left and right hands; only wraps (±pi) if the hand is upside
    down. Used to drive the robot's wrist joint."""
    a, b = lm[WRIST], lm[MIDDLE_MCP]
    return math.atan2(b[0] - a[0], a[1] - b[1])


# ---------------------------------------------------------------- command
@dataclass
class HandCommand:
    t: float            # timestamp (s)
    x: float            # 0..1, left->right in the (mirrored) image
    y: float            # 0..1, top->bottom
    depth: float        # palm size, bigger = closer to camera
    roll: float         # rad
    grip: bool          # True = close gripper (pinch)
    enabled: bool       # False while fist (deadman) or no hand
    gesture: str

    def to_dict(self):
        return asdict(self)


class HandCommandBuilder:
    """Landmarks -> smoothed HandCommand. Hysteresis on the grip so it
    doesn't flicker when the pinch is borderline."""

    def __init__(self, grip_close=0.35, grip_open=0.5):
        self.f = {k: OneEuroFilter(min_cutoff=1.2, beta=0.08)
                  for k in ("x", "y", "depth", "roll")}
        self.grip = False
        self.grip_close, self.grip_open = grip_close, grip_open

    def update(self, lm, t=None):
        t = time.time() if t is None else t
        if lm is None:
            for f in self.f.values():
                f.reset()
            return HandCommand(t, 0.5, 0.5, 0.0, 0.0, self.grip, False, "none")

        # palm centre = mean of wrist + 4 MCPs (more stable than one point)
        pts = [lm[i] for i in (WRIST, INDEX_MCP, MIDDLE_MCP, RING_MCP, PINKY_MCP)]
        cx = sum(p[0] for p in pts) / len(pts)
        cy = sum(p[1] for p in pts) / len(pts)

        g = classify(lm)
        if g != "fist":  # grip is frozen while the deadman fist is held
            pr = pinch_ratio(lm)
            if self.grip and pr > self.grip_open:
                self.grip = False
            elif not self.grip and pr < self.grip_close:
                self.grip = True
        return HandCommand(
            t=t,
            x=self.f["x"](cx, t),
            y=self.f["y"](cy, t),
            depth=self.f["depth"](palm_size(lm), t),
            roll=self.f["roll"](wrist_roll(lm), t),
            grip=self.grip,
            enabled=(g != "fist"),
            gesture=g,
        )
