import json
import math

from gesture_arm_bridge.packet import parse_packet, yaw_to_quaternion

GOOD = {"t": 1.0, "x": 0.4, "y": 0.6, "depth": 0.15, "roll": 0.1,
        "grip": True, "enabled": True, "gesture": "pinch"}


def enc(d):
    return json.dumps(d).encode()


def test_good_packet():
    assert parse_packet(enc(GOOD)) == GOOD


def test_bad_packets_return_none():
    assert parse_packet(b"\xff\xfe") is None
    assert parse_packet(b"not json") is None
    assert parse_packet(b"[1, 2]") is None
    assert parse_packet(enc({k: v for k, v in GOOD.items() if k != "x"})) is None
    assert parse_packet(enc({**GOOD, "grip": "yes"})) is None
    assert parse_packet(enc({**GOOD, "x": True})) is None
    assert parse_packet(b'{"t":1,"x":NaN,"y":0,"depth":0,"roll":0,'
                        b'"grip":true,"enabled":true,"gesture":"open"}') is None


def test_clamps_xy():
    c = parse_packet(enc({**GOOD, "x": 1.7, "y": -0.2}))
    assert c["x"] == 1.0 and c["y"] == 0.0


def test_quaternion():
    x, y, z, w = yaw_to_quaternion(math.pi / 2)
    assert math.isclose(z, math.sqrt(0.5)) and math.isclose(w, math.sqrt(0.5))
