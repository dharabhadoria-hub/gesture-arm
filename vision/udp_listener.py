"""
udp_listener.py - checks that hand commands arrive. Run it in a second
terminal while hand_tracker.py is running.

    python udp_listener.py            # listens on 0.0.0.0:5005
Prints the rate (Hz) and the latest command about twice a second.
"""
import json
import socket
import sys
import time

port = int(sys.argv[1]) if len(sys.argv) > 1 else 5005
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", port))
sock.settimeout(2.0)
print(f"Listening on UDP {port} ... (Ctrl+C to stop)")

count, t_last = 0, time.time()
while True:
    try:
        data, _ = sock.recvfrom(4096)
    except socket.timeout:
        print("no packets for 2 s - is hand_tracker.py running?")
        continue
    cmd = json.loads(data)
    count += 1
    now = time.time()
    if now - t_last >= 0.5:
        lag_ms = (now - cmd["t"]) * 1000
        print(f"{count / (now - t_last):5.1f} Hz | lag {lag_ms:5.1f} ms | "
              f"{cmd['gesture']:5s} grip={'C' if cmd['grip'] else 'O'} "
              f"en={int(cmd['enabled'])} x={cmd['x']:.2f} y={cmd['y']:.2f} "
              f"d={cmd['depth']:.3f}")
        count, t_last = 0, now
