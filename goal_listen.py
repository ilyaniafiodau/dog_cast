"""Stand-in for the robot: print goal_link UDP messages and answer with fake status.

Usage: python goal_listen.py [--port 5005]
Then:  python finger_cursor.py --map-yaml resources/test_map.yaml --send udp://127.0.0.1:5005
"""
import argparse
import json
import socket

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=5005)
args = ap.parse_args()

sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
sock.bind(("0.0.0.0", args.port))
print(f"listening on udp :{args.port}")
last_seq = None
while True:
    data, addr = sock.recvfrom(65536)
    try:
        msg = json.loads(data)
    except ValueError:
        print(addr, "not json:", data[:80])
        continue
    if msg.get("seq") == last_seq:
        continue  # a repeat
    last_seq = msg.get("seq")
    print(addr, msg)
    state = {"goals": "accepted", "clear": "aborted"}.get(msg.get("type"))
    if state:
        reply = {"v": 1, "type": "status", "seq": last_seq, "state": state, "detail": "fake"}
        sock.sendto(json.dumps(reply).encode(), addr)
