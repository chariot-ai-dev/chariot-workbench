#!/usr/bin/env python3
"""person.py AHEAD [LEFT [STEP [gives | keeps]]] | gone: beside the running simulator, puts a person who stands (or, with STEP m/s, walks towards the chair) that
many metres before the chair; or takes away those it put there. GIVES: they step aside when the chair is near; KEEPS: only at the last moment. Then it stays for 15 s to move them. The chair's pose comes from the cockpit's socket."""
import json
import math
import socket
import sys
import time

import carla

MINE = "/tmp/cockpit-test-people"


def pose():
    s = socket.socket(socket.AF_UNIX)
    s.connect("/out/ui.sock")
    s.sendall(b"GET /state?after=1000000000 HTTP/1.0\r\nHost: localhost\r\n\r\n")
    return json.loads(b"".join(iter(lambda: s.recv(65536), b"")).split(b"\r\n\r\n", 1)[1])["pose"]


x, y, yaw, z = pose()
c = carla.Client("127.0.0.1", 2000)
c.set_timeout(20)
w = c.get_world()
if sys.argv[1] == "gone":
    ids = [int(q) for q in open(MINE).read().split()]
    print("gone:", sum(not r.error for r in c.apply_batch_sync([carla.command.DestroyActor(q) for q in ids], False)))      # destroy() of a new client takes them for dead
    open(MINE, "w").close()
else:
    a, l, v = (float(q) for q in (sys.argv[1:] + ["0", "0"])[:3])
    bp = w.get_blueprint_library().find("walker.pedestrian.0001")
    px, py = x + a * math.cos(yaw) - l * math.sin(yaw), y + a * math.sin(yaw) + l * math.cos(yaw)
    p = w.try_spawn_actor(bp, carla.Transform(carla.Location(px, -py, z + 1.0), carla.Rotation(yaw=-math.degrees(yaw))))
    if p:
        print(p.id, file=open(MINE, "a"))
    if p and v:
        p.apply_control(carla.WalkerControl(carla.Vector3D(-math.cos(yaw), math.sin(yaw), 0), v))
    if p and v and len(sys.argv) > 4:
        near, side, end = (3.5 if sys.argv[4] == "gives" else 1.4), 0.0, time.monotonic() + 15
        while time.monotonic() < end:
            cx, cy, h, _ = pose()
            at = p.get_transform().location
            dx, dy = at.x - cx, -at.y - cy
            ahead, left = dx * math.cos(h) + dy * math.sin(h), dy * math.cos(h) - dx * math.sin(h)
            on = v if ahead > near or ahead < 0.5 or near > 2 else 0.0
            if 0.5 < ahead < near and abs(left) < 0.95:
                side = 0.5 if left > 0 else -0.5               # the chair's left or right, whichever is nearer
            else:
                side = 0.0
            wx, wy = -on * math.cos(yaw) - side * math.sin(yaw), -on * math.sin(yaw) + side * math.cos(yaw)
            n = math.hypot(wx, wy)
            p.apply_control(carla.WalkerControl(carla.Vector3D(wx / (n or 1), -wy / (n or 1), 0), n))
            time.sleep(0.1)
    print("a person", "stands there" if p else "does not fit there")
