#!/usr/bin/env python3
"""chair_plant.py: the simulated chair of chairsim/chair_plant.hh a second time, in Python, and the comparison of the two.

  chair_plant.py cross-check <plant_check binary> <chair_plant.geometry.json> <chair_drive.json>

Both run the same 40 s of servo outputs with the numbers of the two files. A step, in this order:
  1. u = the servo output from -1 to 1, inside the dead band 0; missing or outside 800..2200 us: 0
  2. the wheel's speed command = u * wheel_speed_max
  3. first-order lag, exact: v_lag = v + (command - v) * (1 - exp(-dt / tau))
  4. the change limited to wheel_accel_max * dt
  5. v = (right + left) / 2, w = (right - left) / track, from the NEW wheel speeds
  6. the pose along the exact arc of v and w"""
import csv
import json
import math
import os
import subprocess
import sys
import tempfile

DT = 0.0025   # s: ArduRover's loop, 400 Hz


class ChairPlant:
    def __init__(self, geometry, drive):
        g, d = geometry, {k: e["value"] for k, e in drive["values"].items()}
        self.track = g["track_m"]
        self.pmin, self.ptrim, self.pmax, self.dead = d["pwm_min"], d["pwm_trim"], d["pwm_max"], d["deadband"]
        self.vmax, self.amax, self.tau = d["wheel_speed_max_mps"], d["wheel_accel_max_mps2"], d["motor_tau_s"]
        # the body (v, w) input : its limits; the yaw rate's is the wheels' own, 2 * vmax / track
        self.v_fwd, self.v_rev = d["v_max_mps"], d["v_reverse_max_mps"]
        self.w_lim = 2.0 * self.vmax / self.track
        self.x = self.y = self.yaw = 0.0
        self.vl = self.vr = 0.0
        self.v = self.w = 0.0
        self.dvdt = 0.0

    def u_of(self, pwm):
        if not (800 <= pwm <= 2200): return 0.0                                   # missing / invalid
        u = (pwm - self.ptrim) / ((self.pmax - self.ptrim) if pwm > self.ptrim else (self.ptrim - self.pmin))
        u = max(-1.0, min(1.0, u))
        return 0.0 if abs(u) < self.dead else u

    def wheel(self, v, pwm, dt):
        return self.wheel_to(v, self.u_of(pwm) * self.vmax, dt)

    def wheel_to(self, v, v_cmd, dt):
        v_lag = v + (v_cmd - v) * (1.0 - math.exp(-dt / self.tau))
        a = self.amax * dt
        return v + max(-a, min(a, v_lag - v))

    def wheel_cmds(self, v_cmd, w_cmd):
        """the body command -> wheel speed commands: limits, then both scaled together (the curvature kept)"""
        if not (math.isfinite(v_cmd) and math.isfinite(w_cmd)): v_cmd = w_cmd = 0.0
        v_cmd = max(-self.v_rev, min(self.v_fwd, v_cmd)); w_cmd = max(-self.w_lim, min(self.w_lim, w_cmd))
        vl, vr = v_cmd - w_cmd * self.track / 2.0, v_cmd + w_cmd * self.track / 2.0
        m = max(abs(vl), abs(vr))
        if m > self.vmax: vl, vr = vl * self.vmax / m, vr * self.vmax / m
        return vl, vr

    def step_vw(self, v_cmd, w_cmd, dt):
        """the chair's own command: body speed v (m/s) and yaw rate w (rad/s, + left) at base_link"""
        vlc, vrc = self.wheel_cmds(v_cmd, w_cmd)
        v_old = self.v
        self.vl = self.wheel_to(self.vl, vlc, dt)
        self.vr = self.wheel_to(self.vr, vrc, dt)
        self._integrate(v_old, dt)

    def step(self, pwm_left, pwm_right, dt):
        v_old = self.v
        self.vl = self.wheel(self.vl, pwm_left, dt)
        self.vr = self.wheel(self.vr, pwm_right, dt)
        self._integrate(v_old, dt)

    def _integrate(self, v_old, dt):
        self.v = (self.vr + self.vl) / 2.0
        self.w = (self.vr - self.vl) / self.track
        v, w, yaw = self.v, self.w, self.yaw
        if abs(w) > 1e-9:
            self.x += v / w * (math.sin(yaw + w * dt) - math.sin(yaw))
            self.y += -v / w * (math.cos(yaw + w * dt) - math.cos(yaw))
        else:
            self.x += v * math.cos(yaw) * dt
            self.y += v * math.sin(yaw) * dt
        self.yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))   # wrapped to (-pi, pi]
        self.dvdt = (self.v - v_old) / dt


def reference_trace(dt):
    """40 s exercising every term: ramps (lag + accel limit), straight, turn in place, arcs, reverse, the deadband,
    saturation (beyond pwm_max), an invalid pwm (0), stop."""
    segs = [  # (duration s, left, right)
        (1.0, 1500, 1500),            # rest
        (4.0, 1800, 1800),            # forward 0.9 m/s: lag + accel limit
        (3.0, 2000, 2000),            # full 1.5 m/s
        (3.0, 1700, 1900),            # arc left
        (2.0, 1500, 1500),            # stop
        (3.0, 1300, 1700),            # turn in place, counter-clockwise
        (3.0, 1505, 1495),            # inside the deadband: decelerate to 0
        (4.0, 1250, 1250),            # reverse
        (3.0, 1900, 1600),            # arc right
        (2.0, 2300, 2300),            # out of range (> 2200): invalid -> u = 0
        (3.0, 2100, 1950),            # beyond pwm_max: saturates at 1, arc right
        (2.0, 0, 0),                  # no output: u = 0
        (4.0, 1650, 1350),            # turn in place, clockwise
        (3.0, 1500, 1500),            # rest
    ]
    rows, t = [], 0.0
    n_total = sum(int(round(d / dt)) for d, _, _ in segs)
    k = 0
    for d, l, r in segs:
        for _ in range(int(round(d / dt))):
            k += 1
            rows.append((k * dt, l, r))
    assert len(rows) == n_total
    return rows


def run(geometry, drive, trace, dt):
    p, out = ChairPlant(geometry, drive), []
    for t, l, r in trace:
        p.step(l, r, dt)
        out.append((t, p.x, p.y, p.yaw, p.vl, p.vr, p.v, p.w))
    return out


def cross_check(binary, geometry_path, drive_path):
    geometry, drive = (json.load(open(f)) for f in (geometry_path, drive_path))
    trace = reference_trace(DT)
    ref = run(geometry, drive, trace, DT)
    with tempfile.TemporaryDirectory() as d:
        t, o = os.path.join(d, "trace.csv"), os.path.join(d, "out.csv")
        with open(t, "w") as f:
            f.write("t_s,pwm_left,pwm_right\n")
            f.writelines("%.4f,%d,%d\n" % row for row in trace)
        subprocess.run([binary, geometry_path, drive_path, t, o, str(DT)], check=True)
        with open(o) as f:
            got = [tuple(map(float, r.values())) for r in csv.DictReader(f)]
    if len(got) != len(ref):
        print("FAIL: %d rows, expected %d" % (len(got), len(ref)))
        return 1
    ep = max(math.hypot(g[1] - r[1], g[2] - r[2]) for g, r in zip(got, ref))
    ey = max(abs(math.atan2(math.sin(g[3] - r[3]), math.cos(g[3] - r[3]))) for g, r in zip(got, ref))
    ev = max(max(abs(g[i] - r[i]) for i in (4, 5, 6, 7)) for g, r in zip(got, ref))
    far = max(math.hypot(r[1], r[2]) for r in ref)
    ok = ep <= 1e-6 and ey <= 1e-9 and ev <= 1e-9 and far > 1
    print("%s: %d steps, track %s m, up to %.1f m from the start; largest difference: position %.2g m, heading %.2g rad, speed %.2g m/s"
          % ("PASS" if ok else "FAIL", len(ref), geometry["track_m"], far, ep, ey, ev))
    return 0 if ok else 1


if __name__ == "__main__":
    if len(sys.argv) != 5 or sys.argv[1] != "cross-check":
        sys.exit(__doc__)
    sys.exit(cross_check(*sys.argv[2:]))
