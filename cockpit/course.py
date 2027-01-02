"""course: where a person or a cyclist goes, from places measured one after the other: a filter with several motions at once (IMM: a Kalman filter for
each, mixed by how well each explains what was measured).

A person can step aside without turning, so theirs are: on (as they walk), left and right (the same, with a step across it), stops. A bicycle or
another chair cannot: it turns; theirs are on, left and right as a turn, and stops. All filters are linear; what differs is the speed each is drawn to.

What it is for: the change from "on" to "left" or "right" is seen within some tenths of a second, and says that they make way. Until then nobody
knows, and the game of share.py has only its guess."""
import math

import numpy as np

MODES = ("on", "left", "right", "stops")
STEP = 0.5                             # m/s across, of one who steps aside
BEND, LEAN = 0.5, 0.35                 # rad/s, of one on wheels that turns; rad off their way that shows it
WALKS = 0.25                           # m/s: slower, they stand, and have no left and right
STAY = 1.2                             # s a motion lasts, about
TAKES = 0.35                           # s in which a speed is reached
SEEN = 0.07                            # m: how exactly a place is measured, with the sway of a walk. To be measured on the cameras' own
JERK = 0.5                             # m/s² the speed may waver
SLOWLY = 1.5                           # s over which the way they are on is learned, while they are on it
OVER = 0.9                             # m a step aside goes, at most


class Course:
    def __init__(self, x, y, vx=0.0, vy=0.0, wheels=False, seen=SEEN):
        self.wheels, self.seen = wheels, seen                  # SEEN: m, what one measurement is off, one sigma
        self.x = np.tile(np.array([x, y, vx, vy], float), (4, 1))
        self.p = np.tile(np.diag([seen ** 2, seen ** 2, 0.3, 0.3]), (4, 1, 1))
        self.mu = np.array([0.85, 0.05, 0.05, 0.05])
        self.base, self.age = np.array([vx, vy], float), 0.0   # the way they are on

    @property
    def at(self):
        return self.mu @ self.x

    def _to(self, dt):
        """The speed each motion is drawn to."""
        n = np.hypot(*self.base)
        if n < WALKS:
            return np.stack([self.base, self.base, self.base, 0 * self.base])
        across = np.array([-self.base[1], self.base[0]]) / n
        if self.wheels:
            c, across = math.cos(LEAN) * self.base, math.sin(LEAN) * n * across
            return np.stack([self.base, c + across, c - across, 0 * self.base])
        return np.stack([self.base, self.base + STEP * across, self.base - STEP * across, 0 * self.base])

    def see(self, x, y, dt):
        """They were measured at (x, y), DT s after the last time."""
        if dt <= 0.0:
            return
        leave = 1 - math.exp(-dt / STAY)
        go = np.full((4, 4), leave / 6)                        # from a motion back to "on" rather than into another
        go[:, 0] = leave * 2 / 3
        go[0] = leave / 3
        np.fill_diagonal(go, 1 - leave)
        c = self.mu @ go
        w = self.mu[:, None] * go / c                          # mixed, as each could have begun just now
        xs = w.T @ self.x
        d = self.x[:, None] - xs[None]
        ps = np.einsum("ij,ikl->jkl", w, self.p) + np.einsum("ij,ijk,ijl->jkl", w, d, d)
        k = 1 - math.exp(-dt / TAKES)
        f = np.array([[1, 0, dt * (1 - k / 2), 0], [0, 1, 0, dt * (1 - k / 2)], [0, 0, 1 - k, 0], [0, 0, 0, 1 - k]])
        to = self._to(dt)
        xs = xs @ f.T + np.concatenate([to * dt * k / 2, to * k], 1)
        q = JERK ** 2 * dt
        ps = f @ ps @ f.T + np.diag([q * dt * dt / 3, q * dt * dt / 3, q, q])
        z = np.array([x, y]) - xs[:, :2]
        s = ps[:, :2, :2] + np.eye(2) * self.seen ** 2
        si = np.linalg.inv(s)
        g = ps[:, :, :2] @ si
        self.x = xs + np.einsum("ijk,ik->ij", g, z)
        self.p = ps - g @ ps[:, :2]
        like = np.exp(-0.5 * np.einsum("ij,ijk,ik->i", z, si, z)) / np.sqrt(np.linalg.det(s)) + 1e-12
        self.mu = np.maximum(c * like, 1e-6)
        self.mu /= self.mu.sum()
        self.age += dt
        if self.age < 0.8:                                     # new: whatever it is, it is their way
            self.base = self.base + min(1.0, dt / 0.4) * (self.at[2:] - self.base)
        else:                                                  # one on wheels that has turned goes on in the new direction
            new, sure = (self.at, max(self.mu[0], 0.4)) if self.wheels else (self.x[0], self.mu[0])
            self.base = self.base + min(1.0, dt / SLOWLY) * sure * (new[2:] - self.base)

    def aside(self):
        """(the belief in what they most likely do instead of going on; "left", "right", "stops" or "on")"""
        k = int(np.argmax(self.mu))
        return float(self.mu[k] if k else 1 - self.mu[0]), MODES[k]

    def ways(self, t):
        """For each motion where they are after the times T: [motion, time, 2]."""
        now, to, out = self.at, self._to(0.1), []
        n = np.hypot(*self.base)
        u = self.base / n if n > WALKS else np.array([1.0, 0.0])
        for m, name in enumerate(MODES):
            if name in ("left", "right") and n > WALKS:
                e = 1 if name == "left" else -1
                if self.wheels:                                # an arc of up to 45 degrees, and on
                    a = math.atan2(now[3], now[2]) + e * np.minimum(BEND * t, math.pi / 4)
                    d = np.stack([np.cos(a), np.sin(a)], 1) * np.hypot(*now[2:])
                    out.append(now[:2] + np.concatenate([np.zeros((1, 2)), np.cumsum((d[1:] + d[:-1]) / 2 * np.diff(t)[:, None], 0)]))
                else:
                    out.append(now[:2] + self.base * t[:, None] + np.array([-u[1], u[0]]) * (e * np.minimum(STEP * t, OVER))[:, None])
            else:
                k = TAKES * (1 - np.exp(-t / TAKES))[:, None]
                out.append(now[:2] + to[m] * t[:, None] + (now[2:] - to[m]) * k)
        return np.array(out)
