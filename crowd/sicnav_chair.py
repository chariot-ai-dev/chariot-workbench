"""sicnav_chair: SICNav drives the chair through the hall, to compare it with our planner.

SICNav (IEEE Transactions on Robotics, 2024; MIT) plans the chair's way and the people's answers to it in one optimization: every person is
taken to walk by ORCA, and the conditions for their best answer are constraints of the chair's problem. Its code is used as it is, from the submodule
chariot-third-party/safe-interactive-crowdnav ($SICNAV), solved by CasADi and IPOPT. Nothing of it is copied or changed on disk.
Only the choice of speed and turn is SICNav's: Sicnav is a Chair (drivers.py) with another planner in the place of share.py, so that the vehicle, the
measured places, the four plans a second and the guard are the same.

  kinds: sicnav, and with options sicnav-n5-r45-k4-o4-g6-h130-b10-c0
    n  people it knows of: those it could meet soonest; 3
    r  cm, the chair's radius as a disc round its outline's middle; 60 covers its corners, 45 is a disc of the same area
    k  steps of 0.25 s it looks ahead; 8. Published: 4, at 0.95 m/s and braking with 1.5 m/s²: it can stop within them. The chair needs 1.7 s for that
    o  … in which people answer; then they go straight on. As many as k, as published
    g  m ahead along the hall at which the goal is carried before the chair; 0: one goal behind the hall's end, as published
    h  cm/s, the speed it takes everybody to want. Published: 50, but people here want 130
    b  cm more that it keeps from people; 10. Published: 2, but then somebody 0.13 m before the chair is far enough for it, while the guard allows no
       less than 0.2 (KEEPS): before one who does not step aside it stood for ever and did not know why
    c  1: people go straight on whatever the chair does, their baseline MPC-CVMM: to see that the connection steers

CHANGED from the published settings (sicnav/configs/policy.config): the numbers above; speed, turn rate and accelerations of the chair; people's radius
0.22 as in the hall. ADDED, because the chair needs it: it never drives backwards, and turns no tighter than RADIUS.
The people's reaction times are what their code uses (2.0 s, 0.5 s to walls), not what its file says (2.5 and 1.5): that file's entries are never read there.
STAND-INS for what this does not need: gym, torch, pandas, matplotlib; and rvo2, which there only fills people into a reference that costs nothing.

  sicnav_chair.py OUT.jsonl key=value ...   as table.py, for all drivers; sicnav_chair.py show OUT.jsonl"""
import configparser
import importlib
import importlib.util
import json
import logging
import math
import os
import re
import sys
import types
from pathlib import Path
from unittest import mock

import numpy as np

import drivers
from drivers import DOWN, MID, RADIUS, TURN, UP
from hall import BODY, GOAL, WIDE

SOURCE = Path(os.environ.get("SICNAV", Path(__file__).resolve().parents[2] / "chariot-third-party" / "safe-interactive-crowdnav"))
TS = 0.25                                                # s between two plans, and a step of a plan
END = 2.0 + GOAL + MID + 3.0                             # m: the goal lies behind the finish, or it would slow down before it
DEFAULTS = dict(n=3, r=60, k=8, o=0, g=0, h=130, b=10, c=0)
NOBODY = 1e-3                                            # m/s: who stands still exactly has no direction, and its derivative is none


class Straight:
    """rvo2's simulator as far as the reference needs it: everybody goes where they want to."""

    def __init__(self, dt, *_):
        self.dt, self.a = dt, []

    def addObstacle(self, line):
        pass

    def processObstacles(self):
        pass

    def addAgent(self, p, near, most, t, t_wall, radius, fastest, v):
        self.a.append(dict(Position=p, Velocity=v, PrefVelocity=v, MaxSpeed=fastest))

    def __getattr__(self, name):
        do, _, what = name.partition("Agent")
        if do == "get":
            return lambda i: self.a[i][what]
        if do == "set":
            return lambda i, q: self.a[i].__setitem__(what, q)
        raise AttributeError(name)

    def doStep(self):
        for a in self.a[1:]:
            a["Velocity"] = a["PrefVelocity"]
            a["Position"] = tuple(p + v * self.dt for p, v in zip(a["Position"], a["Velocity"]))


class Human:
    """Their dummy person: only its policy's numbers are read, and these are the ones it has there."""

    def __init__(self, config, section, fully_observable=False):
        self.policy = types.SimpleNamespace(safety_space=config.getfloat(section, "safety_space"), time_horizon=2.0, time_horizon_obst=0.5)


def load():
    """Their planner's module, without the packages that only its simulator and its learned parts need."""
    if "sicnav.policy.campc" in sys.modules:
        return sys.modules["sicnav.policy.campc"]
    for name in ("sicnav", "crowd_sim_plus", "crowd_sim_plus.envs"):
        m = types.ModuleType(name)
        m.__path__ = [str(SOURCE / name.replace(".", "/"))]      # a package without its __init__, which would load gym and torch
        sys.modules[name] = m
    fakes = {"rvo2": dict(PyRVOSimulator=Straight), "crowd_sim_plus.envs.utils.human_plus": dict(Human=Human)}
    fakes |= {n: {} for n in ("pandas", "matplotlib", "matplotlib.pyplot") if importlib.util.find_spec(n.split(".")[0]) is None}
    for name, has in fakes.items():
        m = sys.modules[name] = types.ModuleType(name)
        m.__dict__.update(has)
    if "matplotlib" in fakes:
        sys.modules["matplotlib"].pyplot = sys.modules["matplotlib.pyplot"]
    logging.getLogger().setLevel(logging.ERROR)          # it warns at every plan
    campc = importlib.import_module("sicnav.policy.campc")
    campc.MPCEnv = bounded(campc.MPCEnv, campc.ConstrainedVariableType, importlib.import_module("sicnav.utils.mpc_utils.constraints").NonlinearConstraint, campc.cs)
    return campc


def bounded(base, kind, nonlinear, cs):
    class Env(base):
        """Their problem, with what the chair cannot do, and walls for the chair also where people walk through them (the hall repeats there)."""
        walls = [((-100.0, s * WIDE / 2), (100.0, s * WIDE / 2)) for s in (-1, 1)]

        def get_kin_bound_constraint(self):
            self.max_rev_speed = 0.0
            return super().get_kin_bound_constraint()

        def get_kin_acc_constraint(self):
            xu = cs.vertcat(self.X, self.U)
            f = cs.Function("turn", [xu], [cs.vertcat(RADIUS * self.U[1] - self.U[0], -RADIUS * self.U[1] - self.U[0])], ["input"], ["con"])
            return super().get_kin_acc_constraint() + [nonlinear(env=self, sym_cs_func=f, constrained_variable=kind.INPUT_AND_STATE, name="turn", row_names=["left", "right"])]

        def get_mpc_stat_coll_constraints(self, state):
            n, was = self.num_stat_obs, self.env_static_obs
            self.num_stat_obs, self.env_static_obs = len(self.walls), self.walls
            try:
                return super().get_mpc_stat_coll_constraints(state)
            finally:
                self.num_stat_obs, self.env_static_obs = n, was
    return Env


def options(kind):
    return DEFAULTS | {a: int(b) for a, b in re.findall(r"-([a-z])(\d+)", kind)}


BUILT = {}


class Planner:
    """In the place of share.Share: plan() has its arguments and its answer."""

    def __init__(self, o, wish, walls):
        self.o, self.wish, self.walls, self.turn, self.at, self.chosen, self.fresh = o, wish, walls, 0.0, None, [], True
        key = (*o.values(), wish, walls)
        self.env, self.policy = BUILT.get(key) or BUILT.setdefault(key, self._new())

    def _new(self):
        campc, c, e = load(), configparser.RawConfigParser(), configparser.RawConfigParser()
        c.read(SOURCE / "sicnav/configs/policy.config")
        e.read(SOURCE / "sicnav/configs/env.config")
        k = self.o["k"]
        for s, n, v in (("campc", "horiz", k), ("mpc_env", "orca_kkt_horiz", self.o["o"] or k), ("mpc_env", "human_v_max_assumption", self.o["h"] / 100),
                        ("mpc_env", "max_speed", self.wish), ("mpc_env", "pref_speed", self.wish * 0.90 / 0.95), ("mpc_env", "max_rot_degrees", math.degrees(TURN)),
                        ("mpc_env", "max_l_acc", UP), ("mpc_env", "max_l_dcc", -DOWN), ("humans", "radius", BODY), ("mpc_env", "rob_rad_buffer", self.o["b"] / 100),
                        ("mpc_env", "hum_model", "cvmm" if self.o["c"] else "orca_casadi_kkt")):
            c.set(s, n, str(v))
        env = types.SimpleNamespace(config=e, time_limit=60.0, time_step=TS, global_time=0.0, sim_env="hallway", set_human_observability=lambda _: None)
        p = campc.CollisionAvoidMPC()
        p.configure(c)
        p.set_env(env)
        return env, p

    def choose(self, x, y, h, v, others):
        """Which N of them: who could come nearest to it in the next 2 s, at its speed now or at the one it wants."""
        p, u = np.array([q[:2] for q in others]), np.array([q[2:4] for q in others])
        t, c = np.arange(0.0, 2.01, 0.25)[:, None, None], np.array([math.cos(h), math.sin(h)])
        far = [np.hypot(*np.moveaxis(p - [x, y] + t * (u - c * w), -1, 0)).min(0) for w in (v, self.wish)]
        return sorted(range(len(p)), key=lambda i: (min(far[0][i], far[1][i]) + 0.05 * math.hypot(*(p[i] - [x, y]))))[:self.o["n"]]

    def state(self, x, y, h, v, others):
        from crowd_sim_plus.envs.utils.state_plus import FullState, JointState, ObservableState
        h = math.atan2(math.sin(h), math.cos(h))
        self.chosen = self.choose(x, y, h, v, others) if others else []
        people = [others[i] for i in self.chosen]
        people += [(x - 30.0 - 5.0 * i, 0.0, NOBODY, 0.0, BODY) for i in range(self.o["n"] - len(people))]      # it always has N: the rest stand far behind
        end = x + self.o["g"] if self.o["g"] else END
        me = FullState(x, y, v * math.cos(h), v * math.sin(h), self.o["r"] / 100, end, 0.0, self.wish, h)
        return JointState(me, [ObservableState(a, b, c if abs(c) + abs(d) > NOBODY else NOBODY, d, r) for a, b, c, d, r in people], self.env_walls())

    def env_walls(self):
        return [((-100.0, s * WIDE / 2), (100.0, s * WIDE / 2)) for s in (-1, 1)] if self.walls else []

    def plan(self, line, x, y, h, v, wish, room, others, dt):
        s, p = self.state(x, y, h, v, others), self.policy
        if p.mpc_env is None:
            with mock.patch("os.cpu_count", lambda: 1):  # one thread: many runs side by side
                self.env.global_time = 0.0
                self.env.global_time, _ = 1.0, p.predict(s)
        if self.fresh:
            p.reset_scenario_values()
            self.fresh = False
        p.ref_poses_all[:2, -1] = s.self_state.gx, s.self_state.gy
        a = p.predict(s)
        self.turn = a.r / TS
        return self.way(x, y, h), float(np.clip(a.v, 0.0, wish)), None

    def way(self, x, y, h):
        """A straight way in the direction for which the chair's steering (twice the angle to it) turns as planned."""
        a = h + self.turn / 2.0
        return [(x, y), (x + 5.0 * math.cos(a), y + 5.0 * math.sin(a))]


class Sicnav(drivers.Chair):
    def __init__(self, kind, wish=1.5):
        super().__init__("sicnav", wish)
        self.kind, self.share = kind, None

    def step(self, hall, dt, g):
        if self.share is None:
            self.share = Planner(options(self.kind), self.wish, hall.walls)
        if self.n % 5:                                   # between two plans the way turns along, so that the planned turn is held
            self.plan = (self.share.way(self.x + MID * math.cos(self.h), self.y + MID * math.sin(self.h), self.h), *self.plan[1:])
        super().step(hall, dt, g)

    def solved(self):
        """How the plans came about: seconds of each; how many failed, so that their fallback drove (an ORCA plan); and how many were no better than it."""
        p = self.share.policy
        t = [round(float(q), 4) for q in p.calc_times]
        return dict(solve=t, failed=int(sum(not q for q in p.solver_summary["sol_success"])), worse=sum(q == "Solution worse than warmstart" for q in p.solver_summary["debug_text"]),
                    how={q: p.solver_summary["debug_text"].count(q) for q in set(p.solver_summary["debug_text"])})


def drive(hall, kind, seed=0, **more):
    """drivers.drive, also for the kinds here."""
    if not kind.startswith("sicnav"):
        return drivers.drive(hall, kind, seed, **more)
    made = []
    with mock.patch.object(drivers, "Chair", lambda k, wish: made.append(Sicnav(k, wish)) or made[-1]):
        r = drivers.drive(hall, kind, seed, **more)
    return r | made[-1].solved()


def show(path):
    import table
    table.show(path)
    rows = [q for q in map(json.loads, open(path)) if "solve" in q]
    for k in sorted({q["driver"] for q in rows}):
        for d in [None] + sorted({q["density"] for q in rows}):
            w = [q for q in rows if q["driver"] == k and d in (None, q["density"])]
            if not w:
                continue
            t = np.concatenate([q["solve"] for q in w]) * 1000
            print("%-20s %-5s plans %6d, ms: median %5.0f, 95 %% %5.0f, most %6.0f, over 250: %3.0f %%; failed %.1f %%, no better than the start %.1f %%" % (
                k, d or "all", len(t), *np.percentile(t, [50, 95, 100]), 100 * (t > 250).mean(), 100 * sum(q["failed"] for q in w) / len(t), 100 * sum(q["worse"] for q in w) / len(t)))


if __name__ == "__main__":
    import table
    if sys.argv[1] == "show":
        show(sys.argv[2])
    else:
        table.drive = drive
        table.main()
