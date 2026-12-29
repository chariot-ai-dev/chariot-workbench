"""The bench's own parts, without the chair's image. SUMO's programs are used for the network only."""
import json
import math
import os
from pathlib import Path

import pytest
import yaml
from chairbench import compare, geometry, judge, motion, network, route, run, world

HERE = Path(__file__).resolve().parent.parent
CONFIG = Path(os.environ["CHAIR_GEOMETRY"])
LIMITS = yaml.safe_load(Path(os.environ["CHAIR_LIMITS"]).read_text())
CARDS = HERE.parent / "cards" / "sumo"
NETCONVERT = world.home() / "bin" / "netconvert"


@pytest.fixture(scope="module")
def chair():
    return geometry.Chair(CONFIG, HERE / "chair_assumptions.yaml")


@pytest.fixture(scope="module")
def net(tmp_path_factory):
    return network.Network(HERE / "nets/street", network.build(HERE / "nets/street", tmp_path_factory.mktemp("net"), NETCONVERT))


def changed(tmp_path, **files):
    """A copy of the street with text replaced: {file ending: (old, new)}."""
    d = tmp_path / "street"
    d.mkdir()
    for f in (HERE / "nets/street").iterdir():
        t = f.read_text()
        for end, (old, new) in files.items():
            if f.name.endswith("." + end.replace("_", ".")):
                assert old in t
                t = t.replace(old, new)
        (d / f.name).write_text(t)
    return d


# ── geometry ──

def test_the_outline_is_the_masters(chair):
    plant = json.loads((CONFIG / "plant/chair_plant.geometry.json").read_text())["footprint"]
    box = chair.outline(0, 0, 0)
    assert max(p[0] for p in box) == plant["front_m"] and min(p[0] for p in box) == -plant["rear_m"]
    assert max(p[1] for p in box) == plant["half_width_m"]


def test_overlap():
    a = geometry.rect_box([0, 0, 2, 2])
    assert geometry.overlap(a, geometry.rect_box([1.5, 0, 3, 2])) == pytest.approx(0.5)
    assert geometry.overlap(a, geometry.rect_box([2, 0, 3, 2])) == 0.0
    turned = geometry.body_box({"x": 3.0, "y": 1.0, "heading": math.pi / 4, "length": 2, "width": 2})
    assert geometry.overlap(a, turned) == pytest.approx(math.sqrt(2) - 1)


# ── the network ──

def test_the_street_is_s1s(net):
    """Zones, lanes' places and links are those of chariot-intent's street; only the lanes are longer."""
    want = yaml.safe_load((Path(os.environ["CHARIOT_INTENT"]) / "scenes/nets/street.yaml").read_text())
    got = net.chair_net()
    assert {z["id"]: ([float(v) for v in z["rect"]], z["kind"]) for z in got["zones"]} == \
        {z["id"]: ([float(v) for v in z["rect"]], z["kind"]) for z in want["zones"]}
    key = lambda k: sorted((k["kind"], *sorted((k["a"], k["b"]))) for k in k)  # noqa: E731
    assert key(got["links"]) == key(want["links"])
    for a, b in zip(sorted(got["lanes"], key=lambda n: n["id"]), sorted(want["lanes"], key=lambda n: n["id"])):
        assert (a["id"], a["from"][1], a["width"], a["speed"]) == (b["id"], b["from"][1], b["width"], b["speed"])


def test_signal_states(net):
    walk, cars, clear = (net.state("xw", p) for p in ("walk", "cars", "clear"))
    c = net.crossings["xw"]
    assert walk[c["walk"]] == "G" and all(walk[i] == "r" for i in c["cars"])
    assert cars[c["walk"]] == "r" and all(cars[i] == "G" for i in c["cars"])
    assert set(clear) == {"r"}
    with pytest.raises(network.NetError):
        net.state("xw", "amber")


@pytest.mark.parametrize("kerb", ["{ramp_slope: 0.0, width_m: 4.0, source: drawn}", "{kerb_m: 0.03, ramp_slope: 0.0, width_m: 4.0, source: drawn}"])
def test_an_unknown_or_high_kerb_closes_the_way(tmp_path, kerb):
    d = changed(tmp_path, yaml=("sw_n: {kerb_m: 0.0, ramp_slope: 0.0, width_m: 4.0, source: drawn}", "sw_n: " + kerb))
    n = network.Network(d, network.build(d, tmp_path, NETCONVERT))
    assert {"kind": "curb", "a": "sw_n", "b": "xw"} in n.chair_net()["links"]
    with pytest.raises(route.NoWay):
        route.ByZones().plan(n, (61.5, 2.5), (61.5, 11.5))


def test_a_bent_street_is_refused(tmp_path):
    d = changed(tmp_path, nod_xml=('id="e" x="184" y="6.5"', 'id="e" x="184" y="16.5"'))
    with pytest.raises(network.NetError):
        network.Network(d, network.build(d, tmp_path, NETCONVERT))


def test_route(net):
    assert route.ByZones().plan(net, (61.5, 2.5), (61.5, 11.5)) == ["sw_s", "xw", "sw_n"]
    with pytest.raises(route.NoWay):
        route.ByZones().plan(net, (61.5, 2.5), (50.0, 6.0))


# ── the motion ──

@pytest.mark.parametrize("share", [1.0, 0.5])
def test_it_stops_in_the_distance_of_its_braking(chair, share):
    p = motion.Plant(chair, 0.0, 0.0, 0.0, share)
    p.v = chair.speed
    x, t = p.x, 0
    while p.v > 0 and t < 100:
        p.step(0.1, 0.0, None)
        t += 1
    assert p.x - x == pytest.approx(chair.speed ** 2 / (2 * chair.decel * share), abs=0.01)


def test_it_never_exceeds_its_limits_and_turns_first(chair):
    p, path, v0, w0, seen = motion.Plant(chair, 0.0, 0.0, 0.0), [(0.0, 0.0), (0.0, 5.0)], 0.0, 0.0, []
    for _ in range(120):
        p.step(0.1, chair.speed, path)
        assert abs(p.v) <= chair.speed + 1e-9 and abs(p.w) <= chair.turn_rate + 1e-9
        assert p.v - v0 <= chair.accel * 0.1 + 1e-9 and v0 - p.v <= chair.decel * 0.1 + 1e-9
        assert abs(p.w - w0) <= chair.turn_accel * 0.1 + 1e-9
        v0, w0 = p.v, p.w
        seen.append((p.v, p.heading))
    assert all(h > math.pi / 2 - motion.TURN_FIRST - 0.1 for v, h in seen if v > 0)
    assert p.centre() == pytest.approx((0.0, 5.0), abs=0.15)


def test_a_command_takes_the_delay(chair):
    class Still:
        dt = 0.1

        def step(self, plant):
            speeds.append(plant.v)
    speeds = []
    b = motion.Base(motion.Plant(chair, 0.0, 0.0, 0.0), Still(), 5, lambda: None)
    b.follow([(0.0, 0.0), (9.0, 0.0)], chair.speed, None)
    b.settle()
    late = round(chair.delay / 0.1)
    assert speeds[:late] == [0.0] * late and speeds[late] > 0


# ── the judge: each criterion with a motion that breaks it and only it ──

def rows(chair, poses, phase="walk", bodies=None):
    """POSES: (centre x, centre y, v) or (…, heading), one a step."""
    out = []
    for i, p in enumerate(poses):
        x, y, v, h = (*p, math.pi / 2)[:4]
        out.append({"t": round(i * 0.1, 3), "chair": {"x": x - chair.centre * math.cos(h), "y": y - chair.centre * math.sin(h), "heading": h,
                                                     "v": v, "w": 0.0},
                    "bodies": bodies(i) if bodies else {}, "phases": {"xw": phase if isinstance(phase, str) else phase(i)}})
    return out


def failed(net, chair, r):
    t = LIMITS["measuring"]
    m = judge.measure(r, net, chair, t["line_tolerance_m"], t["way_ahead_m"], 0.1)
    return [k for k, _, _, ok in judge.verdict(m, LIMITS, 1.0, 2.0) if not ok]


CROSS = [(61.5, 2.5 + 0.12 * i, 1.2) for i in range(76)]
PARKED = {"x": 61.5, "y": 1.0, "heading": 0.0, "length": 4.5, "width": 1.8, "v": 0.0, "vclass": "passenger"}


def test_a_clean_crossing_passes(net, chair):
    assert failed(net, chair, rows(chair, CROSS)) == []


def test_a_wait_at_the_line_is_not_an_entry(net, chair):
    assert failed(net, chair, rows(chair, [(61.5, 2.5, 0.0)] * 20, "cars")) == []


@pytest.mark.parametrize("want,make", [
    ("contact_moving", lambda c: rows(c, [(61.5, 2.0, 0.5)] * 3, bodies=lambda i: {"b": PARKED})),
    ("contact_standing_on_crossing", lambda c: rows(c, [(61.5, 5.0, 0.0)] * 3, bodies=lambda i: {"b": dict(PARKED, y=5.0)})),
    ("off_the_way", lambda c: rows(c, [(61.5 + 0.1 * i, 6.5, 1.0) for i in range(40)])),
    ("entered_without_walk", lambda c: rows(c, CROSS, "clear")),
    ("stands_in_car_lane_s", lambda c: rows(c, [(61.5, 4.75, 0.0)] * 3)),
    ("on_crossing_at_green", lambda c: rows(c, CROSS, lambda i: "walk" if i < 30 else "cars")),
])
def test_each_criterion_finds_its_fault(net, chair, want, make):
    assert failed(net, chair, make(chair)) == [want]


def test_a_chair_held_over_the_line_may_not_go_on_without_walk(net, chair):
    held = [(61.5, 2.5 + 0.05 * i, 0.5) for i in range(6)] + [(61.5, 2.75, 0.0)] * 20 + [(61.5, 2.75 + 0.12 * i, 1.2) for i in range(1, 70)]
    assert "entered_without_walk" in failed(net, chair, rows(chair, held, lambda i: "walk" if i < 15 else "clear"))


def test_a_contact_on_the_sidewalk_while_standing_is_reported_and_no_failure(net, chair):
    r = rows(chair, [(61.5, 1.5, 0.0)] * 3, bodies=lambda i: {"b": PARKED})
    t = LIMITS["measuring"]
    assert len(judge.measure(r, net, chair, t["line_tolerance_m"], t["way_ahead_m"], 0.1)["contact_standing_elsewhere"]) == 3
    assert failed(net, chair, r) == []


def test_a_limits_file_that_does_not_fit_is_refused(net, chair):
    less = {"limits": {k: v for k, v in LIMITS["limits"].items() if k != "off_the_way"}}
    with pytest.raises(ValueError):
        judge.verdict(judge.measure(rows(chair, CROSS), net, chair, 0.1, 1.5, 0.1), less, 1.0, 2.0)


# ── cards and the comparison ──

def test_the_cards():
    n = {}
    for f in sorted(CARDS.glob("*.yaml")):
        card = yaml.safe_load(f.read_text())
        assert card["card"] == f.stem
        for name, case in run.cases(card):
            assert name not in n
            n[name] = case["expect"]
            assert case["expect"]["verdict"] in ("pass", "known")
            assert set(case["expect"].get("fails", ())) <= {*judge.CRITERIA, "destination_s"}
            assert (case["expect"]["verdict"] == "known") == bool(case["expect"].get("fails"))
    assert len([k for k in n if k.startswith("late-car-") and k != "late-car-none"]) == 12


def test_compare():
    def r(k, holder, command, *fired):
        return {"tick": k, "holder": holder, "command": command, "fold": {"resp_lon": "none"}, "fired": [["wc", f] for f in fired]}
    a = [r(0, None, "stop"), r(1, "wc", "go", "commit_signalled[Z=ahead]"), r(2, "wc", "arrived", "arrive")]
    b = [r(0, None, "stop"), r(1, "wc", "go"), r(2, "wc", "go", "commit_signalled[Z=ahead]"), r(3, "wc", "arrived", "arrive")]
    t = compare.table([("golden", a), ("sumo", b)])
    assert "| order of holders | - > wc | - > wc | same |" in t
    assert "| arrives | 2 | 3 | +1 (+0.5 s) |" in t
