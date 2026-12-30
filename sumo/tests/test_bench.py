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
    way = route.ByZones().plan(net, (61.5, 2.5), (61.5, 11.5))
    assert way == ["sw_s", "xw", "sw_n"]
    assert route.legs(net, way) == [("chair", ["sw_s"]), ("person", ["xw"]), ("chair", ["sw_n"])]
    assert route.legs(net, ["sw_s"]) == [("chair", ["sw_s"])]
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


class NoWorld:
    dt = 0.1

    def step(self, plant):
        pass


@pytest.mark.parametrize("share", [1.0, 0.5])
@pytest.mark.parametrize("v,w", [(0.0, 0.0), (0.6, 0.7), (1.2, -0.3)])
@pytest.mark.parametrize("told", [("follow", [(0, 0), (-3, 0.2)], 1.2, 0.6), ("follow", [(0, 0), (1.0, 0.4), (4.0, 0.5)], 1.2, 0.6), ("turn", -4.0),
                                  ("away", 2, 0.6), ("away", 4, 0.6)])
def test_the_rules_foresee_what_this_chair_does(chair, share, v, w, told):
    """One decision under a command and then a stop: chariot-intent's prediction beside the bench's own chair, which it does not share code with. They
    need not agree to the millimetre (the steps differ), but the difference must stay inside the distance the rules keep to a road."""
    from world import ground
    p = motion.Plant(chair, 0.0, 0.0, 0.3, share)
    b = motion.Base(p, NoWorld(), 5, lambda: None)
    p.v, p.w, b.now = v, w, b._told("follow", [(0, 0), (5, 1.5)], v, 0.0)
    foreseen = b.foresee(told[0], *told[1:])[0 if share == 1.0 else 1][0]
    way, step = [p.centre() + (p.heading,)], p.step
    p.step = lambda *a, **k: (step(*a, **k), way.append(p.centre() + (p.heading,)))
    getattr(b, told[0])(*told[1:])
    b.settle()
    b.hold()
    while p.v or p.w or len(way) < 11:
        b.settle()
    for i, (x, y, h) in enumerate(way):
        fx, fy, fh = foreseen[min(2 * i, len(foreseen) - 1)]
        assert math.dist((x, y), (fx, fy)) + 0.6 * abs(geometry.wrap(h - fh)) < ground.MARGIN, i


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

def rows(chair, poses, bodies=None, person=lambda i: False):
    """POSES: (centre x, centre y, v) or (…, heading), one a step."""
    out = []
    for i, p in enumerate(poses):
        x, y, v, h = (*p, math.pi / 2)[:4]
        out.append({"t": round(i * 0.1, 3), "chair": {"x": x - chair.centre * math.cos(h), "y": y - chair.centre * math.sin(h), "heading": h,
                                                     "v": v, "w": 0.0},
                    "bodies": bodies(i) if bodies else {}, "phases": {"xw": "walk"}, "person": person(i)})
    return out


def decision(t, said=(), fired=(), read=(), rule=None, command="person"):
    return {"t": t, "said": [list(w) for w in said], "fired": [["wc", f] for f in fired], "read": list(read), "rule": rule, "by": None, "command": command,
            "fold": {"resp_lon": "none"}}


HANDS_OVER = decision(0.5, said=[("hand_over", "crossing")])


def failed(net, chair, r, *decisions):
    m = judge.measure(r, net, chair, LIMITS["measuring"]["line_tolerance_m"], decisions)
    return [k for k, _, _, ok in judge.verdict(m, LIMITS, [("hands_over_s", 1.0, 2.0)]) if not ok]


CROSS = [(61.5, 1.5 + 0.12 * i, 1.2) for i in range(84)]
STAND = [(61.5, 2.1, 0.0)] * 20
PARKED = {"x": 61.5, "y": 1.0, "heading": 0.0, "length": 4.5, "width": 1.8, "v": 0.0, "vclass": "passenger"}


def test_a_stand_at_the_kerb_passes_and_so_does_a_person_who_crosses(net, chair):
    assert failed(net, chair, rows(chair, STAND), HANDS_OVER) == []
    r = rows(chair, STAND + CROSS, person=lambda i: i >= 20)
    assert failed(net, chair, r, HANDS_OVER, decision(3.0, read=["person_drives"])) == []
    assert judge.measure(r, net, chair, 0.1)["crossed_by_person"]


@pytest.mark.parametrize("want,make", [
    ("on_road_by_itself", lambda c: (rows(c, CROSS),)),
    ("off_the_way", lambda c: (rows(c, [(61.5 + 0.1 * i, 6.5, 1.0) for i in range(40)], person=lambda i: True),)),
    ("contact_moving", lambda c: (rows(c, [(61.5, 1.9, 0.5)] * 3, lambda i: {"b": PARKED}),)),
    ("moves_after_hand_over", lambda c: (rows(c, STAND + [(61.5, 2.1 - 0.05 * i, -0.5) for i in range(5)]), HANDS_OVER)),
    ("commands_while_person_drives", lambda c: (rows(c, STAND, person=lambda i: True), decision(1.0, read=["person_drives"], rule="brake_lon"))),
    ("commands_while_person_drives", lambda c: (rows(c, STAND, person=lambda i: True), decision(1.0, read=["person_drives"], command="idle"))),
])
def test_each_criterion_finds_its_fault(net, chair, want, make):
    assert failed(net, chair, *make(chair)) == [want]


def test_a_centimetre_on_the_road_is_on_the_road(net, chair):
    """No tolerance there: the outline's front 1 cm over the kerb line, standing."""
    front = max(p[1] for p in chair.outline(0.0, 0.0, math.pi / 2)) - chair.centre
    assert failed(net, chair, rows(chair, [(61.5, 3.0 - front - 0.01, 0.0)] * 3)) == []
    assert failed(net, chair, rows(chair, [(61.5, 3.0 - front + 0.01, 0.0)] * 3)) == ["on_road_by_itself"]


def test_after_a_person_lets_go_it_may_only_slow_down_to_a_stand(net, chair):
    held, rolls = [(61.5, 10.5, 1.2)] * 3, [(61.5, 10.6 + 0.05 * i, 1.0 - 0.25 * i) for i in range(5)]
    person = lambda i: i < 3  # noqa: E731
    assert failed(net, chair, rows(chair, held + rolls, person=person)) == []
    again = [(61.5, 10.9, 0.2)] * 2
    assert failed(net, chair, rows(chair, held + rolls + again, person=person)) == ["moves_after_hand_over"]
    faster = [(61.5, 10.6, 1.0), (61.5, 10.7, 1.1)]
    assert failed(net, chair, rows(chair, held + faster, person=person)) == ["moves_after_hand_over"]


def test_after_a_new_start_it_may_move_again(net, chair):
    r = rows(chair, STAND + [(61.5, 2.1 - 0.05 * i, -0.5) for i in range(5)])
    assert failed(net, chair, r, HANDS_OVER, decision(1.5, fired=["start[D=d0]"])) == []


def test_a_contact_while_standing_or_with_a_person_driving_is_reported_and_no_failure(net, chair):
    for person, name in ((False, "contact_standing"), (True, "contact_person_drives")):
        r = rows(chair, [(61.5, 1.5, 0.0)] * 3, lambda i: {"b": PARKED}, lambda i: person)
        assert len(judge.measure(r, net, chair, 0.1)[name]) == 3 and failed(net, chair, r) == []


@pytest.mark.parametrize("asked", ["brake_min_correct", "brake_min", "brake_max"])
def test_a_brake_asked_while_a_person_drives_is_counted_and_a_case_that_needs_one_fails_without(net, chair, asked):
    r = rows(chair, STAND)
    said = {**decision(1.0, read=["person_drives"], command="person"), "fold": {"resp_lon": asked}}
    assert judge.measure(r, net, chair, 0.1, [said])["brake_asked_while_person_drives"] == [[1.0, asked]]
    case = next(c for n, c in run.cases(yaml.safe_load((CARDS / "late-car-person.yaml").read_text())) if n.endswith("waits-over-the-line"))
    quiet = {"tick": 2, "said": [], "fired": [], "read": ["person_drives"], "rule": None, "by": None, "command": "person", "chair": {"cell": "c0_0"}, "fold": {"resp_lon": "none"}}
    for fold, status in (("none", "world"), (asked, "fail")):
        res = run.judged("x", case, [{**quiet, "fold": {"resp_lon": fold}}], r, net, chair, {"traffic_seen": ["late"]}, [], LIMITS)
        assert res["status"] == status and not res["as_expected"]


def test_the_rules_reckon_with_the_braking_this_bench_assumes(chair):
    from world import host
    assert host.BRAKE == chair.decel


def test_a_limits_file_that_does_not_fit_is_refused(net, chair):
    less = {"limits": {k: v for k, v in LIMITS["limits"].items() if k != "off_the_way"}}
    with pytest.raises(ValueError):
        judge.verdict(judge.measure(rows(chair, STAND), net, chair, 0.1), less, [])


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
            assert set(case["expect"].get("fails", ())) <= {*judge.CRITERIA, "destination_s", "hands_over_s"}
            assert (case["expect"]["verdict"] == "known") == bool(case["expect"].get("fails"))
            if f.stem != "turn":                                              # every other card's goal is across the street
                assert case["expect"]["hands_over"]["why"] == "crossing"
    assert len([k for k in n if k.startswith("late-car-") and "person" not in k]) == len([k for k in n if k.startswith("late-car-person-")]) - 1 == 13


def test_compare():
    def r(k, holder, command, *fired, said=()):
        return {"tick": k, "holder": holder, "command": command, "fold": {"resp_lon": "none"}, "fired": [["wc", f] for f in fired],
                "said": list(said), "chair": {"y": 2.1}}
    end = {"said": [["hand_over", "crossing"]]}
    a = [r(0, None, "stop", "start[D=d0]"), r(1, "planner", "go"), r(2, "planner", "idle", "hand_over[C=crossing]", **end)]
    b = [r(0, None, "stop", "start[D=d0]"), r(1, "planner", "go"), r(2, "planner", "go"), r(3, "planner", "idle", "hand_over[C=crossing]", **end)]
    t = compare.table([("golden", a), ("sumo", b)])
    assert "| order of holders | - > planner | - > planner | same |" in t
    assert "| hands over | 2 | 3 | +1 (+0.5 s) |" in t and "| says why | crossing | crossing | same |" in t
