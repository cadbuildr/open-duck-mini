"""The routed wiring harness: every servo and device is wired, cut lengths fit stock, the robot builds with it."""

import math

from open_duck.harness import TRUNKS, attach, build_harness
from open_duck.robot import build_robot


def _bus():
    robot = build_robot()
    return robot, build_harness(robot)


def test_every_sts3215_is_on_the_bus():
    _, bus = _bus()
    labels = {r.end.label for r in bus.runs if r.name.startswith("BUS-")}
    assert {"NECK PITCH", "HEAD PITCH", "HEAD YAW", "HEAD ROLL"} <= labels
    for side in ("LEFT", "RIGHT"):
        for j in ("HIP YAW", "HIP ROLL", "HIP PITCH", "KNEE", "ANKLE"):
            assert f"{j}, {side}" in labels


def test_runs_fit_stock_and_cross_joints_with_loops():
    robot, bus = _bus()
    codes = {f.code for f in bus.findings()}
    assert not [f for f in bus.findings() if f.severity == "error"]  # no bare end, no route that stops short
    assert "CBL-003" not in codes  # every cut fits a stock length
    assert "CBL-004" not in codes  # every moving joint crossed with a service loop
    assert not bus.reach(robot)  # slack at every joint extreme
    assert all(r.cut_length > 0 for r in bus.runs)


def test_leads_have_real_plugs_and_ties():
    robot, bus = _bus()
    names = [p.name.value for link in robot.links for p in bus.link_parts(link)]
    for k in range(1, 6):
        for side in "LR":  # a plug at both ends; the right leg's first lead starts at the splice of the Y lead
            assert sum(f"CONNECTOR, BUS-{side}{k} " in n for n in names) == (1 if (side, k) == ("R", 1) else 2)
    for sleeve in ("NECK", "HEAD REAR", "HEAD FACE"):  # one bundle each, not loose wires
        assert any(f"SLEEVE, {sleeve}" in n for n in names)
    ties, mounts = (sum(k in n for n in names) for k in ("CABLE TIE", "TIE MOUNT"))
    assert ties == mounts >= 20


def test_robot_builds_with_the_cables_on_their_links():
    robot, bus = _bus()
    n0 = sum(len(link.make()) for link in robot.links.values())
    attach(robot, bus)
    n1 = sum(len(link.make()) for link in robot.links.values())
    assert n1 > n0
    robot.build({}, ground=False)


def test_wires_go_through_their_sleeves():
    _, bus = _bus()
    assert bus["IMU"].inside == ("HEAD REAR", "NECK")
    assert bus["AMP"].inside == ("HEAD FACE",)
    for sleeve, (ends, _) in TRUNKS.items():  # each sleeve ends at its breakouts
        pts = [q for piece in bus[sleeve].laid.pieces for q in piece[2]]
        for p, _, _ in ends:
            assert min(math.dist(p, q) for q in pts) < 1.0, sleeve
