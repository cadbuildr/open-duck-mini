"""The routed wiring harness: every servo and device is wired, cut lengths fit stock, the robot builds with it."""

from open_duck.harness import attach, build_harness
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
    assert "CBL-003" not in codes  # every cut fits a stock length
    assert "CBL-004" not in codes  # every moving joint crossed with a service loop
    assert not bus.reach(robot)  # slack at every joint extreme
    assert all(r.cut_length > 0 for r in bus.runs)


def test_robot_builds_with_the_cables_on_their_links():
    robot, bus = _bus()
    n0 = sum(len(link.make()) for link in robot.links.values())
    attach(robot, bus)
    n1 = sum(len(link.make()) for link in robot.links.values())
    assert n1 > n0
    robot.build({}, ground=False)
