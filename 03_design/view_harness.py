"""Open Duck Mini v2 with its wiring harness (OD-0900), shells hidden so the runs show.

Run in Prototype, or `uv run python 03_design/view_harness.py [--with-shells] [--pose]`; it also writes the harness
tables (cables, connectors, cut list, BOM) to out/harness/ and prints the harness checks."""

import sys

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.harness import attach, build_harness
from open_duck.robot import build_robot

SHELLS = ("OD-011", "OD-0601 SHELL")  # body shells (OD-0111..0114) and the head shell


def robot_with_harness(shells: bool = False):
    robot = build_robot()
    bus = build_harness(robot)
    attach(robot, bus)
    if not shells:
        for link in robot.links.values():
            make = link.make
            link.make = lambda m=make: [p for p in m() if not p.name.value.startswith(SHELLS)]
    return robot, bus


robot, bus = robot_with_harness(shells="--with-shells" in sys.argv)
pose = {"left_knee": 0.6, "right_knee": 0.6, "head_yaw": 0.4} if "--pose" in sys.argv else {}
assembly = robot.build(pose, ground=False)

if __name__ == "__main__":
    for f in bus.findings() + bus.reach(robot):
        print(f)
    print(bus.write("out/harness"))
    show(assembly)
