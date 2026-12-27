"""Display helpers for the 3D views named in ``.cadbuildr/template.yaml`` (``03_design/view_*.py``).

Links are built in rest-pose world coordinates, so a subset of them shown together sits where it sits in the full
robot. Display only: the MJCF, review and BOM use the whole robot.
"""

import math
import re

from cadbuildr.foundation import Assembly, StringParameter

from open_duck.harness import NECK_RUNS, attach, build_harness
from open_duck.robot import build_robot

# Hardware hidden inside the printed parts (heat-set inserts, screws, nuts, washers, the boards in the trunk): left out
# of the display views so each view's mesh stays under the project site's 10 MB file cap. The BOM, review and STEP
# files keep it.
HIDDEN = re.compile(r"^(HSI-|ISO\d|DIN\d|STS-SCREW|ST-M|SG90-SCREW|.*-PCB |.*\b(SCREW|NUT|WASHER|INSERT)\b)")


# Links closed inside the shells (boards, battery, trunk frames, antenna servos): not seen from outside, so left out of the whole-duck views
# (``view_trunk`` and ``view_head`` show them).
INSIDE = ("body_electronics", "head_electronics", "battery", "trunk", "antenna_mount_l", "antenna_mount_r")
# Parts of other links closed inside the head shell: left out of the whole-duck views too (``view_head`` shows them).
INSIDE_PARTS = re.compile(r"^(OD-0602 |6804ZZ BEARING, HEAD ROLL|STS3215 SERVO, HEAD ROLL|LED-1W |LED-REFLECTOR-20 )")


def light_harness(robot):
    """The harness with six-sided wires, so the views stay small enough to load on the project page."""
    bus = build_harness(robot)
    bus.facets = 6
    return bus


def wired_robot():
    """``build_robot()`` with the harness on it: every cable, plug, sleeve and tie rides its link."""
    robot = build_robot()
    return attach(robot, light_harness(robot))


def display_robot(show_fasteners: bool = True):
    """``build_robot()`` optionally with hidden hardware dropped from every link (display only: use ``links_assembly``,
    since ``Robot.build`` chains parts through anchors on some of the dropped ones). Fasteners are included by default."""
    robot = wired_robot()
    if not show_fasteners:
        for link in robot.links.values():
            make = link.make
            link.make = lambda make=make: [p for p in make() if not HIDDEN.match(p.name.value)]
    return robot


# Parts inside `INSIDE` links that are nevertheless visible from outside the closed shells (e.g. the four
# bulkhead M3 screws seated on the outer side walls of OD-0114 SHELL, BODY, BACK, the power switch poking through its
# top slot, and the camera behind the hole in the face): keep these in the whole-duck exterior views so exterior holes
# are never shown empty.
EXTERIOR_FROM_INSIDE = re.compile(r"^(ISO4762-.*BULKHEAD|SW-SLIDE\b|OV5647-ZERO )")


def duck_assembly(name: str, turn_deg: float, show_fasteners: bool = True) -> Assembly:
    """The whole duck at rest (including visible fasteners by default) without the links closed inside the shells
    (``INSIDE``), feet on the grid, turned ``turn_deg`` about z."""
    return posed_duck(name, {}, turn_deg, show_fasteners)


def links_assembly(name: str, links: list[str], turn_deg: float = -90.0, drop: re.Pattern | None = None,
                   show_fasteners: bool = True) -> Assembly:
    """An Assembly of ``links`` at the rest pose, turned to face the viewer's front view like ``view_duck.py``,
    without the parts whose names ``drop`` matches."""
    robot = display_robot(show_fasteners=show_fasteners)
    asm = Assembly()
    asm.name = StringParameter(value=name)
    for link in links:
        for part in robot.links[link].make():
            if drop is None or not drop.match(part.name.value):
                asm.add_component(part)
    asm.rotate_deg(turn_deg, [0.0, 0.0, 1.0])
    return asm


def posed_duck(name: str, pose: dict[str, float], turn_deg: float = -90.0, show_fasteners: bool = True) -> Assembly:
    """The duck from outside in ``pose`` (joint → rad, inside the joint limits), its lowest foot on the grid. Every link
    is its own sub-assembly, placed by the robot's forward kinematics; the harness is drawn for the pose
    (``Harness.posed``), one unbroken cable from plug to plug. Cable pieces that ride their links, as in the simulation,
    would show a cut at every joint that turns."""
    robot = build_robot()
    placed = robot.fk(pose, ground=True)
    asm = Assembly()
    asm.name = StringParameter(value=name)
    for link_name, link in robot.links.items():
        if link_name in INSIDE:
            parts = [p for p in link.make() if show_fasteners and EXTERIOR_FROM_INSIDE.match(p.name.value)]
        else:
            parts = [p for p in link.make() if not INSIDE_PARTS.match(p.name.value)
                     and (show_fasteners or not HIDDEN.match(p.name.value))]
        if not parts:
            continue
        sub = Assembly()
        sub.name = StringParameter(value=link_name)
        for part in parts:
            sub.add_component(part)
        tf = placed[link_name]
        angle, axis = _angle_axis(tf.R)
        if angle:
            sub.rotate(angle, axis)
        sub.translate(list(tf.t))
        asm.add_component(sub)
    bus = light_harness(robot)
    closed = {*INSIDE, "head", None}
    # Not seen from outside: the cables closed inside the shells, and those inside the neck's braided sleeve. The foot
    # leads start inside the HEAD REAR sleeve, so it stays.
    bus.runs = [r for r in bus.runs if r.name in ("NECK", "HEAD REAR", "BUS-N1", "BUS-L1", "BUS-R1", "FOOT-L", "FOOT-R")
                or not (closed.issuperset(r.links) or r.name in NECK_RUNS)]
    bus.ties = [t for t in bus.ties if t.link not in closed]
    bus.housings = [h for h in bus.housings if h.link not in closed]
    cables = bus.posed(robot, pose)
    # posed() stands the robot on its base link; the parts above stand on the grid
    cables.translate([g - b for g, b in zip(placed[robot.base.name].t, robot.fk(pose)[robot.base.name].t)])
    asm.add_component(cables)
    asm.rotate_deg(turn_deg, [0.0, 0.0, 1.0])
    return asm


def _angle_axis(R):
    angle = math.acos(max(-1.0, min(1.0, (R[0][0] + R[1][1] + R[2][2] - 1.0) / 2.0)))
    if angle < 1e-6:
        return 0.0, [0.0, 0.0, 1.0]
    s = 2.0 * math.sin(angle)
    return angle, [(R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]


SHELLS = re.compile(r"^OD-\d{4} (SHELL|COVER)\b")


def open_duck(name: str, turn_deg: float = -90.0) -> Assembly:
    """The duck at rest without its shells: frames, servos, battery, boards and speaker where they sit in the robot."""
    robot = wired_robot()
    lift = robot.fk({}, ground=True)[robot.base.name].t
    asm = Assembly()
    asm.name = StringParameter(value=name)
    for link in robot.links.values():
        for part in link.make():
            if not SHELLS.match(part.name.value) and not HIDDEN.match(part.name.value):
                asm.add_component(part)
    asm.translate(list(lift))
    asm.rotate_deg(turn_deg, [0.0, 0.0, 1.0])
    return asm
