"""The Open Duck Mini v2 wiring harness, routed on the robot (``cadbuildr.electronics.cables``).

Every run goes from a real device port or terminal of a library part in ``build_robot()`` to another, crossing each
moving joint with a service loop, so the cut list, connector list and BOM lines come from the routed geometry.

Every cable is a bought part with its own wires, and each end carries the plug that fits its port
(``OD-0900 HARNESS``):

- Servo bus: the three-wire lead that comes with each STS3215 (black ground, red 7.4 V, white data, Molex 5264 on both
  ends), from the bottom sockets of one servo to the next. Adapter J-SERVO1 -> left leg (hip yaw -> hip roll -> hip pitch
  -> knee -> ankle). The adapter has two sockets and the duck three chains, so J-SERVO2 goes to a soldered Y-splice under
  heat shrink that feeds the right leg and the neck (neck pitch -> head pitch -> head yaw -> head roll). The splice is
  our choice, upstream chains the neck from a leg.
- Power, red and black silicone pairs: battery -> BMS -> switch -> servo adapter and head UBEC; charger -> BMS; UBEC
  -> Pi.
- Pi: USB to the adapter, camera ribbon, STEMMA QT cable to the BNO055, amp, microphone, eyes, the SG90 antenna leads
  and the two foot switches.
- **No bare ends**: the Pi's signal wires are crimped into one 2 x 20 housing on its header, so they come off together
  and go back only one way round (mark pin 1). The amp is plugged in too; the microphone sits under an eye with no
  room for a plug, so its wires are soldered to the board. Black is ground and red
  is power on every cable. Ends on pads and tabs are soldered under heat shrink, the servo adapter's
  screw terminal gets ferrules. ``CBL-006`` fails on a wire that just stops.
- **Head sleeves** (``HEAD REAR``, ``HEAD FACE``): the wires from the Pi's housing leave it in two braided sleeves along the
  left wall, one back to the neck and the antennas, one forward to the amp, the microphone and the right eye.
- **Neck trunk** (``NECK``): what has to pass the neck (UBEC power, USB, IMU, both foot switches) runs in one black
  braided sleeve, tied down where it starts in the body and where it opens in the head. One flexing bundle, not five
  loose cables.

Where each cable runs is in ``harness_routes.json``: laid round the real parts, with a clip on every link and just enough
length for each joint, then checked over every joint's range. ``tests/test_harness.py`` fails when a route no longer meets
its plug.

Sources: pin map = upstream assembly guide, "Pin mapping on the Pi Zero header"
(https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md). The I2S microphone is not in that table:
it shares the amp's BCLK / LRC and takes DOUT on GPIO 20 (pin 38), 3V3 on pin 17 and GND on pin 39 (Adafruit I2S
MEMS microphone guide wiring). Pi Zero 2 W GPIO pads: 2 x 20 at 2.54 mm, centred on the long edge, row centre
3.5 mm in from it (Raspberry Pi Zero 2 W mechanical drawing), with the 2 x 20 header fitted.

Use::

    from open_duck.harness import build_harness, attach
    robot = build_robot(); bus = build_harness(robot); attach(robot, bus)   # cables ride their links
    bus.findings(); bus.reach(robot); bus.write("out/harness")
"""

from __future__ import annotations

import json
import math
from dataclasses import replace
from pathlib import Path
from typing import Iterable

from cadbuildr.electronics.components import PinHeader
from cadbuildr.electronics.cables import End, Harness, Laid, Tie, Via, Wire, bundle_section, plug, section
from cadbuildr.electronics.cables.catalog import SECTIONS, custom_round
from cadbuildr.electronics.cables.hardware import sleeve_for
from cadbuildr.electronics.cables.harness import _point_of, _rot, _tf

from open_duck.leg import WIRE_HOLE
from open_duck.head import AMP_HEADER, MIC_PADS
from open_duck.params import HEAD_TIE

HARNESS = "OD-0900 HARNESS, OPEN DUCK"
HEAD_LINKS = ("head", "antenna_l", "antenna_r")
CAM_X, CAM_Y, CAM_HALF_W = 50.0, 23.0, 12.5  # camera ribbon: where it steps across, its lane, half the camera board
Y_SPLICE = (-78.49, 47.6, 63.26)  # the bus Y-splice beside the adapter (solder + heat shrink, three 3-core tails)

# Pi Zero 2 W GPIO pad pitch and position (board frame of RaspberryPiZero2W: long side along x, ports on -y)
PITCH = 2.54
HEADER_Y = 15.0 - 3.5  # header row centre, 3.5 mm in from the +y edge (board 65 x 30)

# ---------------------------------------------------------------------------- pin map (upstream assembly guide)
# Pi header pin per wire. Black is always ground and red is always power, then the signals in the order of the wires'
# colours in the catalogue. Grounds are spread over the header, so no contact holds more than two wires.
PINS = {
    "IMU": (9, 1, 3, 5),  # black GND, red 3V3, blue SDA, yellow SCL (STEMMA QT colours)
    "AMP": (6, 2, 40, 12, 35),  # GND, VIN 5 V, DIN, BCLK, LRC
    "MIC": (39, 17, 38, 12, 35),  # GND, 3V3, DOUT (GPIO 20), BCLK, LRC — our assignment, see module doc
    "EYE-L": (20, 16),  # GND, anode GPIO 23
    "EYE-R": (14, 18),  # GND, anode GPIO 24
    "ANT-L": (30, 2, 32),  # brown GND, red 5 V, orange PWM GPIO 12
    "ANT-R": (34, 4, 33),  # brown GND, red 5 V, orange PWM GPIO 13
    "FOOT-L": (9, 15),  # GND, GPIO 22
    "FOOT-R": (25, 13),  # GND, GPIO 27
}
# contact of the board's own header per wire, in the same order (counted from the board's silkscreen)
BOARD_PINS = {
    "AMP": (7, (6, 7, 3, 2, 1)),  # LRC BCLK DIN GAIN SD GND VIN
    "MIC": (6, (2, 1, 4, 3, 5)),  # 3V GND BCLK DOUT LRCL SEL
}

RIBBON_5 = replace(
    custom_round("hookup-5c-awg28", conductors=5, od=2.7, awg=28, description="Five 28 AWG hookup wires"),
    wires=tuple(Wire(c, 1.2) for c in ("#1a1b1d", "#c4231f", "#2158b8", "#e3b21c", "#e9e7e1")), lay="flat")
SECTIONS.setdefault(RIBBON_5.name, RIBBON_5)

LEAD, BULK = "feetech-5264-lead", "servo-3c-awg24"  # the ready-made servo lead; the same wire cut to length

ROUTES = Path(__file__).with_name("harness_routes.json")
HOLE_WALLS = (67.0, 113.0)  # y of the outer faces of a left foot's uprights: the wire enters by the one facing the other leg
NECK = "NECK"
# where the sleeve opens: (point, direction out of the sleeve, link)
NECK_ENDS = (((-49.0, 20.0, 93.2), (-1.0, 0.0, 0.0), "trunk"),
             (HEAD_TIE["cable"], (0.0, 0.0, 1.0), "head"))
NECK_RUNS = {"PWR-HEAD": "silicone-2c-awg20", "USB-DRV": "usb-micro-cable", "IMU": "stemma-qt",
             "FOOT-L": "hookup-2c-awg28", "FOOT-R": "hookup-2c-awg28"}
# the wires crimped into the Pi's housing leave it in two sleeves: to the back (neck and antennas) and to the face
REAR, FACE = "HEAD REAR", "HEAD FACE"
REAR_ENDS = (((14.0, 57.0, 196.0), (0.98, 0.0, 0.2), "head"), ((-18.0, 49.0, 205.0), (-1.0, -0.2, -0.2), "head"))
FACE_ENDS = (((36.0, 50.0, 192.0), (-0.69, 0.15, 0.71), "head"), ((87.0, -8.0, 205.0), (0.0, -1.0, 0.0), "head"))
REAR_RUNS = {"IMU": "stemma-qt", "FOOT-L": "hookup-2c-awg28", "FOOT-R": "hookup-2c-awg28", "ANT-L": "sg90-lead",
             "ANT-R": "sg90-lead"}
FACE_RUNS = {"AMP": RIBBON_5.name, "MIC": RIBBON_5.name, "EYE-R": "hookup-2c-awg28"}
# sleeve: its two mouths and what runs in it, in the order a cable from the Pi passes them
TRUNKS = {REAR: (REAR_ENDS, REAR_RUNS), FACE: (FACE_ENDS, FACE_RUNS), NECK: (NECK_ENDS, NECK_RUNS)}


# ============================================================================ robot lookups
def _parts(robot) -> dict[str, tuple[str, object]]:
    """Part name → (link, part) from one call of every link factory (rest-pose world coordinates)."""
    out = {}
    for name, link in robot.links.items():
        for p in link.make():
            out[p.name.value] = (name, p)
    return out


def _find(parts, key: str):
    hits = [(n, lp) for n, lp in parts.items() if key in n]
    if len(hits) != 1:
        raise KeyError(f"harness: {len(hits)} parts match {key!r}: {[h[0] for h in hits]}")
    return hits[0][1]


def _anchor(part, name: str):
    for a in getattr(part, "anchors", None) or []:
        if a.name.value == name:
            return a
    raise KeyError(f"{part.name.value} has no anchor {name!r}")


def _port(part, ref: str):
    return part.ports[f"port_{ref}"]


def _pt(target) -> tuple[float, float, float]:
    return tuple(float(v) for v in _point_of(target, None))


def _dir(target) -> tuple[float, float, float]:
    """The way a cable leaves an end target (+Z of its anchor, or the tuple's direction)."""
    if isinstance(target, tuple):
        return _unit(target[1])
    anchor = getattr(target, "anchor", target)
    return _unit(_rot(_tf(anchor, None)[1], (0.0, 0.0, 1.0)))


def _fold(p, link) -> Via:
    """A 45° crease in a flat cable (``Via(fold=True)``; a plain via on older electronics releases)."""
    try:
        return Via(p, link=link, label="45 deg fold", fold=True)
    except TypeError:
        return Via(p, link=link, label="45 deg fold")


def _add(a, b, s=1.0):
    return tuple(x + s * y for x, y in zip(a, b))


def _rounded(pts, step=1.0, reach=5.0):
    """The line through ``pts`` with its corners rounded (a quadratic curve over ``reach`` mm each side)."""
    out = [pts[0]]
    for a, b, c in zip(pts, pts[1:], pts[2:]):
        ta, tc = _unit(_add(a, b, -1.0)), _unit(_add(c, b, -1.0))
        ra, rc = min(reach, 0.48 * math.dist(a, b)), min(reach, 0.48 * math.dist(b, c))
        p, q = _add(b, ta, ra), _add(b, tc, rc)
        for k in range(9):
            t = k / 8
            out.append(tuple((1 - t) ** 2 * u + 2 * t * (1 - t) * v + t * t * w for u, v, w in zip(p, b, q)))
    out.append(pts[-1])
    line = [out[0]]
    for q in out[1:]:
        n = max(1, round(math.dist(line[-1], q) / step))
        p = line[-1]
        line += [tuple(u + (v - u) * k / n for u, v in zip(p, q)) for k in range(1, n + 1)]
    return line


def _unit(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return tuple(x / n for x in v)


# ============================================================================ the harness
def _pad(pi_part, pin: int):
    """World point + leaving direction of Pi GPIO pad ``pin`` (wires leave on the component side)."""
    col, odd = (pin - 1) // 2, pin % 2 == 1
    x = -9.5 * PITCH + col * PITCH
    y = HEADER_Y - PITCH / 2 if odd else HEADER_Y + PITCH / 2
    top = _anchor(pi_part, "top")
    c = _pt(top)
    bottom = _pt(_anchor(pi_part, "bottom"))
    n = _unit(tuple(t - b for t, b in zip(c, bottom)))  # out of the component side
    # board x: from the USB port to the PWR port (both on the -y edge); board y = n x x, flipped away from them
    ex = _unit(tuple(a - b for a, b in zip(_pt(_port(pi_part, "J-PWR")), _pt(_port(pi_part, "J-USB")))))
    ey = (n[1] * ex[2] - n[2] * ex[1], n[2] * ex[0] - n[0] * ex[2], n[0] * ex[1] - n[1] * ex[0])
    ctr = tuple((a + b) / 2 for a, b in zip(c, bottom))
    usb = _pt(_port(pi_part, "J-USB"))
    if sum((u - q) * e for u, q, e in zip(usb, ctr, ey)) > 0:
        ey = tuple(-v for v in ey)
    p = _add(_add(c, ex, x), ey, y)
    return p, n


def _pi_housing(bus: Harness, pi_part, link):
    """One 2 x 20 housing on the Pi's header: every signal wire is crimped into it, on its own pin."""
    (p1, n), (p39, _), (p40, _) = (_pad(pi_part, k) for k in (1, 39, 40))
    centre = tuple((a + b) / 2 for a, b in zip(p1, p40))
    j8 = bus.housing("PI GPIO", "dupont-2x20", (_add(centre, n, PinHeader.INSULATOR), n, _unit(_add(p39, p1, -1.0))), link)
    for k in (1, 2, 39, 40):  # the same pin numbers as on the board
        assert math.dist(j8.cavities((k,))[0], _add(_pad(pi_part, k)[0], n, PinHeader.INSULATOR + j8.spec.depth)) < 0.1
    return j8


def _pi_end(j8, pins: Iterable[int], label: str) -> End:
    return j8.end(tuple(pins), f"PI GPIO {'/'.join(map(str, pins))} ({label})")


def _curve(p, dp, q, dq, step: float = 2.0) -> list:
    """A cable from ``p``, leaving along ``dp``, to ``q``, arriving along ``dq``."""
    k = 1.1 * math.dist(p, q)
    n = max(int(k / step), 6)
    out = []
    for i in range(n + 1):
        t = i / n
        h = (2 * t**3 - 3 * t**2 + 1, t**3 - 2 * t**2 + t, 3 * t**2 - 2 * t**3, t**3 - t**2)
        out.append(tuple(h[0] * a + h[1] * k * u + h[2] * b + h[3] * k * v for a, u, b, v in zip(p, dp, q, dq)))
    return out


def _exit(e: End):
    """Where the cable leaves the plug (or the pad) and which way."""
    if e.housing:
        return e.housing.exit(e.pins)
    p, d = _pt(e.target) if not isinstance(e.target, tuple) else e.target[0], _dir(e.target)
    kind = e.connector if e.connector != "auto" else getattr(e.target, "kind", None)
    kind = getattr(kind, "value", kind)
    return (_add(p, d, plug(kind).depth) if kind else tuple(map(float, p))), d


def _breakout(trunk: str, k: int, i: int, n: int):
    """Mouth ``k`` of a sleeve, for cable ``i`` of ``n``: they fan out round its axis."""
    p, d, link = TRUNKS[trunk][0][k]
    d = _unit(d)
    u = _unit((d[1], -d[0], 0.0) if abs(d[2]) < 0.9 else (1.0, 0.0, 0.0))
    v = (d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0])
    t = 2 * math.pi * i / n
    return _add(_add(p, u, 2.2 * math.cos(t)), v, 2.2 * math.sin(t)), d, link


def build_harness(robot, routes: dict | None = None) -> Harness:
    """Every run on ``robot`` (rest pose), in world coordinates. ``routes``: ``harness_routes.json`` by default;
    ``{}`` draws straight lines, which is what the router starts from."""
    parts = _parts(robot)
    bus = Harness(HARNESS, wires=True, strict=True)
    if routes is None:
        routes = json.loads(ROUTES.read_text())
    lines = routes.get("runs", {})
    tails = bus.tails = {}  # run → the way it comes out of the hole its tail starts at
    ways = bus.ways = {}  # run → for each piece to lay, the way the cable leaves its two ends

    def run(name, sec, a: End, b: End, via=None, tail=None, **kw):
        """``tail``: the last stretch, through a hole to the part it lands on, laid by hand; the router ends at its start."""
        a.link, b.link = robot.rigid_body(a.link), robot.rigid_body(b.link)
        if via is not None:
            return bus.run(name, sec, a, b, via, **kw)
        through = tuple(t for t, (_, runs) in TRUNKS.items() if name in runs)
        if name in lines:
            pieces = [(p["from"], p["to"], p["points"]) for p in lines[name]]
            if a.housing:  # the short way from the Pi's housing to the sleeve is not in the file
                at, way = _exit(a)
                if through:
                    q, out, on = _breakout(through[0], 0, list(TRUNKS[through[0]][1]).index(name), len(TRUNKS[through[0]][1]))
                    pieces[0] = (on, None, _curve(at, way, q, _unit(tuple(-v for v in out))))
                else:
                    rest = pieces[0][2]
                    k = next(i for i, p in enumerate(rest) if math.dist(p, at) > 38.0)
                    pieces[0] = (*pieces[0][:2], [*_curve(at, way, rest[k], _unit(_add(rest[k + 1], rest[k], -1.0)))[:-1], *rest[k:]])
        else:
            pieces, ways[name] = [], []
            at, way, on = *_exit(a), a.link
            for t in through:  # up to the nearer mouth of each sleeve, on from the other one
                i, n = list(TRUNKS[t][1]).index(name), len(TRUNKS[t][1])
                near, far = sorted((_breakout(t, k, i, n) for k in (0, 1)), key=lambda m: math.dist(m[0], at))
                pieces.append((on, near[2], [at, near[0]]))
                ways[name].append((way, near[1]))
                at, way, on = far
            pieces.append((on, b.link, [at, _exit(b)[0]]))
            ways[name].append((way, _exit(b)[1]))
        if tail is not None:
            k, m, line = pieces[-1]
            if name in lines:
                pieces[-1:] = [(k, m, [*line, *tail[1:]])] if m is None else [(k, m, line), (m, None, list(tail))]
            else:
                pieces[-1] = (k, m, [*line[:-1], tail[0]])
                tails[name] = _unit(_add(tail[0], tail[1], -1.0))
        if through:
            kw["inside"] = through
        return bus.run(name, sec, a, b, laid=Laid(pieces), **kw)

    labels = {NECK: ("BODY BREAKOUT", "HEAD BREAKOUT"), REAR: ("PI", "REAR BREAKOUT"), FACE: ("PI", "FACE BREAKOUT")}
    for name, (ends, runs) in TRUNKS.items():
        a, b = (End((p, _unit(_add((0, 0, 0), d, -1.0))), connector=None, label=lab, link=link)
                for (p, d, link), lab in zip(ends, labels[name]))
        bundle = bundle_section(f"{name} TRUNK", runs.values())
        run(name, replace(bundle, part_number=sleeve_for(bundle.od).part_number), a, b, braid=True)

    # ------------------------------------------------------------------ servo bus
    drv_link, drv = _find(parts, "BOARD, SERVO DRIVER")
    for side, sock in (("LEFT", "J-SERVO1"), ("RIGHT", "J-SERVO2")):
        chain = [_find(parts, f"STS3215 SERVO, {j}, {side}") for j in ("HIP YAW", "HIP ROLL", "HIP PITCH", "KNEE",
                                                                        "ANKLE")]
        prev = End(_port(drv, sock), label=f"ADAPTER {sock}", link=drv_link)
        if sock == "J-SERVO2":  # Y-splice: J-SERVO2 → splice → right leg + neck chain
            run("BUS-Y", BULK, prev, End((Y_SPLICE, (0.0, -1.0, 0.0)), connector=None, finish="splice",
                                                     label="BUS Y-SPLICE", link=drv_link))
            splice = lambda: End((Y_SPLICE, (0.0, -0.6, 0.8)), connector=None, finish="splice", label="BUS Y-SPLICE", link=drv_link)
            prev = splice()
            nprev = splice()
            for k, name in enumerate(("NECK PITCH", "HEAD PITCH", "HEAD YAW", "HEAD ROLL")):
                link, sv = _find(parts, f"STS3215 SERVO, {name}")
                # the head-yaw servo is fed on its far socket: the other way round the lead rubs the head at full roll
                near, far = ("socket_2", "socket_1") if name == "HEAD YAW" else ("socket_1", "socket_2")
                cur = End(_anchor(sv, near), connector="feetech-3p", label=name, link=link)
                run(f"BUS-N{k + 1}", LEAD if k else BULK, nprev, cur)
                nprev = End(_anchor(sv, far), connector="feetech-3p", label=name, link=link)
        for k, (link, sv) in enumerate(chain):
            lab = sv.name.value.split("SERVO, ")[1]
            # the last lead goes into the ankle's socket right below the knee's one, so it hangs straight
            cur = End(_anchor(sv, "socket_2" if "ANKLE" in lab else "socket_1"), connector="feetech-3p", label=lab, link=link)
            run(f"BUS-{side[0]}{k + 1}", BULK if side == "RIGHT" and not k else LEAD, prev, cur)
            prev = End(_anchor(sv, "socket_2"), connector="feetech-3p", label=lab, link=link)

    # ------------------------------------------------------------------ power
    bat_link, holder = _find(parts, "HOLDER, BATTERY")
    _, bms = _find(parts, "BOARD, BMS")
    _, chg = _find(parts, "BOARD, CHARGER")
    _, sw = _find(parts, "SWITCH, POWER")
    he_link, ubec = _find(parts, "BOARD, UBEC")
    _, pi = _find(parts, "BOARD, COMPUTE")
    bms_top = _pt(_anchor(bms, "top"))
    bms_n = _unit(tuple(t - b for t, b in zip(bms_top, _pt(_anchor(bms, "bottom")))))
    b_pads = (_add(bms_top, (0, 0, -1), 16.0), bms_n)  # B-/B+ at the low end of the board (long side along z)
    p_pads = (_add(bms_top, (0, 0, 1), 16.0), bms_n)  # P-/P+ at the high end
    sw_t = (_pt(_anchor(sw, "terminals")), (0.0, 0.0, -1.0))
    run("PWR-BAT", "silicone-2c-awg18", End(_anchor(holder, "leads"), connector=None, finish="solder", label="CELL HOLDER", link=bat_link),
        End(b_pads, connector=None, finish="solder", label="BMS B-/B+", link=bat_link))
    run("PWR-BMS", "silicone-2c-awg18", End(p_pads, connector=None, finish="solder", label="BMS P-/P+", link=bat_link),
        End(sw_t, connector=None, finish="solder", label="POWER SWITCH", link=bat_link))
    run("PWR-CHG", "silicone-2c-awg20", End(_anchor(chg, "bat"), connector=None, finish="solder", label="CHARGER BAT", link=bat_link),
        End(p_pads, connector=None, finish="solder", label="BMS P-/P+", link=bat_link))
    run("PWR-SERVO", "silicone-2c-awg18", End(sw_t, connector=None, finish="solder", label="POWER SWITCH", link=bat_link),
        End(_port(drv, "J-PWR"), label="ADAPTER J-PWR", link=drv_link))
    run("PWR-HEAD", NECK_RUNS["PWR-HEAD"], End(sw_t, connector=None, finish="solder", label="POWER SWITCH", link=bat_link),
        End(_anchor(ubec, "input"), connector=None, finish="solder", label="UBEC IN", link=he_link))
    run("PWR-PI", "silicone-2c-awg22", End(_anchor(ubec, "output"), connector=None, finish="solder", label="UBEC 5V OUT", link=he_link),
        End(_port(pi, "J-PWR"), label="PI PWR", link=he_link))

    # ------------------------------------------------------------------ Pi data
    run("USB-DRV", NECK_RUNS["USB-DRV"], End(_port(pi, "J-USB"), label="PI USB", link=he_link),
        End(_port(drv, "J-USB"), label="ADAPTER USB-C", link=drv_link))
    _, cam = _find(parts, "CAMERA, FACE")
    cam_back = _pt(_anchor(cam, "back"))
    # The ribbon leaves the Pi backwards, U-turns down to the head floor, runs forward, steps across into the gap between
    # the speaker and the head-roll servo, stands up beside the camera and goes into the camera board's edge. Three 45
    # degree creases; every other bend is about the ribbon's width.
    cam_port, on = _pt(_port(pi, "J-CAM")), robot.rigid_body(he_link)
    x_cam, z_run = cam_back[0] + 0.8, cam_back[2] - 8.5
    run("CAM", "ffc-22-0.5", End(_port(pi, "J-CAM"), label="PI CSI", link=he_link),
        End(((x_cam, cam_back[1] + CAM_HALF_W, cam_back[2]), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)), connector=None,
            finish="attached", label="CAMERA (FFC attached)", link=he_link),
        via=[Via((cam_port[0] - 9.0, cam_port[1], z_run), link=on, label="U-turn under the Pi"),
             _fold((CAM_X, cam_port[1], z_run), on), _fold((CAM_X, CAM_Y, z_run), on),
             Via((x_cam, CAM_Y, z_run), link=on), _fold((x_cam, CAM_Y, cam_back[2]), on)])

    j8 = _pi_housing(bus, pi, robot.rigid_body(he_link))
    imu_link, imu = _find(parts, "BOARD, IMU")
    run("IMU", NECK_RUNS["IMU"], _pi_end(j8, PINS["IMU"], "I2C"),
        End(_port(imu, "J-QT2"), label="BNO055 STEMMA QT", link=imu_link),
        slack=1.01)  # the socket on the sleeve's side; the longest lead sold is 400 mm, the route has its loops in it
    _, amp = _find(parts, "BOARD, AUDIO AMP")
    _, mic = _find(parts, "BOARD, MICROPHONE")
    n, pins = BOARD_PINS["AMP"]
    top = _add(_add(_pt(_anchor(amp, "top")), (0.0, 1.0, 0.0), AMP_HEADER), (0.0, 0.0, 1.0), PinHeader.INSULATOR)
    plug_ = bus.housing("MAX98357A", f"dupont-{n}", (top, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)), robot.rigid_body(he_link))
    run("AMP", RIBBON_5, _pi_end(j8, PINS["AMP"], "I2S"), plug_.end(pins, "MAX98357A HEADER"))
    n, pins = BOARD_PINS["MIC"]
    row = _add(_pt(_anchor(mic, "top")), (0.0, 1.0, 0.0), MIC_PADS)
    row = _add(row, (1.0, 0.0, 0.0), 2.54 * (sum(pins) / len(pins) - (n + 1) / 2))
    run("MIC", RIBBON_5, _pi_end(j8, PINS["MIC"], "I2S"),
        End((row, (0.0, 0.0, 1.0), (1.0, 0.0, 0.0)), connector=None, finish="solder", pitch=2.54, pins=pins,
            label="I2S MIC PADS", link=he_link))
    _, spk = _find(parts, "SPEAKER, HEAD")
    run("SPK", "hookup-2c-awg28", End(_port(amp, "J2"), label="AMP SPEAKER TERMINAL", link=he_link),
        End((_pt(_anchor(spk, "terminals")), (0.0, -1.0, 0.0)), connector=None, finish="solder", label="SPEAKER", link=he_link))
    for side in ("LEFT", "RIGHT"):
        _, led = _find(parts, f"LED, EYE, {side}")
        run(f"EYE-{side[0]}", "hookup-2c-awg28", _pi_end(j8, PINS[f"EYE-{side[0]}"], f"{side} EYE"),
            End((_pt(_anchor(led, "base")), (-1.0, 0.0, 0.0)), connector=None, finish="solder", label=f"EYE LED {side}", link=he_link))
        ant_link, sg = _find(parts, f"SG90 SERVO, ANTENNA, {side}")
        # the servo's own lead comes out of the side of its case, 3.25 above the base (cadbuildr.robotics HobbyServo)
        ear1, ear2, base = (_pt(_anchor(sg, k)) for k in ("ear_1", "ear_2", "base"))
        x, up = _unit(_add(ear2, ear1, -1.0)), tuple(-v for v in _dir(_anchor(sg, "base")))
        y = (up[1] * x[2] - up[2] * x[1], up[2] * x[0] - up[0] * x[2], up[0] * x[1] - up[1] * x[0])
        tip = _add(_add(base, up, 3.25), x, -(11.4 + 12.0))
        run(f"ANT-{side[0]}", "sg90-lead", _pi_end(j8, PINS[f"ANT-{side[0]}"], f"{side} ANTENNA PWM"),
            End((tip, tuple(-v for v in x), y), connector=None, finish="attached", pitch=1.0,
                label=f"SG90 {side} LEAD", link=ant_link))
        foot_link, fs = _find(parts, f"SWITCH, FOOT CONTACT, {side}")
        com, no = (_pt(_anchor(fs, f"term_{k}")) for k in ("com", "no"))
        x, z = WIRE_HOLE  # through the upright on the inner side of the foot, over the deck, one wire to each terminal
        wall, way = (HOLE_WALLS[0], 1.0) if side == "LEFT" else (HOLE_WALLS[1], -1.0)
        wall = wall if side == "LEFT" else com[1] - 82.0 + wall
        run(f"FOOT-{side[0]}", "hookup-2c-awg28", _pi_end(j8, PINS[f"FOOT-{side[0]}"], f"{side} FOOT"),
            End((tuple((a + b) / 2 for a, b in zip(com, no)), (0.0, -way, 0.4)), connector=None, finish="solder", pitch=math.dist(com, no),
                label=f"FOOT SWITCH {side} COM/NO", link=foot_link),
            tail=_rounded([(x, wall - way * 4.0, z), (x, wall + way * 5.0, z), (x, com[1] - way * 7.0, z),
                           tuple((a + b) / 2 for a, b in zip(com, no))]))

    for t in routes.get("ties", []):
        bus.ties.append(Tie(tuple(t["point"]), tuple(t["along"]), t["diameter"], t["link"],
                            tuple(t["wall"]) if t.get("wall") else None))
    return bus.resolve(None)


def attach(robot, bus: Harness):
    """Make every link carry its cable pieces and plugs (rest-pose world coordinates), so ``robot.build`` /
    MJCF / ROM see them. Wraps each link factory; ``robot.py`` is untouched."""
    for name, link in robot.links.items():
        make = link.make
        link.make = (lambda m=make, n=name: [*m(), *bus.link_parts(n)])
    return robot


def purchase_rows(bus: Harness) -> list[dict]:
    """What to buy for the harness (``cadbuildr.motion.project.BomLine`` fields)."""
    return bus.bom_rows()


__all__ = ["HARNESS", "NECK", "NECK_RUNS", "TRUNKS", "PINS", "ROUTES", "Y_SPLICE", "build_harness", "attach", "purchase_rows"]
