"""The Open Duck Mini v2 wiring harness, routed on the robot (``cadbuildr.electronics.cables``).

Every run goes from a real device port or terminal of a library part in ``build_robot()`` to another, crossing each
moving joint with a service loop, so the cut list, connector list and BOM lines come from the routed geometry.

Runs (``OD-0900 HARNESS``):

- Servo bus (``servo-3c-awg24``, Molex 5264-03 / ``feetech-3p`` both ends): adapter J-SERVO1 → left leg chain,
  J-SERVO2 → right leg chain (hip yaw → hip roll → hip pitch → knee → ankle). Upstream's wiring diagram
  (docs/open_duck_mini_v2_wiring_diagram.drawio) has one motor control board with three bus runs (left leg, right
  leg, neck), but the adapter has two sockets and every STS3215 has two: so J-SERVO2 goes to a soldered Y-splice
  (``Y_SPLICE``, heat-shrunk, in the trunk next to the board) that feeds the right leg and the neck chain (neck
  pitch → head pitch → head yaw → head roll). Our choice, not upstream's drawing.
- Power (``silicone-2c-awg18``): 2S holder leads → BMS B±; BMS P± → power switch; switch → servo adapter screw
  terminal; switch → head UBEC (``silicone-2c-awg20``, over the four neck joints); charger → BMS P±; UBEC 5 V → Pi
  micro-USB power.
- Pi (head): micro-USB data → adapter USB-C (``usb-micro-cable``); camera FFC (``ffc-22-0.5``); GPIO pads → BNO055
  (STEMMA QT, ``jst-sh-4``), MAX98357A amp, I2S microphone, eye LEDs, antenna SG90s, foot switches.

Sources: pin map = upstream assembly guide, "Pin mapping on the Pi Zero header"
(https://github.com/apirrone/Open_Duck_Mini/blob/v2/docs/assembly_guide.md). The I2S microphone is not in that table:
it shares the amp's BCLK / LRC and takes DOUT on GPIO 20 (pin 38), 3V3 on pin 17 and GND on pin 39 (Adafruit I2S
MEMS microphone guide wiring). Pi Zero 2 W GPIO pads: 2 x 20 at 2.54 mm, centred on the long edge, row centre
3.5 mm in from it (Raspberry Pi Zero 2 W mechanical drawing); no header is fitted, wires are soldered to the pads.

Use::

    from open_duck.harness import build_harness, attach
    robot = build_robot(); bus = build_harness(robot); attach(robot, bus)   # cables ride their links
    bus.findings(); bus.reach(robot); bus.write("out/harness")
"""

from __future__ import annotations

import math
from typing import Iterable

from cadbuildr.electronics.cables import End, Harness, ServiceLoop, Via
from cadbuildr.electronics.cables.catalog import SECTIONS, custom_round, section
from cadbuildr.electronics.cables.harness import _point_of, _rot, _tf

HARNESS = "OD-0900 HARNESS, OPEN DUCK"
Y_SPLICE = 30.0  # mm out of J-SERVO2 to the bus Y-splice (solder + heat shrink, three 3-core tails)

# Pi Zero 2 W GPIO pad pitch and position (board frame of RaspberryPiZero2W: long side along x, ports on -y)
PITCH = 2.54
HEADER_Y = 15.0 - 3.5  # header row centre, 3.5 mm in from the +y edge (board 65 x 30)

# ---------------------------------------------------------------------------- pin map (upstream assembly guide)
PINS = {
    "IMU": (1, 3, 5, 9),  # 3V3, SDA, SCL, GND
    "AMP": (35, 12, 40, 6, 2),  # LRC, BCLK, DIN, GND, VIN 5 V
    "MIC": (17, 39, 12, 38, 35),  # 3V3, GND, BCLK, DOUT (GPIO 20), LRC — our assignment, see module doc
    "EYE-L": (16, 6),  # anode GPIO 23, common cathode GND
    "EYE-R": (18, 14),  # anode GPIO 24, GND (pin 14: pin 6 already carries two wires)
    "ANT-L": (32, 2, 6),  # PWM GPIO 12, 5 V, GND
    "ANT-R": (33, 4, 34),  # PWM GPIO 13, 5 V (pin 4), GND (pin 34)
    "FOOT-L": (15, 9),  # GPIO 22, GND
    "FOOT-R": (13, 25),  # GPIO 27, GND (pin 25)
}

# Cable colours in the viewer, by run family (the jacket colours one would buy: orange servo ribbon, red power
# pairs, blue signal hookup, grey USB, tan FFC).
COLORS = {"BUS": "#f28c28", "PWR": "#d62828", "USB": "#8a8f98", "CAM": "#d9c27a", "": "#2f6fdb"}

RIBBON_5 = custom_round("hookup-5c-awg28", conductors=5, od=3.2, awg=28, description="5-core 28 AWG hookup cable, round")
# Harness.bom_rows looked sections up by name in the catalogue in older electronics releases; registering it here
# is harmless in newer ones.
SECTIONS.setdefault(RIBBON_5.name, RIBBON_5)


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


def _turn(end: End, toward, radius: float):
    """A waypoint that lets the cable turn back from a plug that faces away from where it goes: one bend
    diameter out of the lead, beside it (``None`` when the next point is ahead of the plug anyway)."""
    p, d = (end.target[0] if isinstance(end.target, tuple) else _pt(end.target)), _dir(end.target)
    out = _add(p, d, end.lead)
    w = tuple(t - o for t, o in zip(toward, out))
    along = sum(x * y for x, y in zip(w, d))
    if along > 0.3 * math.sqrt(sum(x * x for x in w)):
        return None
    side = tuple(x - along * y for x, y in zip(w, d))
    side = _unit(side) if math.sqrt(sum(x * x for x in side)) > 1e-6 else _unit((d[1], -d[0], 0.5))
    return Via(_add(_add(out, d, radius), side, 2.2 * radius), link=end.link, label="turn")


def _fold(p, link) -> Via:
    """A 45° crease in a flat cable (``Via(fold=True)``; a plain via on older electronics releases)."""
    try:
        return Via(p, link=link, label="45 deg fold", fold=True)
    except TypeError:
        return Via(p, link=link, label="45 deg fold")


def _add(a, b, s=1.0):
    return tuple(x + s * y for x, y in zip(a, b))


def _unit(v):
    n = math.sqrt(sum(x * x for x in v)) or 1.0
    return tuple(x / n for x in v)


# ============================================================================ joints between two links
def _chain_up(robot, link: str) -> list[str]:
    out = [link]
    while (j := robot.parent_joint(out[-1])) is not None:
        out.append(j.parent)
    return out


def _joints_between(robot, a: str, b: str):
    """Joints crossed going from link ``a`` to link ``b`` through the tree: (joint, from_link, to_link)."""
    up_a, up_b = _chain_up(robot, a), _chain_up(robot, b)
    common = next(l for l in up_a if l in up_b)
    path = []
    for l in up_a[: up_a.index(common)]:
        j = robot.parent_joint(l)
        path.append((j, j.child, j.parent))
    down = []
    for l in up_b[: up_b.index(common)]:
        j = robot.parent_joint(l)
        down.append((j, j.parent, j.child))
    return path + down[::-1]


def _perp(v, ref):
    """Unit part of ``v`` perpendicular to unit ``ref`` (any perpendicular if ``v`` is along it)."""
    k = sum(x * y for x, y in zip(v, ref))
    w = tuple(x - k * y for x, y in zip(v, ref))
    if math.sqrt(sum(x * x for x in w)) < 1e-6:
        w = (ref[1], -ref[0], 0.3) if abs(ref[2]) < 0.9 else (1.0, 0.0, 0.0)
        return _perp(w, ref)
    return _unit(w)


def _lead_out(end: End):
    """Where the straight lead out of an end's plug stops (the first point the route may bend at)."""
    p = end.target[0] if isinstance(end.target, tuple) else _pt(end.target)
    return _add(p, _dir(end.target), end.lead or 0.0)


def _crossing(robot, a: End, b: End, sec, off: float = 28.0) -> list:
    """Vias + a service loop at every moving joint between the links of ends ``a`` and ``b``.

    The run passes ``off`` mm from each pivot. The loop's chord lies along the run's local direction (previous
    station → next, stations = the plug lead-outs and the pivots), so the cable enters and leaves the loop nearly
    straight; the loop bulges along the joint axis and takes the length change over the joint's range plus a
    margin. Chord and loop are sized from the section's moving bend radius."""
    r_mov = sec.min_bend_radius(True)
    span = max(36.0, 2.6 * r_mov)
    loop_min = max(70.0, 3.6 * r_mov)
    moving = [(j, frm, to) for j, frm, to in _joints_between(robot, a.link, b.link) if j.kind != "fixed"]
    stations = [_lead_out(a)] + [tuple(j.origin) for j, _, _ in moving] + [_lead_out(b)]
    out = []
    for k, (j, frm, to) in enumerate(moving, start=1):
        c = _unit(tuple(n - p for p, n in zip(stations[k - 1], stations[k + 1])))
        lo, hi = j.limits or (-math.pi / 2, math.pi / 2)
        extra = round(max(loop_min, off * (hi - lo) + 30.0))
        p = _add(j.origin, _perp(c, j.axis), off)
        out += [Via(_add(p, c, -span / 2), link=robot.rigid_body(frm), label=f"{j.name} in"),
                ServiceLoop(extra, toward=_perp(j.axis, c)),
                Via(_add(p, c, span / 2), link=robot.rigid_body(to), label=f"{j.name} out")]
    return out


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


def _pi_end(pi_part, link, pins: Iterable[int], label: str) -> End:
    pins = tuple(pins)
    pts = [_pad(pi_part, k)[0] for k in pins]
    p = tuple(sum(c) / len(pts) for c in zip(*pts))
    return End((p, _pad(pi_part, pins[0])[1]), connector=None, label=f"PI GPIO {'/'.join(map(str, pins))} ({label})",
               link=link)


def build_harness(robot) -> Harness:
    """Route every run on ``robot`` (rest pose) and resolve it in world coordinates."""
    parts = _parts(robot)
    bus = Harness(HARNESS)

    def run(name, sec, a: End, b: End, via=None, **kw):
        sec = section(sec)
        a.link, b.link = robot.rigid_body(a.link), robot.rigid_body(b.link)
        lead = 1.6 * 1.5 * sec.min_bend_radius()  # straight out of the plug for a full corner at the route radius
        for e in (a, b):
            e.lead = max(e.lead or 0.0, lead)
        v = _crossing(robot, a, b, sec) if via is None else list(via)
        R = 1.5 * sec.min_bend_radius()
        first = v[0].target if v else _lead_out(b)
        last = v[-1].target if v else _lead_out(a)
        ta, tb = _turn(a, first, R), _turn(b, last, R)
        v = ([ta] if ta else []) + v + ([tb] if tb else [])
        kw.setdefault("color", next(c for k, c in COLORS.items() if name.startswith(k)))
        return bus.run(name, sec, a, b, v, **kw)

    # ------------------------------------------------------------------ servo bus
    drv_link, drv = _find(parts, "BOARD, SERVO DRIVER")
    for side, sock in (("LEFT", "J-SERVO1"), ("RIGHT", "J-SERVO2")):
        chain = [_find(parts, f"STS3215 SERVO, {j}, {side}") for j in ("HIP YAW", "HIP ROLL", "HIP PITCH", "KNEE",
                                                                        "ANKLE")]
        prev = End(_port(drv, sock), label=f"ADAPTER {sock}", link=drv_link)
        if sock == "J-SERVO2":  # Y-splice: J-SERVO2 → splice → right leg + neck chain
            sp = _add(_pt(_port(drv, sock)), _dir(_port(drv, sock)), Y_SPLICE)
            run("BUS-Y", "servo-3c-awg24", prev, End((sp, _dir(_port(drv, sock))), connector=None,
                                                     label="BUS Y-SPLICE", link=drv_link))
            splice = lambda: End((sp, (0.0, 0.0, 1.0)), connector=None, label="BUS Y-SPLICE", link=drv_link)
            prev = splice()
            nprev = splice()
            for k, name in enumerate(("NECK PITCH", "HEAD PITCH", "HEAD YAW", "HEAD ROLL")):
                link, sv = _find(parts, f"STS3215 SERVO, {name}")
                cur = End(_anchor(sv, "bus_1"), connector="feetech-3p", label=name, link=link)
                run(f"BUS-N{k + 1}", "servo-3c-awg24", nprev, cur)
                nprev = End(_anchor(sv, "bus_2"), connector="feetech-3p", label=name, link=link)
        for k, (link, sv) in enumerate(chain):
            lab = sv.name.value.split("SERVO, ")[1]
            cur = End(_anchor(sv, "bus_1"), connector="feetech-3p", label=lab, link=link)
            run(f"BUS-{side[0]}{k + 1}", "servo-3c-awg24", prev, cur)
            prev = End(_anchor(sv, "bus_2"), connector="feetech-3p", label=lab, link=link)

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
    run("PWR-BAT", "silicone-2c-awg18", End(_anchor(holder, "leads"), connector=None, label="CELL HOLDER", link=bat_link),
        End(b_pads, connector=None, label="BMS B-/B+", link=bat_link))
    run("PWR-BMS", "silicone-2c-awg18", End(p_pads, connector=None, label="BMS P-/P+", link=bat_link),
        End(sw_t, connector=None, label="POWER SWITCH", link=bat_link))
    run("PWR-CHG", "silicone-2c-awg20", End(_anchor(chg, "bat"), connector=None, label="CHARGER BAT", link=bat_link),
        End(p_pads, connector=None, label="BMS P-/P+", link=bat_link))
    run("PWR-SERVO", "silicone-2c-awg18", End(sw_t, connector=None, label="POWER SWITCH", link=bat_link),
        End(_port(drv, "J-PWR"), label="ADAPTER J-PWR", link=drv_link))
    run("PWR-HEAD", "silicone-2c-awg20", End(sw_t, connector=None, label="POWER SWITCH", link=bat_link),
        End(_anchor(ubec, "input"), connector=None, label="UBEC IN", link=he_link))
    run("PWR-PI", "silicone-2c-awg22", End(_anchor(ubec, "output"), connector=None, label="UBEC 5V OUT", link=he_link),
        End(_port(pi, "J-PWR"), label="PI PWR", link=he_link))

    # ------------------------------------------------------------------ Pi data
    run("USB-DRV", "usb-micro-cable", End(_port(pi, "J-USB"), label="PI USB", link=he_link),
        End(_port(drv, "J-USB"), label="ADAPTER USB-C", link=drv_link))
    _, cam = _find(parts, "CAMERA, FACE")
    cam_back = _pt(_anchor(cam, "back"))
    cam_n = _unit(tuple(b - f for b, f in zip(cam_back, _pt(_anchor(cam, "face")))))
    # The ribbon leaves the Pi backwards, U-turns down under the board, runs forward, then steps across to the
    # camera with two 45° creases (fold waypoints): every other bend is about the ribbon's width axis.
    cam_port = _pt(_port(pi, "J-CAM"))
    z_run = cam_back[2]  # run at the camera connector height: the only height change is the U-turn
    x_fold = cam_back[0] - 25.0
    run("CAM", "ffc-22-0.5", End(_port(pi, "J-CAM"), label="PI CSI", link=he_link),
        End((cam_back, cam_n), connector=None, label="CAMERA (FFC attached)", link=he_link),
        via=[Via((cam_port[0] - 14.0, cam_port[1], z_run), link=robot.rigid_body(he_link), label="U-turn under the Pi"),
             _fold((x_fold - 12.0, cam_port[1], z_run), robot.rigid_body(he_link)),
             _fold((x_fold - 12.0, cam_back[1], z_run), robot.rigid_body(he_link))])

    imu_link, imu = _find(parts, "BOARD, IMU")
    run("IMU", "hookup-4c-awg26", _pi_end(pi, he_link, PINS["IMU"], "I2C"),
        End(_port(imu, "J-QT1"), label="BNO055 STEMMA QT", link=imu_link))
    _, amp = _find(parts, "BOARD, AUDIO AMP")
    _, mic = _find(parts, "BOARD, MICROPHONE")
    for key, board, lab in (("AMP", amp, "MAX98357A"), ("MIC", mic, "I2S MIC")):
        top = _pt(_anchor(board, "top"))
        run(key, RIBBON_5, _pi_end(pi, he_link, PINS[key], "I2S"),
            End(((top[0] - 6.0, top[1], top[2]), (0.0, 0.0, -1.0)), connector=None, label=f"{lab} PADS", link=he_link))
    _, spk = _find(parts, "SPEAKER, HEAD")
    run("SPK", "hookup-2c-awg26", End(_port(amp, "J2"), label="AMP SPEAKER TERMINAL", link=he_link),
        End((_pt(_anchor(spk, "terminals")), (0.0, -1.0, 0.0)), connector=None, label="SPEAKER", link=he_link))
    for side in ("LEFT", "RIGHT"):
        _, led = _find(parts, f"LED, EYE, {side}")
        run(f"EYE-{side[0]}", "hookup-2c-awg26", _pi_end(pi, he_link, PINS[f"EYE-{side[0]}"], f"{side} EYE"),
            End((_pt(_anchor(led, "base")), (-1.0, 0.0, 0.0)), connector=None, label=f"EYE LED {side}", link=he_link))
        ant_link, sg = _find(parts, f"SG90 SERVO, ANTENNA, {side}")
        base = _pt(_anchor(sg, "base"))
        run(f"ANT-{side[0]}", "hookup-3c-awg26", _pi_end(pi, he_link, PINS[f"ANT-{side[0]}"], f"{side} ANTENNA PWM"),
            End((base, _unit(tuple(p - b for p, b in zip(_pt(_anchor(pi, "top")), base)))), connector=None,
                label=f"SG90 {side} LEAD", link=ant_link))
        foot_link, fs = _find(parts, f"SWITCH, FOOT CONTACT, {side}")
        run(f"FOOT-{side[0]}", "hookup-2c-awg26", _pi_end(pi, he_link, PINS[f"FOOT-{side[0]}"], f"{side} FOOT"),
            End(_anchor(fs, "term_com"), connector=None, label=f"FOOT SWITCH {side} COM/NO", link=foot_link))

    return bus.resolve(None)


def attach(robot, bus: Harness):
    """Make every link carry its cable pieces and plugs (rest-pose world coordinates), so ``robot.build`` /
    MJCF / ROM see them. Wraps each link factory; ``robot.py`` is untouched."""
    for name, link in robot.links.items():
        make = link.make
        link.make = (lambda m=make, n=name: [*m(), *bus.link_parts(n)])
    return robot


__all__ = ["HARNESS", "PINS", "Y_SPLICE", "build_harness", "attach"]
