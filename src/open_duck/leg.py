"""Legs: hip yoke (yaw output → roll servo), hip-pitch bracket, thigh, shin and foot.

Upstream layout, kept: every knee/ankle servo has its drive horn on +y, so the right thigh, shin and foot are the
left ones translated (``RIGHT_LEG_DY``) and share their part numbers; the hip yoke is translated too; only the
hip-pitch bracket and the thigh cover are mirrored (own LEFT/RIGHT numbers).

Each leg segment (thigh, shin) is two 3 mm plates bolted to the horns of the joint above (drive side +y, idler
side −y) that clamp the next servo's upper end with case screws, tied by a spacer. Part numbers: ``OD-02xx``
left-only, ``OD-03xx`` right-only, ``OD-04xx`` common to both legs.
"""

from __future__ import annotations

import math

from cadbuildr.motion import geom
from cadbuildr.motion.fasteners import Site

from open_duck import purchased as buy
from open_duck.features import box, horn_holes, insert_boss, new_part, place_local, servo_pocket
from open_duck.params import (STS_STEP_L, COLOR, FDM, FOOT, JOINTS, LEG, RIGHT_LEG_DY, SERVOS, SIDE, STS, ServoSite,
                              face_of, mount_hole)
from open_duck.sources import PLA15, TPU40, bought, printed

PLATE = LEG["sheet_t"]
CL = FDM["clear_case"]


def _shift(parts, dy: float):
    """Translate parts modeled at the left-leg position (identical geometry → same part number)."""
    if dy:
        for p in parts:
            p.frame.position = [p.frame.position[0], p.frame.position[1] + dy, p.frame.position[2]]
    return parts


def _sv(name: str) -> ServoSite:
    return SERVOS[name]


def _horn_screws(sv: ServoSite, a_head: float, length: float, label: str, idler: bool = False):
    """4 × M3 through a plate into the horn's taps; heads seat at servo-frame A = ``a_head`` and point toward
    the horn (−A on the drive side, +A on the idler side)."""
    r = STS["horn_bc"] / 2
    d = tuple(-c for c in sv.A) if not idler else sv.A
    out = []
    for k in range(4):
        ang = k * math.pi / 2
        seat = tuple(sv.at(a_head)[j] + r * (math.cos(ang) * sv.L[j] + math.sin(ang) * sv.W[j]) for j in range(3))
        out.append(buy.screw_m3(Site(seat, d), length, f"HORN, {label}, {k + 1}"))
    return out


def _case_screws(sv: ServoSite, a_face: float, which: tuple[int, ...], label: str, outward: int,
                 head_off: float | None = None, length: int = 8):
    """Servo case self-tapping screws (ship with the STS3215) at the case holes on the face at servo-frame A
    ``a_face`` (0 = top face, −height = bottom face); heads ``PLATE`` mm outside, ``outward`` = +1 / −1 along A."""
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw
    from cadbuildr.motion.fasteners import place_screw

    out = []
    for i in which:
        l, w = mount_hole(face_of(a_face), i)
        seat = sv.at(a_face + outward * (PLATE + CL if head_off is None else head_off), l, w)
        pn = "STS-SCREW-M2X8" if length == 8 else f"ST-M2X{length}"
        name = bought(f"{pn} SCREW, CASE, {label}, {i + 1}", pn, 0.3 if length == 8 else 0.4, 0.0 if length == 8 else 0.04,
                      "self-tapping M2 x 8, ships with the STS3215" if length == 8 else f"self-tapping M2 x {length} (PT)")
        d = tuple(-outward * c for c in sv.A)
        out.append(buy.register(place_screw(lambda: DIN912Screw("M2", length, with_thread=False), Site(seat, d), name),
                                "screw", seat, d, length, 1.0))
    return out


def _case_holes(part, sv: ServoSite, a0: float, a1: float, which: tuple[int, ...]):
    i = sv.axis_index()
    face = face_of((a0 + a1) / 2)
    for k in which:
        l, w = mount_hole(face, k)
        geom.cyl(part, sv.at(0, l, w), i, FDM["m2_clear"] / 2, sv.a_coord(a0), sv.a_coord(a1), cut=True)


# ============================================================================================ hip yoke
YAW_L, ROLL_L = _sv("left_hip_yaw"), _sv("left_hip_roll")
HORN_FACE_Z = YAW_L.O[2] - STS["drive_horn"][1]  # yaw drive-horn face, 45.94
CAP_Z = (25.9, 44.4)  # cap top 0.39 under the trunk frame's floor (44.79); a boss rises to the horn face
CAP_PLATE = 3.0
CAP_BOSS_R = 11.25  # turns inside the frame floor's Ø23.5 horn pass
HORN_SCREW_A = YAW_L.O[2] - (CAP_Z[1] - CAP_PLATE)  # servo-frame A of the plate's underside (screw heads)
CRADLE_BASE = (-13.38, ROLL_L.at(0, -STS["out_from_end"])[2] - CL)  # bearing inner-race shoulder → servo end
HIP_TAB_X = (-25.0, -13.0)


def hip_upper() -> "Part":
    """Cap over the roll servo's upper end, bolted to the hip-yaw drive horn (4 × M3 from inside the cap)."""
    sv = ROLL_L
    p = new_part("OD-0401 BRACKET, HIP, UPPER")
    lo, hi = sv.case_box(CL)
    w = 2.1
    box(p, (lo[0] - w, lo[1] - w, CAP_Z[0]), (hi[0] + w, hi[1] + w, CAP_Z[1]), r=2.0)
    # side tabs (±y) for the two M3 screws from the lower cradle (inserts from below)
    for y0, y1 in ((lo[1] - 6.0, lo[1]), (hi[1], hi[1] + 6.0)):
        box(p, (HIP_TAB_X[0], y0, CAP_Z[0]), (HIP_TAB_X[1], y1, CAP_Z[0] + 8.0))
    # pocket: servo + screw-head cavity up to the horn plate
    servo_pocket(p, sv, l=(-STS["out_from_end"], CAP_Z[1] - CAP_PLATE - sv.O[2]))
    geom.cyl(p, YAW_L.O, 2, CAP_BOSS_R, CAP_Z[1] - 0.01, HORN_FACE_Z)
    horn_holes(p, YAW_L, STS["drive_horn"][1], HORN_SCREW_A + 0.1)
    _case_holes(p, sv, 0.0, 2.2, (2, 3))  # top face (+x) far pilots, L = 29.06
    _case_holes(p, sv, -STS["height"] - 2.2, -STS["height"], (2, 3))  # bottom face (−x)
    for yc in (lo[1] - 3.0, hi[1] + 3.0):  # cap → cradle screws go down through the tabs, heads in counterbores
        c = ((HIP_TAB_X[0] + HIP_TAB_X[1]) / 2, yc, 0)
        geom.cyl(p, c, 2, FDM["m3_clear"] / 2, CAP_Z[0] - 0.1, CAP_Z[0] + 8.1, cut=True)
        geom.cyl(p, c, 2, FDM["m3_cbore"] / 2, CAP_Z[0] + 4.0, CAP_Z[0] + 8.1, cut=True)
    printed(p.name.value, PLA15, orientation="+z face down (horn plate on the bed)")
    return p


def hip_lower() -> "Part":
    """Cradle under the roll servo: side walls (±y), base on the trunk's 6804 bearing (Ø20 pin), tabs taking the
    cap's screws (from above) in inserts."""
    sv = ROLL_L
    p = new_part("OD-0402 BRACKET, HIP, LOWER")
    lo, hi = sv.case_box(CL)
    w = 2.1
    # upstream roll_motor_bottom: walls y 19.6 / 50.4 outside, x −33.5 … −4.5 up to z 11.2 with an ear back to
    # x −36.5 above z 5.2 and a rounded front top corner; base z −13.2 (ours on the bearing's inner race at −13.38) with rounded outer edges
    x0, x1 = -33.5, -4.5
    yo = (19.6, 50.4)
    base = [(yo[0], CRADLE_BASE[1] + 0.01), (yo[0], -11.2), (yo[0] + 0.6, -12.4), (yo[0] + 2.0, CRADLE_BASE[0]),
            (yo[1] - 2.0, CRADLE_BASE[0]), (yo[1] - 0.6, -12.4), (yo[1], -11.2), (yo[1], CRADLE_BASE[1] + 0.01)]
    geom.prism(p, 0, base, x0, x1)
    wall = [(x0, CRADLE_BASE[1]), (x1, CRADLE_BASE[1]), (x1, 8.5), (x1 - 1.2, 10.7), (x1 - 3.0, 11.2),
            (x0 - 3.0, 11.2), (x0 - 3.0, 5.2), (x0 - 0.7, 5.2), (x0, 4.4)]
    for y0, y1 in ((yo[0], lo[1]), (hi[1], yo[1])):
        geom.prism(p, 1, wall, y0, y1)
        box(p, (HIP_TAB_X[0], y0, 0.0), (HIP_TAB_X[1], y1, CAP_Z[0] - 0.3))  # column up to the cap tab
    for y0, y1 in ((lo[1] - 6.0, yo[0]), (yo[1], hi[1] + 6.0)):  # tab block carrying the insert
        box(p, (HIP_TAB_X[0], y0, CAP_Z[0] - 8.3), (HIP_TAB_X[1], y1, CAP_Z[0] - 0.3))
    cx, cy = YAW_L.O[0], YAW_L.O[1]
    geom.cyl(p, (cx, cy, 0), 2, 9.95, -20.38, CRADLE_BASE[0] + 0.01)  # pin in the bearing bore (Ø20)
    servo_pocket(p, sv)
    for yc in (lo[1] - 3.0, hi[1] + 3.0):  # inserts for the cap's screws (from above: the walls stay whole)
        insert_boss(p, ((HIP_TAB_X[0] + HIP_TAB_X[1]) / 2, yc, 0), 2, CAP_Z[0] - 0.3, CAP_Z[0] - 8.3)
    printed(p.name.value, PLA15, orientation="-z face down (base on the bed)")
    return p


def hip_fasteners(tag: str):
    sv = ROLL_L
    lo, hi = sv.case_box(CL)
    out = _horn_screws(YAW_L, HORN_SCREW_A, 8, f"HIP YAW, {tag}", idler=False)
    # cap → cradle: 2 × M3x8 down through the cap's tabs (heads in 4 mm counterbores) into the cradle's inserts
    for k, yc in enumerate((lo[1] - 3.0, hi[1] + 3.0)):
        c = ((HIP_TAB_X[0] + HIP_TAB_X[1]) / 2, yc, CAP_Z[0] + 4.0)
        out.append(buy.screw_m3(Site(c, (0, 0, -1)), 8, f"HIP CAP, {tag}, {k + 1}"))
        out.append(buy.insert_m3((c[0], c[1], CAP_Z[0] - 0.3), (0, 0, -1), f"HIP CRADLE, {tag}, {k + 1}"))
    out += _case_screws(sv, 0.0, (2, 3), f"HIP ROLL, TOP, {tag}", +1)
    out += _case_screws(sv, -STS["height"], (2, 3), f"HIP ROLL, BOTTOM, {tag}", -1)
    return out


# ============================================================================================ pelvis
PLUG_ROOM_R = 11.0  # the servo's two bus sockets start 11.3 from its output axis (purchased.BUS_X − half a plug)


def _plug_room(part, sv: ServoSite, lo: float, hi: float):
    """Cut everything of ``part`` that could stand in front of the servo's two bus sockets, between world ``lo`` and
    ``hi`` along the output axis: the half on the sockets' side, outside a Ø22 hub round the axis. The part turns about
    that axis, so a round hub keeps the plugs and their wires free over the joint's whole range."""
    i = sv.axis_index()
    u, v = (k for k in range(3) if k != i)
    arc = [(PLUG_ROOM_R * math.cos(math.radians(t)), PLUG_ROOM_R * math.sin(math.radians(t))) for t in range(0, 181, 15)]
    pts = [(40.0, 0.0), (40.0, 40.0), (-40.0, 40.0), (-40.0, 0.0)] + arc[::-1]  # (across, toward the sockets)
    world = [sv.at(0, l, w) for w, l in pts]
    geom.prism(part, i, [(q[u], q[v]) for q in world], lo, hi, cut=True)


def pelvis(side: str) -> "Part":
    """Hip-pitch bracket: plates on the roll horns (drive +x, idler −x), a wall, and a cradle round the pitch
    servo's far end. Mirrored left / right."""
    s = 1 if side == "l" else -1
    roll, pitch = _sv(f"{'left' if s > 0 else 'right'}_hip_roll"), _sv(f"{'left' if s > 0 else 'right'}_hip_pitch")
    pn = "OD-0211" if s > 0 else "OD-0311"
    p = new_part(f"{pn} BRACKET, HIP PITCH, {SIDE[side]}")
    yc = roll.O[1]
    zc = roll.O[2]

    xf0 = roll.a_coord(STS["drive_horn"][1])  # 0.05: drive horn face
    xb1 = roll.a_coord(-STS["height"]) - CL  # −37.9: 0.3 off the roll servo's bottom face
    xb0 = xb1 - 5.0
    yo = pitch.a_coord(0.0) + s * (CL + 2.5)  # outer tab end (left: 110.0)
    zl, zh = pitch.O[2] - STS["width"] / 2 - CL - PLATE, pitch.O[2] + STS["width"] / 2 + CL + PLATE
    # front plate on the drive horn (5 mm), full width to the outer tab
    ya, yb = sorted((yc - s * 11.0, yo))
    box(p, (xf0, ya, zl), (xf0 + 5.0, yb, zh), r=3.0)
    # back plate on the idler horn, low enough to pass under the hip cap when rolled 25°
    ya2, yb2 = sorted((yc - s * 11.0, yc + s * 17.0))
    box(p, (xb0, ya2, zc - 13.0), (xb1, yb2, zc + 13.0), r=3.0)
    ya3, yb3 = sorted((yc + s * 16.0, yc + s * 32.4))
    box(p, (xb0, ya3, zl), (xb1, yb3, zc + 5.0))
    _plug_room(p, roll, xb0 - 0.1, xb1 + 0.1)  # the roll servo's bus plugs, over the roll range
    geom.cyl(p, roll.O, 0, 9.5, xb1 - 0.01, roll.a_coord(STS["idler_horn"][0]))  # boss into the idler recess
    # wall between the roll servo and the thigh, joining the plates
    wy0, wy1 = sorted((yc + s * 27.4, yc + s * 32.4))
    box(p, (xb0, wy0, zl), (xf0 + 5.0, wy1, zc + 5.0))
    box(p, (-20.0, wy0, zl), (xf0 + 5.0, wy1, zh))
    # the thigh plate's horn-screw heads turn on a 14 mm circle round the pitch axis 0.7 off this wall: a Ø21 recess
    geom.cyl(p, pitch.O, 1, 10.5, yc + s * 29.5, yc + s * 32.5, cut=True)
    # the pitch servo's bus plugs go in through this wall
    lo, hi = pitch.box((0.0, 1.0), (10.6, 18.0), (-10.6, 10.6))
    wa, wb = sorted((yc + s * 27.3, yc + s * 32.5))
    box(p, (lo[0], wa, lo[2]), (hi[0], wb, hi[2]), cut=True)
    # cradle round the pitch servo's far end (W faces = ±z), from the wall to the outer tab
    cy0, cy1 = sorted((yc + s * 27.4, yo))
    for z0, z1 in ((zl, zl + PLATE), (zh - PLATE, zh)):
        box(p, (-20.0, cy0, z0), (xf0 + 0.01, cy1, z1))
    # outer tab on the pitch servo's top (drive) face: case holes at L = 32.7
    ty0, ty1 = sorted((pitch.a_coord(0.0) + s * CL, yo))
    box(p, (-8.0, ty0, zl), (xf0 + 0.01, ty1, zh))
    # the inner thigh plate turns through the cradle bars (hip pitch −70 … +30°): notch them over its 5 mm
    ny0, ny1 = sorted((yc + s * 32.4 - s * 0.01, yc + s * 37.4))
    for z0, z1 in ((zl, zl + PLATE), (zh - PLATE, zh)):
        box(p, (-20.1, ny0, z0 - 0.1), (xf0 + 0.1, ny1, z1 + 0.1), cut=True)
    # the thigh's outer plate (no horn boss) lies on the drive-horn face, inside the bars' outer ends: stop the bars
    # 0.3 short of that face up to the tab, where the plate's front corner turns at hip pitch +30°
    hf = pitch.a_coord(STS["drive_horn"][1])
    ny0, ny1 = sorted((hf - s * CL, yo + s * 0.1))
    for z0, z1 in ((zl, zl + PLATE), (zh - PLATE, zh)):
        box(p, (-20.1, ny0, z0 - 0.1), (-8.0, ny1, z1 + 0.1), cut=True)
    # the upper cradle bar's corner at the wall passes over the lower hip bracket's side wall at hip roll −25°
    cy0, cy1 = sorted((yc + s * 27.3, yc + s * 29.0))
    box(p, (-20.1, cy0, zh - 1.2), (-12.0, cy1, zh + 0.1), cut=True)
    # below the roll horn, between it and the wall: raised to z −10 so the bracket clears the trunk frame's base
    # plate at hip roll ±25°
    ry0, ry1 = sorted((yc + s * 12.0, yc + s * 27.4))
    box(p, (xb0 - 1.0, ry0, zl - 1.0), (xf0 + 6.0, ry1, -10.0), cut=True)
    servo_pocket(p, pitch)
    horn_holes(p, roll, STS["drive_horn"][1], STS["drive_horn"][1] + 5.1, cbore_from=STS["drive_horn"][1] + 3.0)
    horn_holes(p, roll, STS["idler_horn"][0] - 6.3, STS["idler_horn"][0] + 0.1, cbore_from=STS["idler_horn"][0] - 3.0)
    _case_holes(p, pitch, 0.0, CL + 2.6, (2, 3))
    printed(p.name.value, PLA15, orientation="+x face down (front plate on the bed)")
    return p


def pelvis_fasteners(side: str):
    s = "left" if side == "l" else "right"
    roll, pitch = _sv(f"{s}_hip_roll"), _sv(f"{s}_hip_pitch")
    tag = SIDE[side]
    out = _horn_screws(roll, STS["drive_horn"][1] + 3.0, 6, f"HIP ROLL, DRIVE, {tag}")
    out += _horn_screws(roll, STS["idler_horn"][0] - 3.0, 8, f"HIP ROLL, IDLER, {tag}", idler=True)
    out += _case_screws(pitch, 0.0, (2, 3), f"HIP PITCH, {tag}", +1)
    return out


# ============================================================================================ segments
BAND_BELOW = 13.7  # band bottom below the lower servo's case holes (upstream)
SHEET_T = 4.0  # upstream's leg / neck sheets are 4 mm (the thigh drive plate stays 3 on its horn boss)


def _drive_t(top: ServoSite) -> float:
    return SHEET_T


def _drive_inner(top: ServoSite) -> float:
    """The drive plate's inner face where the spacer meets it: on the thigh the plate thickens inward below the
    hip-pitch servo's case to upstream's face, 0.05 off the horn face plane (the horn boss stands above it)."""
    return top.a_coord(STS["drive_horn"][1])


def _plate_profile(top: ServoSite, bottom: ServoSite, r_top: float = 11.0):
    """(x, z) outline of a leg plate: a disc round the upper joint, tapering to a band round the lower servo."""
    xc, zc = top.O[0], top.O[2]
    hw = STS["width"] / 2 + CL + PLATE
    s = 1.0 if zc > bottom.O[2] else -1.0  # the arc goes round the far side of the upper joint
    zb = bottom.at(0, 32.7 - BAND_BELOW)[2]  # band bottom, below the case holes at L = 32.7
    zt = bottom.at(0, STS["length"] - STS["out_from_end"] + CL + PLATE)[2]  # top of the servo-end bar
    pts = [(xc - hw, zb), (xc + hw, zb), (xc + hw, zt)]
    for k in range(0, 181, 15):  # arc over the top, from +x round to −x
        a = math.radians(k)
        pts.append((xc + r_top * math.cos(a), zc + s * r_top * math.sin(a)))
    pts.append((xc - hw, zt))
    return pts


# The same thigh drive plate (OD-0414) meets the hip-pitch servo's drive horn on the left and, the right thigh being the
# left one translated, the mirrored servo's idler horn on the right (as upstream's one sheet does). That horn's face is
# 0.8 inside the case's bottom face, and the stepped bottom cover (STS_LAYERS) stands 0.05 past it outside the horn:
# the plate is relieved 0.35 where that cover sweeps (THIGH_RELIEF).
THIGH_RELIEF = 0.35


def _step_fill(top: ServoSite) -> bool:
    """Leg drive plates fill the lower servo's stepped top cover (upstream's leg sheet); the neck's does not."""
    return top.name != "neck_pitch"


def _swept(top: ServoSite, cl: float = 0.6, step: float = 2.0, lohi=None):
    """(x, z) outline swept by ``top``'s case box (plus ``cl``; or the world box ``lohi``, already grown) turning
    about its axis over the joint's range, both ways (the plates see the servo turn by −q). The box holds the
    axis, so the sweep is star-shaped from it: radius per direction = the largest box radius over the turned
    directions."""
    lo, hi = lohi if lohi is not None else top.case_box(cl)
    xa, xb, za, zb = lo[0] - top.O[0], hi[0] - top.O[0], lo[2] - top.O[2], hi[2] - top.O[2]
    q = max(abs(v) for v in JOINTS[top.name].limits)

    def rho(phi):  # box radius in direction phi
        c, s_ = math.cos(phi), math.sin(phi)
        r = []
        if c > 1e-9: r.append(xb / c)
        if c < -1e-9: r.append(xa / c)
        if s_ > 1e-9: r.append(zb / s_)
        if s_ < -1e-9: r.append(za / s_)
        return min(r)

    n = int(round(2 * q / math.radians(step)))
    turns = [-q + 2 * q * k / n for k in range(n + 1)]
    pts = []
    for k in range(120):  # 3° steps (the plates' meshes stay light enough for the project site)
        th = math.radians(3 * k)
        r = max(rho(th - a) for a in turns) / math.cos(math.radians(1.5))  # chord sag between samples
        pts.append((top.O[0] + r * math.cos(th), top.O[2] + r * math.sin(th)))
    return pts


NECK_BLOCK_Y = (16.1, -15.9)  # upstream: the neck sheets' inner faces between the servos (drive, idler)
NECK_BLOCK_HW = 13.6
NECK_SWEEP_R = 16.3  # the neck servo's end corners swing 15.97 from its axis


def _neck_block(p, top: ServoSite, bottom: ServoSite, ys):
    """Block from the neck servo's swept end (an arc about its axis) up to the head-pitch servo's lower end."""
    xc, zc = top.O[0], top.O[2]
    ztop = bottom.at(0, 32.7 - BAND_BELOW)[2]  # up the sheet round the head-pitch servo's stepped end (upstream)
    arc = []
    for k in range(-8, 9):
        dx = NECK_BLOCK_HW * k / 8
        arc.append((xc + dx, max(zc + math.sqrt(max(NECK_SWEEP_R ** 2 - dx * dx, 0.0)), 101.9)))
    prof = arc + [(xc + NECK_BLOCK_HW, ztop), (xc - NECK_BLOCK_HW, ztop)]
    geom.prism(p, 1, prof, min(ys), max(ys))


def segment_plates(top: ServoSite, bottom: ServoSite, names=("OD-0410 PLATE, LEG, DRIVE SIDE",
                                                              "OD-0411 PLATE, LEG, IDLER SIDE")):
    """(drive-side plate, idler-side plate) round ``top``'s horns, clamping ``bottom``'s near end (the neck
    uses the same plates upside down: its head-pitch servo hangs above the neck-pitch joint)."""
    zb = bottom.at(0, 32.7 - BAND_BELOW)[2]
    up = 1.0 if bottom.L[2] > 0 else -1.0
    hw = STS["width"] / 2 + CL + PLATE
    end = bottom.at(0, STS["length"] - STS["out_from_end"])[2]  # servo far end (top)
    out = []
    for kind in ("DRIVE", "IDLER"):
        if kind == "DRIVE":
            # the thigh's drive plate carries the horn boss: its own part number (shin: OD-0410)
            thigh = top.name.endswith("hip_pitch") and names[0].startswith("OD-0410")
            p = new_part("OD-0414 PLATE, THIGH, DRIVE SIDE" if thigh else names[0])
            y0 = top.a_coord(STS["drive_horn"][1])
            y1 = y0 + _drive_t(top)
            # the plate sits 2.05 off the lower servo's top face: pads round the case screws
            pad0 = bottom.a_coord(0.0) + CL
        else:
            # the thigh's idler plate has its own spacer holes and hip-pitch sweep cut: its own part number
            p = new_part("OD-0415 PLATE, THIGH, IDLER SIDE" if top.name.endswith("hip_pitch") and names[1].startswith("OD-0411") else names[1])
            y_face = top.a_coord(-STS["height"]) - CL - 0.1  # 0.4 off the upper servo's bottom face
            y0 = y_face - PLATE
            y1 = y0 + SHEET_T  # upstream: 4 mm, recessed round the upper servo's end (below)
            pad0 = None
        geom.prism(p, 1, _plate_profile(top, bottom), y0, y1)
        if kind == "DRIVE" and thigh:  # relief for the mirrored servo's bottom cover (right thigh), off the horn
            for lo, hi in top.case_layers(CL)[:2]:
                geom.prism(p, 1, _swept(top, lohi=(lo, hi)), y0 - 0.01, y0 + THIGH_RELIEF, cut=True)
            geom.cyl(p, top.O, 1, 9.5, y0, y0 + THIGH_RELIEF + 0.01)  # the horn's seat
        # U-collar round the lower servo's end: side walls (±x) and the end bar (+z)
        # (upstream: 2.6 down the servo's sides on the drive side, 3.9 on the idler side)
        cy0, cy1 = (bottom.a_coord(0.0) - 2.6, y0) if kind == "DRIVE" else (y1 - 0.01, bottom.a_coord(-STS["height"]) + 3.9)
        xc = bottom.O[0]
        for x0, x1 in ((xc - hw, xc - hw + PLATE), (xc + hw - PLATE, xc + hw)):
            box(p, (x0, cy0, min(zb, end + up * (CL + PLATE))), (x1, cy1, max(zb, end + up * (CL + PLATE))))
        box(p, (xc - hw, cy0, min(end + up * CL, end + up * (CL + PLATE))),
            (xc + hw, cy1, max(end + up * CL, end + up * (CL + PLATE))))
        if pad0 is not None and not _step_fill(top):
            for k in (2, 3):
                l, w = mount_hole("top", k)
                c = bottom.at(0, l, w)
                geom.cyl(p, c, 1, 3.0, pad0, y0 + 0.01)
        elif pad0 is not None:  # upstream fills the top cover's step over the lower servo's far end: the sheet
            # reaches the case's top-face plane there, with pads round the case screws 1.1 below it (the stepped
            # pocket below keeps the case clear)
            ib = bottom.axis_index()
            a_in = (y0 - bottom.a_coord(0.0)) * bottom.A[ib]
            end_l = STS["length"] - STS["out_from_end"] + CL
            box(p, *bottom.box((0.0, a_in + 0.01), (19.0, end_l), (-hw, hw)))  # upstream: from 19 off the axis
            for sg in (-1, 1):
                box(p, *bottom.box((-1.1, 0.01), (STS_STEP_L + CL, end_l), sorted((sg * 7.5, sg * (hw - PLATE + 0.01)))))
        else:
            # boss into the idler recess, onto the idler horn face (the right thigh is the left one translated:
            # this boss meets the mirrored hip-pitch servo's drive horn there)
            geom.cyl(p, top.O, 1, 9.5, y_face - 0.01, top.a_coord(STS["idler_horn"][0]))
            # the upper servo's end: its stepped bottom cover (upstream's sheet runs into the case box round the
            # narrower cover), at rest and over its swing; through to the lower servo's pocket (it starts 0.2 past
            # the sheet: a 0.1 skin was left between them)
            ya, yb = sorted((y_face, y1 + 0.3))
            ia = top.axis_index()
            for lo, hi in top.case_layers(CL):  # + 0.3 across the axis: the sweep's margin (it holds the rest pose)
                lo = tuple(c if k == ia else c - 0.3 for k, c in enumerate(lo))
                hi = tuple(c if k == ia else c + 0.3 for k, c in enumerate(hi))
                y_a, y_b = max(lo[1], ya), min(hi[1], yb)
                if y_b > y_a:
                    box(p, (lo[0], y_a, lo[2]), (hi[0], y_b, hi[2]), cut=True)
                    geom.prism(p, 1, _swept(top, lohi=(lo, hi)), y_a, y_b, cut=True)
        if top.name == "neck_pitch":  # upstream's neck sheets: a block between the servos (no spacer here)
            _neck_block(p, top, bottom, (NECK_BLOCK_Y[0], y0 + 0.01) if kind == "DRIVE" else (y1 - 0.01, NECK_BLOCK_Y[1]))
        if kind == "IDLER":  # upstream fills the bottom cover's steps round the lower servo's end (to 2.8 off its
            # face); the stepped pocket below shapes it
            lo_, hi_ = bottom.box((-STS["height"] - CL - 0.1 - PLATE, -STS["height"] + 2.8),
                                  (32.7 - BAND_BELOW, STS["length"] - STS["out_from_end"]), (-hw, hw))
            box(p, lo_, hi_)
        if kind == "IDLER":  # upstream: under the lower servo's far end the sheet is a 0.9 mm floor 2.3 off the
            # case face, in a 10 mm channel open past the case's end (the bottom cover stops 7 short of it)
            gap, hw_ = (1.3, 5.4) if top.name == "neck_pitch" else (2.3, 5.0)
            lo_, hi_ = bottom.box((-STS["height"] - gap, -STS["height"] + 4.0), (10.0, 39.8), (-hw_, hw_))
            box(p, lo_, hi_, cut=True)
        servo_pocket(p, bottom)
        if kind == "DRIVE":
            horn_holes(p, top, STS["drive_horn"][1], STS["drive_horn"][1] + _drive_t(top) + 0.1)
            off = _drive_head_off(top, bottom)
            _case_holes(p, bottom, -1.3, 8.0 if _step_fill(top) else off + 0.1, (2, 3))  # through the neck block too
            if _step_fill(top):  # upstream: Ø5 counterbores, the heads 1.0 over the top-face plane
                for k in (2, 3):
                    l, w = mount_hole("top", k)
                    geom.cyl(p, bottom.at(0, l, w), bottom.axis_index(), 2.5, bottom.a_coord(off), bottom.a_coord(12.0), cut=True)
        else:
            a_out = -STS["height"] - CL - 0.1 - PLATE  # servo-frame A of the sheet's outer face
            horn_holes(p, top, STS["idler_horn"][0] - PLATE - 1.3, STS["idler_horn"][0] + 0.1,
                       cbore_from=a_out + 2.0 if SHEET_T > PLATE else None)  # upstream: heads sunk 2 mm
            _case_holes(p, bottom, -STS["height"] - CL - PLATE - 0.2, -STS["height"] + 3.85, (2, 3))
            for k in (2, 3):  # upstream: Ø5 counterbores from the outer face into the bottom cover's step
                l, w = mount_hole("bottom", k)
                geom.cyl(p, bottom.at(0, l, w), bottom.axis_index(), 2.5, bottom.a_coord(-STS["height"] - CL - PLATE - 1.0),
                         bottom.a_coord(-STS["height"] + 1.0), cut=True)
        # spacer screws
        for x in SPACER_X if top.name in SPACER_Z else ():
            c = (x, 0, top.O[2] + _spacer_zc(top.name))
            geom.cyl(p, c, 1, FDM["m3_clear"] / 2, y0 - 1.3, y1 + 0.1, cut=True)
            if y1 - y0 > PLATE + 0.5:  # 4 mm sheets: the heads sink 2 mm (upstream)
                geom.cyl(p, c, 1, FDM["m3_cbore"] / 2, *((y1 - 2.0, y1 + 0.1) if kind == "DRIVE" else (y0 - 0.1, y0 + 2.0)), cut=True)
        printed(p.name.value, PLA15, orientation="plate face down")
        out.append(p)
    return out


SPACER_DX = 7.99  # spacer screws either side of the servo axis (upstream: x −43.05 / −27.05)
SPACER_X = (-35.06 - SPACER_DX, -35.06 + SPACER_DX)
# upstream's spacer section (x from the servo axis, z from the axis), a bowtie: its top dips to 17.9 mm under the
# axis where the upper servo's case corners (15.97 mm) sweep, its bottom rises over the lower servo
SPACER_XZ = [(0.0, -17.93), (10.3, -15.43), (12.0, -15.53), (13.0, -16.43), (14.0, -23.33), (13.7, -24.33),
             (12.8, -25.13), (9.5, -25.13), (1.9, -22.93), (0.0, -22.83)]
SPACER_DZ = {"left_hip_pitch": -10.2, "left_knee": 0.0}  # the thigh's sits 10.2 lower: at hip pitch +30° the
# hip-pitch servo's long case swings to 23.6 mm under the axis 13 mm from it, and the bracket's floor (15.3 under
# the axis) meets the spacer's top corners; the shin's is upstream's
SPACER_Z = {k: (_sv(k).O[2] - 25.13 + dz, _sv(k).O[2] - 15.43 + dz) for k, dz in SPACER_DZ.items()}


def _spacer_zc(name: str) -> float:
    """Spacer screw axis below the servo axis."""
    return -20.33 + SPACER_DZ.get(name, 0.0)


def spacer(top: ServoSite) -> "Part":
    name = "OD-0412 SPACER, LEG, THIGH" if top.name.endswith("pitch") else "OD-0413 SPACER, LEG, SHIN"
    p = new_part(name)
    y0 = top.a_coord(-STS["height"]) - CL - 0.1 + SHEET_T - PLATE  # idler plate inner face (4 mm sheet)
    y1 = _drive_inner(top)  # drive plate inner face
    xc, zc = top.O[0], top.O[2] + SPACER_DZ[top.name]
    half = [(xc + dx, zc + dz) for dx, dz in SPACER_XZ]
    prof = half + [(xc - dx, zc + dz) for dx, dz in reversed(SPACER_XZ)][1:-1]
    geom.prism(p, 1, prof, y0 + 0.2, y1 - 0.2)
    ym = (y0 + y1) / 2
    for dy in (-10.0, 10.0):  # upstream's two Ø6 through holes on the axis
        geom.cyl(p, (xc, ym + dy, 0), 2, 3.0, zc - 26.0, zc - 15.0, cut=True)
    for x in SPACER_X:
        for face, into in ((y0 + 0.2, y0 + 8.0), (y1 - 0.2, y1 - 8.0)):
            insert_boss(p, (x, 0, zc - 20.33), 1, face, into)
    printed(p.name.value, PLA15, orientation="y face down")
    return p


def _drive_head_off(top: ServoSite, bottom: ServoSite) -> float:
    """Where the lower servo's drive-side case-screw heads seat, above its top face: in Ø5 counterbores 1.0 over it
    (upstream; the far end's top cover is stepped 2.85 down, so a head on the outer face would barely bite), or on
    the bossed plate's outer face."""
    if _step_fill(top):
        return 1.0
    i = bottom.axis_index()
    return (top.a_coord(STS["drive_horn"][1]) + _drive_t(top) * top.A[i] - bottom.a_coord(0.0)) * bottom.A[i]


def segment_fasteners(top: ServoSite, bottom: ServoSite, tag: str):
    t = _drive_t(top)
    out = _horn_screws(top, STS["drive_horn"][1] + t, 6 if t == PLATE else 8, f"{tag}, DRIVE")
    # idler side: heads in 2 mm counterbores of the 4 mm sheet (upstream), so M3 x 5 into the passive horn
    out += _horn_screws(top, STS["idler_horn"][0] - PLATE - 1.2 + 2.0, 5, f"{tag}, IDLER", idler=True)
    off = _drive_head_off(top, bottom)
    out += _case_screws(bottom, 0.0, (2, 3), f"{tag}, DRIVE", +1, head_off=off, length=8 if off < 5.5 else 10)
    # idler side: the heads sit in Ø5 counterbores 1.0 inside the bottom face's plane (upstream), on the cover's step
    out += _case_screws(bottom, -STS["height"], (2, 3), f"{tag}, IDLER", -1, head_off=-1.0)
    if top.name not in SPACER_Z:
        return out
    zc = top.O[2] + _spacer_zc(top.name)
    y0 = top.a_coord(-STS["height"]) - CL - 0.1
    y1 = top.a_coord(STS["drive_horn"][1])  # drive plate, horn-side face (outer face: + t)
    yi = _drive_inner(top)
    for k, x in enumerate(SPACER_X):
        sink = 2.0 if t > PLATE + 0.5 else 0.0  # heads in 2 mm counterbores in the 4 mm sheets
        out.append(buy.screw_m3(Site((x, y1 + t - sink, zc), (0, -1, 0)), 8, f"SPACER, {tag}, DRIVE, {k + 1}"))
        out.append(buy.screw_m3(Site((x, y0 - PLATE + 2.0, zc), (0, 1, 0)), 8, f"SPACER, {tag}, IDLER, {k + 1}"))
        out.append(buy.insert_m3((x, yi - 0.2, zc), (0, -1, 0), f"SPACER, {tag}, DRIVE, {k + 1}"))
        out.append(buy.insert_m3((x, y0 + SHEET_T - PLATE + 0.2, zc), (0, 1, 0), f"SPACER, {tag}, IDLER, {k + 1}"))
    return out


# ============================================================================================ thigh cover
# (x, z) region the left hip-pitch bracket, servo and horns sweep, relative to the thigh, inside the cover rim's depth
# (y 83 … 120) over hip pitch −70 … +30° (and the mirrored range), padded 0.6: from the meshed parts, rotated in 2°
# steps about the hip-pitch axis (x −35.06, z −0.07). Mirrored in y, the right side's is the same.
PELVIS_SWEEP = [(-52.0, -0.9), (-50.3, 7.3), (-48.0, 10.8), (-45.2, 13.4), (-43.9, 16.9), (-45.8, 18.1), (-46.3, 20.1), (-37.8, 43.6), (-34.5, 44.8), (-26.4, 43.9), (-17.8, 41.4), (-9.4, 36.7), (-2.5, 30.8), (2.8, 24.0), (6.7, 16.3), (9.2, 7.1), (9.8, 0.9), (9.1, -8.0), (6.8, -16.4), (2.8, -24.1), (-0.4, -28.5), (-9.4, -36.8), (-17.8, -41.5), (-26.5, -44.1), (-34.9, -44.8), (-36.3, -43.8), (-45.6, -20.6), (-45.0, -18.6), (-43.2, -17.7), (-44.4, -14.4), (-50.4, -7.2)]
COVER_PROFILE = [(-46.0, -100.0), (-60.4, -76.0), (-58.4, 13.3), (-37.0, 41.0), (-4.1, 41.3), (17.3, 8.2),
                 (-12.0, -58.4), (-10.5, -77.7), (-22.4, -98.4)]  # upstream left_cache outer face (x, z)
# the rim walls' outline: upstream's front edges sit ~1 mm out above the front corner and ~2 mm back below it
BACK_RIM_X = -47.0  # below z −62.5 the rim is cut away forward of this x; the back wall behind it stays (upstream)
BACK_RIM_Z = -92.5  # ... down to here (upstream's section: wall at z −90, none at −95)
RIM_PROFILE = [(-50.3, -100.0), (-60.4, -76.0), (-58.4, 13.3), (-37.0, 41.0), (-3.3, 41.8), (18.1, 8.7),
               (-16.0, -58.4), (-10.5, -77.7), (-22.4, -98.4)]


def thigh_cover(side: str) -> "Part":
    """Thigh fairing (upstream ``left_cache`` / ``right_cache``): an open shell on the outside of the thigh,
    6.4 mm off the outer plate on two standoffs, held by the spacer screws. Mirrored: the left one covers the
    drive plate (+y), the right one the idler plate (−y). Modeled at the left-thigh position, like the thigh."""
    s = 1 if side == "l" else -1
    pn = "OD-0216" if s > 0 else "OD-0316"
    p = new_part(f"{pn} COVER, THIGH, {SIDE[side]}")
    hp = _sv("left_hip_pitch")
    t, depth, gap = 3.5, 36.5, 6.4
    if s > 0:
        plate = hp.a_coord(STS["drive_horn"][1]) + _drive_t(hp)  # drive plate (OD-0414) outer face (113.15)
        w0 = plate + gap
        wall, walls = (w0, w0 + t), (w0 - depth, w0)
    else:
        plate = hp.a_coord(-STS["height"]) - CL - 0.1 - PLATE  # idler plate outer face (68.1)
        w0 = plate - gap
        wall, walls = (w0 - t, w0), (w0, w0 + depth)
    geom.prism(p, 1, COVER_PROFILE, *wall)
    # upstream's flare: the face's inner edge steps out 4.2 mm towards the body (a chamfer, as three steps), and
    # the rim walls stand on that larger outline
    inner = w0  # the face's body-side plane
    for k, d in enumerate((-6.2, -4.2, -2.2)):
        y0, y1 = (inner + 0.6 * k, inner + 0.6 * (k + 1)) if s > 0 else (inner - 0.6 * (k + 1), inner - 0.6 * k)
        geom.prism(p, 1, _offset(COVER_PROFILE, d), y0, y1)
    geom.prism(p, 1, _offset(RIM_PROFILE, -6.2), walls[0], walls[1])  # upstream's rim: 2 mm out of our old one
    geom.prism(p, 1, _offset(RIM_PROFILE, -2.7), walls[0] - 0.1, walls[1] + 0.1, cut=True)
    # rim walls as upstream's (back down to the bottom corner, top, front above z −45; open at the front below and
    # the bottom), cut where the shin's plates and spacer (below z −62.5, forward of the back wall) and the hip-pitch
    # bracket and servo (PELVIS_SWEEP, over hip pitch −70 … +30°) swing through the rim's depth. The back wall below
    # z −62.5 is upstream's: it stops the knee going back (REACH_DEG).
    ya, yb = (walls[0] - 0.1, walls[1] - 0.01) if s > 0 else (walls[0] + 0.01, walls[1] + 0.1)
    box(p, (BACK_RIM_X, ya, -120.0), (40.0, yb, -62.5), cut=True)
    box(p, (-90.0, ya, -120.0), (40.0, yb, BACK_RIM_Z), cut=True)  # upstream's back wall ends at z −92.5
    box(p, (-14.0, ya, -62.6), (40.0, yb, -45.0), cut=True)
    geom.prism(p, 1, PELVIS_SWEEP, ya, yb, cut=True)
    # the back wall's body-side end, above z −3, swings into the middle-bottom shell at hip yaw ±30°: 2 mm shorter
    end = walls[0] if s > 0 else walls[1]
    box(p, (-70.0, min(end - s * 0.1, end + s * 2.0), -3.0), (-61.7, max(end - s * 0.1, end + s * 2.0), 30.0), cut=True)
    z = hp.O[2] + _spacer_zc("left_hip_pitch")
    for x in SPACER_X:  # standoffs to the plate + the spacer screws' holes
        a, b = sorted((w0, plate))
        geom.cyl(p, (x, 0, z), 1, 4.5, a - 0.01, b)
        lo, hi = sorted(wall)
        geom.cyl(p, (x, 0, z), 1, FDM["m3_clear"] / 2, min(lo, a) - 0.1, max(hi, b) + 0.1, cut=True)
        geom.cyl(p, (x, 0, z), 1, FDM["m3_cbore"] / 2, plate - 0.01 if s > 0 else plate - 3.3,
                 plate + 3.3 if s > 0 else plate + 0.01, cut=True)  # the spacer screw's head under the standoff
        geom.cyl(p, (x, 0, z), 1, FDM["m3_cbore"] / 2, (hi - 1.5) if s > 0 else (lo - 0.1),
                 (hi + 0.1) if s > 0 else (lo + 1.5), cut=True)
    printed(p.name.value, PLA15, orientation="outer face down")
    return p


def _offset(pts, d):
    """Inward offset of a convex-ish polygon by moving each vertex along its bisector (good enough for the
    fairing's wall)."""
    import numpy as np

    P = np.array(pts, float)
    n = len(P)
    # orientation
    area = sum(P[i, 0] * P[(i + 1) % n, 1] - P[(i + 1) % n, 0] * P[i, 1] for i in range(n))
    sgn = 1 if area > 0 else -1
    out = []
    for i in range(n):
        a, b, c = P[i - 1], P[i], P[(i + 1) % n]
        e1, e2 = b - a, c - b
        n1 = sgn * np.array([-e1[1], e1[0]]) / np.linalg.norm(e1)
        n2 = sgn * np.array([-e2[1], e2[0]]) / np.linalg.norm(e2)
        m = n1 + n2
        m = m / np.linalg.norm(m)
        k = d / max(0.3, float(np.dot(m, n1)))
        out.append(tuple(b + m * k))
    return out


# ============================================================================================ foot
ANKLE = _sv("left_ankle")
SOLE_Z = FOOT["sole_z"]  # PLA sole −188.2 … −180.2
PAD_Z = FOOT["pad_z"]
FOOT_X = (-72.65, 28.8)
FOOT_Y = (69.5, 110.2)
UPRIGHT = [(-28.3, -144.4), (-33.9, -142.7), (-40.3, -145.1), (-71.1, -175.6), (-72.6, -180.2),
           (27.4, -180.2)]  # upstream foot_top upright outline (x, z), above the sole
# measured from upstream foot_top / foot_side / foot_bottom_pla / foot_bottom_tpu (left foot, rest pose):
# the top and side parts share one end profile (x, z) — deck, sloped toe, rounded heel, the lips under the sole —
# and each has a skirt along its outer edge with a rounded bottom; the PLA sole is a stepped plate between them, the
# TPU pad a frustum under it
DECK_Z1 = -172.5  # upstream deck top (ours stood at −174.0 for the ankle servo's ±90° corner sweep)
END_XZ = [(-67.9, DECK_Z1), (14.2, DECK_Z1), (25.6, -180.4), (27.8, -183.7), (28.8, -187.8), (27.8, -188.2),
          (12.7, -188.2), (12.7, -186.7), (20.7, -186.7), (20.7, -184.1), (15.9, -180.2), (-67.4, -180.2),
          (-72.3, -184.1), (-72.3, -186.7), (-64.3, -186.7), (-64.3, -188.2), (-73.6, -188.2), (-74.6, -185.1),
          (-74.4, -181.6), (-73.5, -179.1), (-71.9, -176.5)]
SKIRT = dict(top=((104.2, 113.9), (100.7, 104.2)), side=((67.0, 75.6), (75.6, 79.05)))  # (wall y, lip y)
SKIRT_X = (-74.2, 28.8)
SOLE_WIDE = dict(y=(75.6, 103.3), xz=[(-66.7, -180.2), (15.7, -180.2), (20.5, -184.2), (-71.7, -184.2)])
SOLE_NARROW = ((-63.2, 79.1), (12.7, 99.8))
PAD_BOTTOM = ((-63.9, 80.4), (23.1, 98.6))
PAD_TOP = ((-72.7, 69.5), (29.2, 110.2))
DECK_SLOTS = ((-54.0, -47.6), (-4.0, 2.4))  # through the top's deck, y 80 … 99.8
SOLE_SCREWS = ((-45.3, 89.4), (-5.3, 89.4))  # pad → sole, M3 x 6 from below into sole inserts (upstream)
DECK_SCREWS = ((-58.0, 89.5), (8.0, 89.5), (-20.0, 96.0))  # sole → deck, M3 x 10 into deck inserts
WIRE_HOLE = (-20.0, -168.4)  # (x, z) in both uprights, above the deck: the leg's wire enters on the inner side of either foot
SWITCH = dict(c=(-20.0, 82.0), l=19.8, w=6.4, h=10.2)  # SS-10 micro switch, lying, lever down through the sole


def _skirt(part, wall, lip, outer_sign):
    """The outer skirt of the foot top (+1, outer edge at high y) or side (−1): wall from the deck down to the pad,
    its outer bottom edge rounded, and the lip under the sole's wide step."""
    y0, y1 = wall
    yo = y1 if outer_sign > 0 else y0
    yi = y0 if outer_sign > 0 else y1
    s_ = outer_sign
    prof = [(yi, -180.21), (yo, -180.21), (yo, -181.5), (yo - s_ * 1.0, -185.5), (yo - s_ * 3.2, -188.2), (yi, -188.2)]
    geom.prism(part, 0, prof, *SKIRT_X)
    geom.prism(part, 0, [(lip[0], -188.2), (lip[1], -188.2), (lip[1], -186.7), (lip[0], -186.7)], *SKIRT_X)


def foot_parts():
    """(top, side, sole, pad): drive-side upright + deck, idler-side upright + deck strip, PLA sole, TPU pad."""
    from cadbuildr.foundation import Line, Loft, Point, Polygon, Sketch

    y_drive = ANKLE.a_coord(STS["drive_horn"][1])  # 108.95
    y_idler = ANKLE.a_coord(-STS["height"]) - CL  # 71.0
    split_y = 79.05
    top = new_part("OD-0420 FOOT, TOP")
    geom.prism(top, 1, END_XZ, split_y, SKIRT["top"][0][1])
    _skirt(top, *SKIRT["top"], 1)
    for xa, xb in DECK_SLOTS:
        box(top, (xa, 80.0, -180.3), (xb, 99.8, DECK_Z1 + 0.1), cut=True)
    geom.prism(top, 1, UPRIGHT, y_drive, y_drive + PLATE + 1.0)
    horn_holes(top, ANKLE, STS["drive_horn"][1], STS["drive_horn"][1] + PLATE + 1.1, cbore_from=STS["drive_horn"][1] + PLATE - 1.0)
    side = new_part("OD-0421 FOOT, SIDE")
    geom.prism(side, 1, END_XZ, SKIRT["side"][0][0], split_y)
    _skirt(side, *SKIRT["side"], -1)
    geom.prism(side, 1, UPRIGHT, y_idler - PLATE - 1.0, y_idler)
    _plug_room(side, ANKLE, y_idler - PLATE - 1.1, y_idler + 0.1)  # the ankle servo's bus plug, over the ankle range
    geom.cyl(side, ANKLE.O, 1, 9.5, y_idler - 0.01, ANKLE.a_coord(STS["idler_horn"][0]))
    horn_holes(side, ANKLE, STS["idler_horn"][0] - PLATE - 1.4, STS["idler_horn"][0] + 0.1, cbore_from=STS["idler_horn"][0] - PLATE + 0.6)
    box(side, (FOOT_X[0] + 3, split_y - 0.3, DECK_Z1 - 0.01), (FOOT_X[1] - 15, split_y, DECK_Z1 + 0.01))
    sole = new_part("OD-0422 SOLE, FOOT")
    geom.prism(sole, 1, SOLE_WIDE["xz"], *SOLE_WIDE["y"])
    (nx0, ny0), (nx1, ny1) = SOLE_NARROW
    box(sole, (nx0, ny0, SOLE_Z[0]), (nx1, ny1, -184.19))
    pad = new_part("OD-0423 PAD, FOOT", COLOR["tpu"])
    secs, sks = [], []
    for z, ((x0, y0), (x1, y1)) in ((PAD_Z[1], PAD_TOP), (-195.6, ((-67.0, 79.0), (26.5, 99.6))), (PAD_Z[0], PAD_BOTTOM)):
        sk = Sketch(pad.xy().get_parallel_plane(z))
        P = [Point(sk, x, y) for x, y in ((x0, y0), (x1, y0), (x1, y1), (x0, y1))]
        secs.append(Polygon(lines=[Line(P[i], P[(i + 1) % 4]) for i in range(4)]))
        sks.append(sk)
    pad.add_operation(Loft(shapes=secs, sketchs=sks, ruled=True))
    # switch pocket through the sole, lever window in the pad's top
    sx, sy = SWITCH["c"]
    sw_lo = (sx - SWITCH["l"] / 2 - CL, sy - SWITCH["w"] / 2 - CL, SOLE_Z[0] - 0.01)
    sw_hi = (sx + SWITCH["l"] / 2 + CL, sy + SWITCH["w"] / 2 + CL, SOLE_Z[1] + 0.01)
    box(sole, sw_lo, sw_hi, cut=True)
    for part in (top, side):  # also through the lips under the sole
        box(part, (sw_lo[0], sw_lo[1], SOLE_Z[0] - 0.01), (sw_hi[0], sw_hi[1], SOLE_Z[0] + SWITCH["h"] + CL), cut=True)
    box(pad, (sx - 6.0, sy - 2.5, PAD_Z[1] - 2.0), (sx + 6.0, sy + 2.5, PAD_Z[1] + 0.01), cut=True)
    geom.cyl(pad, (SWITCH_PIN[0], SWITCH_PIN[1], 0), 2, 2.0, PAD_Z[0] - 0.1, PAD_Z[1], cut=True)  # plunger to the ground
    for part in (top, side):  # the switch's solder terminals stand up out of the pocket (wires leave here)
        box(part, (sw_lo[0], sy - 1.5, SOLE_Z[1] - 0.01), (sw_hi[0], sy + 1.5, SWITCH_TOP + 8.0), cut=True)
    for part, (lo, hi) in ((side, (SKIRT["side"][0][0], y_idler)), (top, (y_drive, SKIRT["top"][0][1]))):
        geom.cyl(part, (WIRE_HOLE[0], 0, WIRE_HOLE[1]), 1, 3.0, lo - 0.1, hi + 0.1, cut=True)  # the switch's wire comes in
    for x, y in SOLE_SCREWS:  # pad → sole: 2 × M3 x 6 from below, heads in 5 mm counterbores (upstream)
        m3 = (x, y, 0)
        geom.cyl(pad, m3, 2, FDM["m3_clear"] / 2, PAD_Z[0] - 0.1, PAD_Z[1] + 0.1, cut=True)
        geom.cyl(pad, m3, 2, FDM["m3_cbore"] / 2, PAD_Z[0] - 0.1, PAD_Z[0] + 5.0, cut=True)
        insert_boss(sole, m3, 2, SOLE_Z[0], SOLE_Z[1])
    for x, y in DECK_SCREWS:
        m3 = (x, y, 0)
        geom.cyl(sole, m3, 2, FDM["m3_clear"] / 2, SOLE_Z[0] - 0.1, SOLE_Z[1] + 0.1, cut=True)
        geom.cyl(pad, m3, 2, FDM["m3_cbore"] / 2, PAD_Z[0] - 0.1, PAD_Z[1] + 0.1, cut=True)  # driver access
        insert_boss(top if y > split_y else side, m3, 2, SOLE_Z[1], DECK_Z1)
    _shin_band_relief((top, side))
    printed(top.name.value, PLA15, orientation="-z face down (deck on the bed), upright vertical")
    printed(side.name.value, PLA15, orientation="-z face down")
    printed(sole.name.value, PLA15, orientation="-z face down")
    printed(pad.name.value, TPU40, orientation="-z face down")
    return top, side, sole, pad


def _shin_band_relief(parts, step: float = 5.0, cl: float = 0.6):
    """Cut from the foot uprights where the shin plates' lower band swings over the ankle's range: the band
    (|x| ≤ hw from the axis, above its bottom edge) turned by −q about the ankle axis, in the plates' y slabs.
    (Upstream's uprights reach 24 mm from the axis along their front edge; the band's corners sit 23.4 out.)"""
    knee = _sv("left_knee")
    hw = STS["width"] / 2 + CL + PLATE + cl
    zb = ANKLE.at(0, 32.7 - BAND_BELOW)[2] - ANKLE.O[2] - cl
    y_face = knee.a_coord(-STS["height"]) - CL - 0.1
    slabs = ((knee.a_coord(STS["drive_horn"][1]) - 0.3, knee.a_coord(STS["drive_horn"][1]) + SHEET_T + 0.3),
             (y_face - PLATE - 0.3, y_face - PLATE + SHEET_T + 0.3))
    lo, hi = JOINTS["left_ankle"].limits
    n = max(2, int(math.ceil(math.degrees(hi - lo) / step)))
    ay = JOINTS["left_ankle"].axis[1]  # ±1: rotation about ±y
    for k in range(n + 1):
        q = lo + (hi - lo) * k / n
        c, s_ = math.cos(-q * ay), math.sin(-q * ay)  # turn about +y by −q·ay: x' = c x + s z, z' = −s x + c z
        rect = [(-hw, zb), (hw, zb), (hw, 70.0), (-hw, 70.0)]
        pts = [(ANKLE.O[0] + c * x + s_ * z, ANKLE.O[2] - s_ * x + c * z) for x, z in rect]
        for part in parts:
            for y0, y1 in slabs:
                geom.prism(part, 1, pts, y0, y1, cut=True)


def foot_fasteners(tag: str):
    out = _horn_screws(ANKLE, STS["drive_horn"][1] + PLATE - 1.0, 6, f"ANKLE, DRIVE, {tag}")
    out += _horn_screws(ANKLE, STS["idler_horn"][0] - PLATE + 0.6, 5, f"ANKLE, IDLER, {tag}", idler=True)  # M3x6 tips reach the pocket floor
    for k, (x, y) in enumerate(SOLE_SCREWS):
        out.append(buy.screw_m3(Site((x, y, PAD_Z[0] + 5.0), (0, 0, 1)), 6, f"FOOT PAD, {tag}, {k + 1}"))
        out.append(buy.insert_m3((x, y, SOLE_Z[0]), (0, 0, 1), f"FOOT SOLE, {tag}, {k + 1}"))
    for k, (x, y) in enumerate(DECK_SCREWS):
        out.append(buy.screw_m3(Site((x, y, SOLE_Z[0]), (0, 0, 1)), 12, f"FOOT SOLE, DECK, {tag}, {k + 1}"))
        out.append(buy.insert_m3((x, y, SOLE_Z[1]), (0, 0, 1), f"FOOT DECK, {tag}, {k + 1}"))
    return out


SWITCH_TOP = SOLE_Z[0] + 0.3 + SWITCH["h"]  # the SS-10 lies plunger-down; body bottom (its z = 0) up here
SWITCH_PIN = (SWITCH["c"][0] + 0.5, SWITCH["c"][1])  # MicroSwitch ``actuator`` x = +0.5


def foot_switch(tag: str):
    """SS-10 foot-contact micro switch lying in the sole pocket, plunger down through the sole and the pad
    (upstream BOM); the solder terminals stand up into a slot in the foot top."""
    import cadbuildr.electronics as E

    sx, sy = SWITCH["c"]
    sw = buy.lib(E.MicroSwitch("SS-10"), "SS-10", "SWITCH, FOOT CONTACT", tag)
    return place_local(sw, (sx, sy, SWITCH_TOP), (1, 0, 0), (0, 0, -1))


FOOT_CONTACTS = [(x, y, PAD_Z[0]) for x in (PAD_BOTTOM[0][0], PAD_BOTTOM[1][0]) for y in (PAD_BOTTOM[0][1], PAD_BOTTOM[1][1])]
