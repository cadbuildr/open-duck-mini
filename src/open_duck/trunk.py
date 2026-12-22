"""Trunk: the inner frame that carries the hip-yaw and neck-pitch servos and the hips' lower bearings, and the
body shells round it (octagonal section, upstream body_front / body_middle_bottom / body_middle_top / body_back).

The frame is the robot's base link. The shells, the battery bay and the body electronics ride on it (fixed joints,
own subassemblies)."""

from __future__ import annotations

import math

from cadbuildr.motion import geom
from cadbuildr.motion.fasteners import Site

from open_duck import purchased as buy
from open_duck.features import box, insert_boss, new_part, servo_pocket
from open_duck.params import BEARING, BODY, COLOR, FDM, HIP_BEARING_Z, SERVOS, STS, TRUNK, mount_hole
from open_duck.sources import PLA15, printed

CL = FDM["clear_case"]
YAW = (SERVOS["left_hip_yaw"], SERVOS["right_hip_yaw"])
NECK = SERVOS["neck_pitch"]
LOWER_TOP = TRUNK["top"][0][2]  # 44.79: lower frame meets the upper frame
BASE_Z = (TRUNK["bottom"][0][2], HIP_BEARING_Z[0] - 0.3)  # −23.88 … −20.68: under the 6804 seats
SEAT_Z1 = HIP_BEARING_Z[1] - 0.5  # −13.88: top of the base slab (upstream)
SEAT_R = BEARING["D"] / 2 + 3.0  # outer radius of the base round each seat (upstream 19 at the bed)
BLOCK = dict(x=(-38.0, 0.0), y=12.3, wedge=(28.4, 16.36))  # upstream's solid core (y 12.6: ours 12.3, the hip
# upper bracket swings to y 12.5 at hip yaw ±30°) and its 45° front wedge
TAB = dict(x=(-28.8, -16.4), y=10.0, z1=49.79, back=-32.0)  # key into the upper frame's floor slot
TRUNK_SCREWS = ((5.3, -7.0), (5.3, 7.0))  # lower → upper frame, M3 x 10 (upstream: 2 × M3 x 10 at the wedge)
# body floor → lower frame, M3 into inserts from below (upstream's four holes under the core)
BODY_SCREWS = ((-29.0, -10.0), (-29.0, 10.0), (-9.0, -10.0), (-9.0, 10.0))


def frame_lower():
    """Lower frame (upstream trunk_bottom): a 10 mm base slab round the two 6804 seats under the hip yokes, a solid
    core up to the upper frame with a 45° wedge forward under the neck servo, and a key on top."""
    p = new_part("OD-0101 FRAME, TRUNK, LOWER")
    bx = BLOCK["x"]
    cy = abs(YAW[0].O[1])
    for inset, z0, z1 in ((0.0, BASE_Z[0], BASE_Z[1] - 0.2), (1.0, BASE_Z[1] - 0.21, SEAT_Z1)):  # stadium, chamfer step
        box(p, (bx[0] + inset, -cy, z0), (bx[1] - inset, cy, z1))
        for sv in YAW:
            geom.cyl(p, (sv.O[0], sv.O[1], 0), 2, SEAT_R - inset, z0, z1)
    wz, wx = BLOCK["wedge"]
    geom.prism(p, 1, [(bx[0], SEAT_Z1 - 0.01), (bx[1], SEAT_Z1 - 0.01), (bx[1], wz), (wx, LOWER_TOP), (bx[0], LOWER_TOP)],
               -BLOCK["y"], BLOCK["y"])
    t = TAB
    geom.prism(p, 1, [(t["x"][0], LOWER_TOP - 0.01), (t["x"][1], LOWER_TOP - 0.01), (t["x"][1], t["z1"]), (t["back"], t["z1"])],
               -t["y"], t["y"])
    for sv in YAW:
        c = (sv.O[0], sv.O[1], 0)
        geom.cyl(p, c, 2, BEARING["D"] / 2 - 0.05, HIP_BEARING_Z[0], SEAT_Z1 + 0.1, cut=True)  # press seat
        geom.cyl(p, c, 2, BEARING["D"] / 2 - 2.9, BASE_Z[0] - 0.1, HIP_BEARING_Z[0] + 0.01, cut=True)  # race clearance
    for sv in YAW:  # the hip-pitch bracket's front (19.2 … 25.7 from the yaw axis) swings over the slab at ±30°
        s_ = 1 if sv.O[1] > 0 else -1
        ang = [math.radians(a) for a in range(-80, -4, 5)]
        pts = [(sv.O[0] + 19.0 * math.cos(a), sv.O[1] + s_ * 19.0 * math.sin(a)) for a in ang]
        pts += [(sv.O[0] + 27.0 * math.cos(a), sv.O[1] + s_ * 27.0 * math.sin(a)) for a in reversed(ang)]
        geom.prism(p, 2, pts, -16.1, SEAT_Z1 + 0.1, cut=True)
    for x, y in TRUNK_SCREWS:
        insert_boss(p, (x, y, 0), 2, LOWER_TOP, LOWER_TOP - 8)
    for x, y in BODY_SCREWS:
        insert_boss(p, (x, y, 0), 2, BASE_Z[0], BASE_Z[0] + 8)
    printed(p.name.value, PLA15, orientation="-z face down")
    return p


# upper frame, measured from upstream trunk_top: a solid core between the yaw servos (|y| ≤ 22.6, chamfered at the
# front top), the yaw servos held by floor, back wall and lid (open outboard and forward), a 10 mm floor under the
# neck servo with side walls, and the rear deck the driver board stands on (IMU under it)
CORE = dict(y=22.6, back=-59.1, front_top=(-21.4, -11.5, 75.9), neck_floor=54.9, neck_wall=(16.1, 72.5))
DECK = dict(x=(-109.11, -64.1), y=25.0, z=(47.8, 55.79))
YAW_LID = (83.9, 85.79)  # upstream's lid is at 82.8; ours clears the STS3215 case top (83.89 with clearance)
SLOT = dict(x=(-29.0, 0.4), back_top=-32.4, y=10.1, z1=49.9)  # takes the lower frame's key
SCREW_SEAT = 51.9  # trunk screws' heads, in counterbores from the neck floor


def frame_upper():
    """Upper frame (upstream trunk_top): solid core, hip-yaw servo bays, neck servo floor and walls, rear deck."""
    (x0, y0, z0), (x1, y1, z1) = TRUNK["top"]
    p = new_part("OD-0102 FRAME, TRUNK, UPPER")
    floor = (z0, YAW[0].O[2] - 0.3)  # 44.79 … 47.59 (yaw servos' output faces sit on it)
    c = CORE
    fx, fx1, fz = c["front_top"]
    geom.prism(p, 1, [(c["back"], z0), (x1, z0), (x1, c["neck_floor"]), (fx1, c["neck_floor"]), (fx1, fz), (fx, z1),
                      (c["back"], z1)], -c["y"], c["y"])
    yaw_lo, yaw_hi = YAW[0].case_box(CL)
    for s_ in (-1, 1):  # yaw bays: floor, back wall, lid
        ya, yb = sorted((s_ * c["y"], s_ * y1))
        box(p, (c["back"], ya, z0), (yaw_lo[0] + 32.3, yb, floor[1]))
        box(p, (c["back"], ya, z0), (yaw_lo[0] + 0.01, yb, z1))
        box(p, (c["back"], ya, YAW_LID[0]), (yaw_lo[0] + 32.3, yb, z1))
        box(p, (-36.5, s_ * 25.7 if s_ > 0 else -44.2, YAW_LID[0] - 0.1), (-30.0, 44.2 if s_ > 0 else -25.7, z1 + 0.1),
            cut=True)  # cable slot in the lid
    for s_ in (-1, 1):  # neck servo side walls
        ya, yb = sorted((s_ * c["neck_wall"][0], s_ * c["y"]))
        box(p, (fx1, ya, c["neck_floor"] - 0.01), (x1, yb, c["neck_wall"][1]))
    d = DECK
    box(p, (d["x"][0], -d["y"], d["z"][0]), (d["x"][1] + 0.01, d["y"], d["z"][1]))
    geom.prism(p, 1, [(d["x"][1], d["z"][0]), (d["x"][1] + 3.0, z0), (c["back"] + 0.01, z0), (c["back"] + 0.01, 60.8),
                      (d["x"][1], d["z"][1])], -d["y"], d["y"])
    from open_duck.electronics import IMU, IMU_HOLES

    for x, y in IMU_HOLES:  # IMU bosses down from the deck
        geom.cyl(p, (x, y, 0), 2, 2.4, IMU[1][2], d["z"][0] + 0.01)
    t = SLOT
    geom.prism(p, 1, [(t["x"][0], z0 - 0.1), (t["x"][1], z0 - 0.1), (t["x"][1], t["z1"]), (t["back_top"], t["z1"])],
               -t["y"], t["y"], cut=True)
    for sv in YAW:
        servo_pocket(p, sv, a_extra=(0.0, 0.0), l=(-STS["out_from_end"] - 20.0, STS["length"] - STS["out_from_end"]))
        lo, hi = sv.case_box(CL)  # slides in from outboard
        ya, yb = (hi[1] - 0.01, y1 + 1.0) if sv.O[1] > 0 else (-y1 - 1.0, lo[1] + 0.01)
        box(p, (lo[0], ya, lo[2]), (hi[0] + 20.0, yb, hi[2]), cut=True)
        geom.cyl(p, sv.O, 2, 11.75, floor[0] - 0.1, floor[1] + 0.1, cut=True)  # horn + the hip cap's boss pass
        for k in (2, 3):  # far mounting pilots on the output (top) face, screws from below
            l, wv = mount_hole("top", k)
            geom.cyl(p, sv.at(0, l, wv), 2, FDM["m2_clear"] / 2, floor[0] - 0.1, floor[1] + 0.1, cut=True)
    servo_pocket(p, NECK, l=(-STS["out_from_end"] - 20.0, STS["length"] - STS["out_from_end"]))
    lo, hi = NECK.case_box(CL)
    for y0, y1_ in ((hi[1] - 0.01, hi[1] + 8.5), (lo[1] - 6.0, lo[1] + 0.01)):  # the neck plates (+ drive horn screw heads) turn here
        box(p, (lo[0] - 3.0, y0, 76.5), (hi[0] + 3.0, y1_, z1 + 0.1), cut=True)
    for k in (2, 3):  # neck servo far mounting pilots on both A faces, screws along ±y
        for face, a0, a1 in (("bottom", -STS["height"] - 3.0, -STS["height"] / 2), ("top", -STS["height"] / 2, 3.0)):
            cc = NECK.at(0, *mount_hole(face, k))
            ya, yb = sorted((NECK.a_coord(a0), NECK.a_coord(a1)))
            geom.cyl(p, cc, 1, FDM["m2_clear"] / 2, ya, yb, cut=True)
    for x, y in TRUNK_SCREWS:
        geom.cyl(p, (x, y, 0), 2, FDM["m3_clear"] / 2, z0 - 0.1, SCREW_SEAT + 0.1, cut=True)
        geom.cyl(p, (x, y, 0), 2, FDM["m3_cbore"] / 2, SCREW_SEAT, c["neck_floor"] + 0.1, cut=True)
    # Waveshare adapter: its header pins come through the deck, the USB-C faces the back
    for (x0_, y0_), (x1_, y1_) in (((-96.6, -8.2), (-93.0, 8.2)), ((-81.4, -5.7), (-77.8, 5.5))):
        box(p, (x0_, y0_, z0 - 0.1), (x1_, y1_, d["z"][1] + 0.1), cut=True)
    printed(p.name.value, PLA15, orientation="-z face down (floor on the bed)", supports=True)
    return p


def frame_purchased():
    out = []
    for sv, tag in zip(YAW, ("LEFT", "RIGHT")):
        out.append(buy.sts3215(sv, f"HIP YAW, {tag}"))
        c = (sv.O[0], sv.O[1], sum(HIP_BEARING_Z) / 2)
        out.append(buy.bearing_6804(c, 2, f"HIP YAW, {tag}"))
    out.append(buy.sts3215(NECK, "NECK PITCH"))
    return out


def frame_fasteners():
    out = []
    for k, (x, y) in enumerate(TRUNK_SCREWS):
        out.append(buy.screw_m3(Site((x, y, SCREW_SEAT), (0, 0, -1)), 10, f"TRUNK FRAME, {k + 1}"))  # head in the neck floor's counterbore
        out.append(buy.insert_m3((x, y, LOWER_TOP), (0, 0, -1), f"TRUNK FRAME, {k + 1}"))
    return out


# ============================================================================================ body shells
def _octagon(inset: float = 0.0):
    """Body section (y, z) as a polygon, inset by ``inset`` (the shell's inner face)."""
    b = BODY
    hw, bw, tw = b["half_w"] - inset, b["bottom_half_w"] - inset * 0.6, b["top_half_w"] - inset * 0.6
    zb, zt = b["z_bottom"] + inset, b["z_top"] - inset
    zl, zh = b["z_side_low"], b["z_side_high"]
    return [(-bw, zb), (bw, zb), (hw, zl), (hw, zh), (tw, zt), (-tw, zt), (-hw, zh), (-hw, zl)]


# Back shell (upstream body_back): the section tapers from x BACK_BAND_X to the end section at x_back (half width 15,
# z −5.1 … 57.9, measured from upstream). Upstream starts the taper at the middle shell (x −114); here the full
# section runs on to x −125 over the bulkhead and the power switch.
BACK_BAND_X = -125.0
BACK_END = dict(half_w=15.0, z_bottom=-5.1, z_top=57.9)


def _back_end_octagon(inset: float = 0.0):
    """End octagon (y, z) of the back shell at ``x_back``, matching the 8-vertex order of ``_octagon``."""
    b, e = BODY, BACK_END
    # Preserve the same chamfer proportions as _octagon() so corresponding edges stay coplanar/ruled.
    scale_y = e["half_w"] / b["half_w"]
    hw = max(1.0, e["half_w"] - inset)
    bw = max(0.5, b["bottom_half_w"] * scale_y - inset * 0.6)
    tw = max(0.5, b["top_half_w"] * scale_y - inset * 0.6)
    zb = e["z_bottom"] + inset
    zt = e["z_top"] - inset
    # Interpolate side vertical band proportionally between zb and zt.
    h_full = b["z_top"] - b["z_bottom"]
    h_end = zt - zb
    zl = zb + h_end * (b["z_side_low"] - b["z_bottom"]) / h_full
    zh = zb + h_end * (b["z_side_high"] - b["z_bottom"]) / h_full
    return [(-bw, zb), (bw, zb), (hw, zl), (hw, zh), (tw, zt), (-tw, zt), (-hw, zh), (-hw, zl)]


def _back_taper(part, inset: float, cut: bool = False):
    """Exact 2-section ruled loft along X (YZ planes) from the full body octagon to the tapered back end.

    Replaces the old 30-slice XY-plane loft whose staircase edges grazed the planar octagon chamfers and
    produced sawtooth boolean slivers in OCCT/replicad."""
    from cadbuildr.foundation import Line, Loft, Point, Polygon, Sketch

    b = BODY
    x0 = BACK_BAND_X + (0.2 if cut else 0.01)
    x1 = b["x_back"] + inset
    sections = ((x0, _octagon(inset)), (x1, _back_end_octagon(inset)))
    shapes, sks = [], []
    for x, pts in sections:
        sk = Sketch(part.yz().get_parallel_plane(x))
        P = [Point(sk, y, z) for y, z in pts]
        shapes.append(Polygon(lines=[Line(P[i], P[(i + 1) % len(P)]) for i in range(len(P))]))
        sks.append(sk)
    part.add_operation(Loft(shapes=shapes, sketchs=sks, ruled=True, cut=cut))


# the middle-bottom shell is open on both sides here: the hip yokes and pelvis swing (at hip yaw ±30° the hip-pitch
# bracket's front plate reaches x 19.1 at the shell wall, the thigh's idler plate x −61.0). Upstream's opening is
# x −55 … 15.
HIP_OPENING_X = (-62.0, 21.5)
# middle-bottom floor, measured from upstream (y = 0): a slab with its top flat at the trunk base forward of x −82,
# its underside flat at the shell bottom forward of x −55, both rising to the back joint (x −114)
FLOOR_XZ = [(-114.0, -15.0), (-82.0, -23.91), (36.0, -23.91), (36.0, -35.11), (-55.0, -35.11), (-114.0, -18.0)]
# front plate → middle shells: M3 x 8 from the front into heat-set inserts in bosses at the shells' front ends
FRONT_SCREWS = ((-45.0, 2.9), (45.0, 2.9), (-45.0, 42.6), (45.0, 42.6), (-45.0, 82.3), (45.0, 82.3),
                (-29.4, 97.9), (29.4, 97.9))
FRONT_BOSS = dict(r=3.2, x0=28.0, seat=39.0)


def _front_bosses(p, z_range):
    """Insert bosses at the shell's front end for the front plate's screws, webbed out to the wall."""
    b = BODY
    for y, z in FRONT_SCREWS:
        if not z_range[0] < z < z_range[1]:
            continue
        x0, x1 = FRONT_BOSS["x0"], b["x_front_in"]
        geom.cyl(p, (0, y, z), 0, FRONT_BOSS["r"], x0, x1)
        s_ = 1 if y > 0 else -1
        if abs(y) > 40:  # side wall: web straight out
            box(p, (x0, min(y, s_ * (b["half_w"] - b["wall"] / 2)), z - 2.4), (x1, max(y, s_ * (b["half_w"] - b["wall"] / 2)), z + 2.4))
        else:  # top chamfer: web up and out
            box(p, (x0, min(y, s_ * 40.0), z - 2.4), (x1, max(y, s_ * 40.0), z + 2.4))
        insert_boss(p, (0, y, z), 0, x1, x0)


def shells():
    b = BODY
    t = b["wall"]
    xs, xf = b["x_battery"], b["x_front_in"]
    zs = b["z_split"]
    mb = new_part("OD-0111 SHELL, BODY, MIDDLE BOTTOM")
    geom.prism(mb, 0, _octagon(), xs, xf)
    geom.prism(mb, 0, _octagon(t), xs - 0.1, xf + 0.1, cut=True)
    box(mb, (xs - 1, -60, zs), (xf + 1, 60, b["z_top"] + 1), cut=True)
    geom.prism(mb, 1, FLOOR_XZ, -b["half_w"], b["half_w"])  # floor slab, trimmed to the octagon below
    for s_ in (-1, 1):
        o = [(s_ * b["bottom_half_w"], b["z_bottom"]), (s_ * b["half_w"], b["z_side_low"]), (s_ * (b["half_w"] + 5), b["z_side_low"]),
             (s_ * (b["half_w"] + 5), b["z_bottom"] - 5), (s_ * b["bottom_half_w"], b["z_bottom"] - 5)]
        geom.prism(mb, 0, o, xs - 1, xf + 1, cut=True)
    # hip openings start 0.05 under the frame's base plate: the chamfered walls stop short of it
    box(mb, (HIP_OPENING_X[0], -60, TRUNK["bottom"][0][2] - 0.05), (HIP_OPENING_X[1], 60, zs + 1), cut=True)
    for x, y in BODY_SCREWS:
        geom.cyl(mb, (x, y, 0), 2, FDM["m3_clear"] / 2, b["z_bottom"] - 1, TRUNK["bottom"][0][2] + 0.1, cut=True)
        geom.cyl(mb, (x, y, 0), 2, FDM["m3_cbore"] / 2, b["z_bottom"] - 1, b["z_bottom"] + 4.0, cut=True)
    _front_bosses(mb, (b["z_bottom"], zs))
    mt = new_part("OD-0112 SHELL, BODY, MIDDLE TOP")
    geom.prism(mt, 0, _octagon(), xs, xf)
    geom.prism(mt, 0, _octagon(t), xs - 0.1, xf + 0.1, cut=True)
    box(mt, (xs - 1, -60, b["z_bottom"] - 1), (xf + 1, 60, zs), cut=True)
    # neck slot: the neck plates swing −20 … +65° about the neck-pitch axis
    box(mt, (-32.0, -26.0, zs), (34.0, 26.0, b["z_top"] + 1), cut=True, r=6.0)
    _front_bosses(mt, (zs, b["z_top"]))
    fr = new_part("OD-0113 SHELL, BODY, FRONT")
    # upstream body_front: a solid plate of the body section, its front edge chamfered 3 mm
    geom.prism(fr, 0, _octagon(), xf, b["x_front"] - 3.0)
    for k, (xa, xb) in enumerate(((b["x_front"] - 3.0, b["x_front"] - 2.0), (b["x_front"] - 2.0, b["x_front"] - 1.0),
                                  (b["x_front"] - 1.0, b["x_front"]))):
        geom.prism(fr, 0, _octagon(0.5 + k), xa - 0.01, xb)
    for y, z in FRONT_SCREWS:
        geom.cyl(fr, (0, y, z), 0, FDM["m3_clear"] / 2, xf - 0.1, FRONT_BOSS["seat"] + 0.1, cut=True)
        geom.cyl(fr, (0, y, z), 0, 3.25, FRONT_BOSS["seat"], b["x_front"] + 0.1, cut=True)
    bk = new_part("OD-0114 SHELL, BODY, BACK")
    # full section over the battery bay's bulkhead (its screws go through these side walls), then the upstream
    # body_back taper to the end section
    geom.prism(bk, 0, _octagon(), BACK_BAND_X, xs)
    _back_taper(bk, 0.0)
    geom.prism(bk, 0, _octagon(t), BACK_BAND_X - 0.3, xs + 0.1, cut=True)
    _back_taper(bk, t, cut=True)
    for p, o in ((mb, "-z face down"), (mt, "+z face down"), (fr, "+x face down"), (bk, "-x face down")):
        printed(p.name.value, PLA15, orientation=o, supports=p is mt)
    for p in (mb, mt, fr, bk):
        p.paint(COLOR["white"], 0.0)
    return [mb, mt, fr, bk]


def shell_fasteners():
    out = []
    for k, (x, y) in enumerate(BODY_SCREWS):
        out.append(buy.screw_m3(Site((x, y, BODY["z_bottom"] + 4.0), (0, 0, 1)), 12, f"BODY FLOOR, {k + 1}"))
        out.append(buy.insert_m3((x, y, BASE_Z[0]), (0, 0, 1), f"BODY FLOOR, {k + 1}"))
    for k, (y, z) in enumerate(FRONT_SCREWS):
        out.append(buy.screw_m3(Site((FRONT_BOSS["seat"], y, z), (-1, 0, 0)), 8, f"BODY FRONT, {k + 1}"))
        out.append(buy.insert_m3((BODY["x_front_in"], y, z), (-1, 0, 0), f"BODY FRONT, {k + 1}"))
    return out
