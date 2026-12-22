"""Head: the yaw → roll yoke (upstream head_yaw_to_roll), the head shell with its floor and the roll bearing
seat, the roll-servo bracket (upstream head_roll_mount), the two antenna servos with their holders and antennas,
and the head electronics (Pi Zero 2 W, 5 V UBEC, camera, eyes, speaker).

Departure from upstream, kept small: the head shell and its bottom sheet are one print (floor-down, supports
for the crown through the floor opening), because the floor carries the roll bearing seat."""

from __future__ import annotations

import math

from cadbuildr.foundation import Line, Loft, Point, Polygon, Sketch
from cadbuildr.motion import geom, place
from cadbuildr.motion.fasteners import Site

from open_duck import purchased as buy
from open_duck.features import box, horn_holes, insert_boss, new_part, place_local, quat_from_axes
from open_duck.leg import _case_screws, _horn_screws
from open_duck.params import (BEARING, COLOR, FDM, HEAD, HEAD_BEARING_X, HEAD_FACES, JOINTS, SERVOS, STS,
                              mount_hole)
from open_duck.sources import PLA15, bought, printed

YAW, ROLL = SERVOS["head_yaw"], SERVOS["head_roll"]
PLATE = 3.0
CL = FDM["clear_case"]
RY, RZ = ROLL.O[1], ROLL.O[2]  # roll axis (y, z) = (0.1, 193.851)
HW_CASE = STS["width"] / 2 + CL  # 12.66

# ============================================================================================ yaw → roll yoke
YOKE_FLOOR = (171.75, 177.8)  # upstream's 6 mm floor; the yaw servo's end sits 2.75 deep in it (our STS3215 case)
YOKE_R = (28.6, 40.0)  # floor annulus about the yaw axis: the pitch → yaw bracket's arms (r ≤ 25.3) turn inside it
YOKE_X = (-39.5, ROLL.a_coord(STS["drive_horn"][1]))  # … roll drive-horn face, x 41.95
FRONT_X = (YAW.case_box(CL)[1][0] + 0.04, YOKE_X[1])  # upstream's 5 mm front plate, from the yaw servo's end
TAB_Z = (YAW.O[2] + CL, YAW.O[2] + CL + PLATE)  # on the yaw servo's top face, round its far-end case holes
BACK_X = (-40.0, -27.7)  # upstream's back block: 2.4 mm outside the pitch → yaw bracket's sweep
BACK_HW, BACK_TOP = 13.9, 206.8  # half width, arch top
PIN_X = (HEAD_BEARING_X[0], BACK_X[0] + 0.01)  # through the 6804's inner race


def yoke():
    p = new_part("OD-0610 BRACKET, HEAD YAW TO ROLL")
    xc, yc = YAW.O[0], YAW.O[1]
    geom.prism(p, 2, geom.arc_pts((xc, yc), YOKE_R[0], YOKE_R[1], 0, 360, 61), *YOKE_FLOOR)
    box(p, (YOKE_X[0] - 20, -50, YOKE_FLOOR[0] - 1), (YOKE_X[0], 50, YOKE_FLOOR[1] + 1), cut=True)
    box(p, (YOKE_X[1], -50, YOKE_FLOOR[0] - 1), (YOKE_X[1] + 20, 50, YOKE_FLOOR[1] + 1), cut=True)
    # front plate on the roll drive horn, top tab on the yaw case, back plate + pin into the head's bearing
    # sharp edges: a rounded box here makes the pinned kernel drop every later cut on the floor (case holes)
    box(p, (FRONT_X[0], RY - HW_CASE, YOKE_FLOOR[0]), (FRONT_X[1], RY + HW_CASE, TAB_Z[1]))
    box(p, (26.0, yc - HW_CASE, TAB_Z[0]), (FRONT_X[1], yc + HW_CASE, TAB_Z[1]))
    box(p, (BACK_X[0], RY - BACK_HW, YOKE_FLOOR[0]), (BACK_X[1], RY + BACK_HW, BACK_TOP - BACK_HW))
    geom.cyl(p, (0, RY, BACK_TOP - BACK_HW), 0, BACK_HW, BACK_X[0], BACK_X[1])
    geom.cyl(p, (0, RY, RZ), 0, BEARING["d"] / 2 - 0.05, PIN_X[0], PIN_X[1])
    lo, hi = YAW.case_box(CL)
    box(p, (lo[0], lo[1], lo[2]), (hi[0], hi[1], YOKE_FLOOR[1] + 0.1), cut=True)  # the yaw servo's end in the floor
    for k in (2, 3):  # mounting pilots under the yaw servo's far end (bottom face) and on its top face
        geom.cyl(p, YAW.at(0, *mount_hole("bottom", k)), 2, FDM["m2_clear"] / 2, YOKE_FLOOR[0] - 0.1,
                 YAW.a_coord(-STS["height"]) - CL + 0.1, cut=True)
        geom.cyl(p, YAW.at(0, *mount_hole("top", k)), 2, FDM["m2_clear"] / 2, TAB_Z[0] - 0.1, TAB_Z[1] + 0.1, cut=True)
    horn_holes(p, ROLL, STS["drive_horn"][1], STS["drive_horn"][1] + FRONT_X[1] - FRONT_X[0] + 0.1,
               cbore_from=STS["drive_horn"][1] + 1.5)
    printed(p.name.value, PLA15, orientation="floor (−z face) down", supports=True)
    return p


def yoke_fasteners():
    # heads counterbored 1.5 into the plate: they face the yaw servo's end 1.3 away
    out = _horn_screws(ROLL, STS["drive_horn"][1] + 1.5, 5, "HEAD ROLL")
    out += _case_screws(YAW, 0.0, (2, 3), "HEAD YAW, TOP", +1)
    out += _case_screws(YAW, -STS["height"], (2, 3), "HEAD YAW, BOTTOM", -1,
                        head_off=YAW.a_coord(-STS["height"]) - YOKE_FLOOR[0])  # heads under the yoke floor
    return out


def yoke_purchased():
    return [buy.sts3215(YAW, "HEAD YAW"), buy.horn(ROLL, "HEAD ROLL")]


# ============================================================================================ head shell
FLOOR = HEAD["floor_z"]
TOP = HEAD["top_z"]
WALL = HEAD["wall"]
FLOOR_TOP = FLOOR[0] + WALL  # the shelled loft's floor: 174.5 … 176.9
# windows through the back chamfers where the antenna servos' gear covers pass (upstream head.stl is open there
# along the chamfer from about (−83, 48) to (−65, 61), z 178 … 205); sized on the SG90 envelope + 1
HOLDER_CUT = {"l": ((-85.0, 40.7, 182.4), (-59.6, 62.0, 205.0)), "r": ((-85.0, -62.0, 182.4), (-59.6, -40.5, 205.0))}
OPENING = ((-40.4, -47.0), (43.0, 47.0))  # floor opening: yoke roll sweep + bracket arms in yaw
SEAT = (HEAD_BEARING_X[0] - 2.4, HEAD_BEARING_X[1] - 0.3)  # bearing housing, x −49.5 … −40.4
EYES = ((101.0, 32.0, 207.0), (101.0, -32.0, 207.0))
EYE_D = 22.0
CAMERA = (101.0, RY, 190.0)
ROOF_SCREWS = ((46.0, 27.5), (46.0, -27.5), (76.0, 27.5), (76.0, -27.5))  # roll bracket lugs (upstream)


def head_outline(z, inset=0.0):
    """Half outline of the head at height ``z``: front corner, cheek corner, back corner (x, y >= 0). ``inset`` moves the
    walls in, in plan, and the sloped crown down by as much."""
    f, dz = HEAD_FACES, z - HEAD_FACES["z_ref"]
    a, b, c = f["side"]
    a -= inset * math.hypot(1.0, b)
    cheek = f["cheek_y"][0] + f["cheek_y"][1] * dz - inset
    x0, z0, k = f["crown"]
    back = max(f["back_x"][0] + f["back_x"][1] * dz + inset, x0 + k * (z + inset - z0))
    return [(HEAD["front_x"] - inset, cheek), ((cheek - a - c * dz) / b, cheek), (back, a + b * back + c * dz)]


def _crown_z(inset=0.0):
    """Height where the sloped crown meets the back wall."""
    (xb, m), (x0, z0, k), zr = HEAD_FACES["back_x"], HEAD_FACES["crown"], HEAD_FACES["z_ref"]
    return (xb + inset - m * zr - x0 - k * (inset - z0)) / (k - m)


def _skin(part, z_bottom, z_top, inset=0.0, cut=False):
    """Ruled loft of the head's flat walls. The corners move linearly between the three sections, so every face is an
    exact plane."""
    shapes, sks = [], []
    for z in (z_bottom, _crown_z(inset), z_top):
        half = head_outline(z, inset)
        sk = Sketch(part.xy().get_parallel_plane(z))
        P = [Point(sk, x, y) for x, y in half + [(x, -y) for x, y in reversed(half)]]
        shapes.append(Polygon(lines=[Line(P[i], P[(i + 1) % len(P)]) for i in range(len(P))]))
        sks.append(sk)
    part.add_operation(Loft(shapes=shapes, sketchs=sks, ruled=True, cut=cut))


def shell():
    p = new_part("OD-0601 SHELL, HEAD")
    # solid outer skin minus the inner skin: floor and crown come out closed, walls ~2.4 normal to the surface
    _skin(p, FLOOR[0], TOP)
    _skin(p, FLOOR_TOP, TOP - WALL, inset=WALL, cut=True)
    # floor opening, eye / camera / projector openings in the flat face
    box(p, (OPENING[0][0], OPENING[0][1], FLOOR[0] - 1), (OPENING[1][0], OPENING[1][1], FLOOR_TOP + 1), cut=True, r=8.0)
    for x, y, z in EYES:
        geom.cyl(p, (x, y, z), 0, EYE_D / 2, x - WALL - 1, x + 1, cut=True)
    geom.cyl(p, CAMERA, 0, 5.0, CAMERA[0] - WALL - 1, CAMERA[0] + 1, cut=True)
    for lo, hi in HOLDER_CUT.values():  # the antenna servos' gear covers pass through the back chamfers
        box(p, lo, hi, cut=True, r=3.0)
    # roll bearing housing on the floor, behind the opening
    hz = RZ + BEARING["D"] / 2 + 2.4
    box(p, (SEAT[0], RY - 20.0, FLOOR_TOP - 0.01), (SEAT[1], RY + 20.0, RZ), r=0.0)
    geom.cyl(p, (0, RY, RZ), 0, hz - RZ, SEAT[0], SEAT[1])
    geom.cyl(p, (0, RY, RZ), 0, BEARING["D"] / 2 - 0.05, HEAD_BEARING_X[0], SEAT[1] + 0.1, cut=True)  # press seat
    geom.cyl(p, (0, RY, RZ), 0, BEARING["D"] / 2 - 2.5, SEAT[0] - 0.1, HEAD_BEARING_X[0] + 0.01, cut=True)  # lip
    for x, y in ROOF_SCREWS:  # roll bracket screws from the crown, through bosses down to the bracket's lugs
        geom.cyl(p, (x, y, 0), 2, LUG_R, LUG_TOP, TOP - WALL + 0.01)
        geom.cyl(p, (x, y, 0), 2, FDM["m3_clear"] / 2, LUG_TOP - 0.1, TOP + 0.1, cut=True)
    for x, y in PI_HOLES:  # Pi standoffs from the crown
        geom.cyl(p, (x, y, 0), 2, 3.0, PI_Z[1], TOP - WALL + 0.01)
        geom.cyl(p, (x, y, 0), 2, 1.1, PI_Z[1] - 0.1, PI_Z[1] + 5.0, cut=True)  # M2.5 self-tapping
    for (cx, cy), dy in ((AMP_C, -7.1), (MIC_C, -3.9)):  # recess under each board's header-pin row (pins 8.3 long)
        box(p, (cx - 8.5, cy + dy - 1.5, FLOOR_TOP - 2.0), (cx + 8.5, cy + dy + 1.5, FLOOR_TOP + 0.1), cut=True)
    for x, y in BOARD_HOLES:  # amp + mic standoffs on the floor (M2.5 self-tapping)
        geom.cyl(p, (x, y, 0), 2, 2.2, FLOOR_TOP - 0.01, FLOOR_TOP + BOARD_STANDOFF)
        geom.cyl(p, (x, y, 0), 2, 1.1, FLOOR_TOP + BOARD_STANDOFF - 4.0, FLOOR_TOP + BOARD_STANDOFF + 0.1, cut=True)
    printed(p.name.value, PLA15, orientation="floor (−z face) down", supports=True)
    return p


# ============================================================================================ roll bracket
# upstream head_roll_mount: x 41 … 81, y ±19.4, z 216.8 … 231.9, lugs at z … 223.8. Ours starts at x 42.25 (the yoke's
# top tab, x … 41.95, swings under it in roll) and ends 2.4 behind our roll servo's end
RB_X = (YOKE_X[1] + 0.3, 81.0)  # 42.25 … 81 (upstream's back wall)
RB_Z = (216.8, TOP - WALL)
RB_HW = 19.4
LUG_TOP, LUG_R = 223.8, 4.5


def roll_bracket():
    """Upstream head_roll_mount: a block over the roll servo's upper end (pocket open downward, two case screws
    through the back wall) with four lugs; M3 screws from the crown through the shell's bosses into lug inserts."""
    p = new_part("OD-0602 BRACKET, HEAD ROLL")
    cap = ROLL.at(0, STS["length"] - STS["out_from_end"])[2] + CL
    box(p, (RB_X[0], RY - RB_HW, RB_Z[0]), (RB_X[1], RY + RB_HW, RB_Z[1]))
    for x, y in ROOF_SCREWS:
        geom.cyl(p, (x, y, 0), 2, LUG_R, RB_Z[0], LUG_TOP)
        box(p, (x - LUG_R, y - 1.0 if y > 0 else RY - RB_HW + 0.5, RB_Z[0]),
            (x + LUG_R, RY + RB_HW - 0.5 if y > 0 else y + 1.0, LUG_TOP))
        insert_boss(p, (x, y, 0), 2, LUG_TOP, RB_Z[0])
    # pocket: upstream's is 30.8 wide (the two case screws through the back wall locate the servo across)
    # upstream's pocket, open downward: x 45 … 77 over the case, a slot to the top face (43.9) round the output
    # boss and one to 78.9 round the bottom cover's step; with our stepped case (STS_LAYERS) + clearance added
    top = ROLL.at(0, 0)[0]
    for x0, x1, hy, z1 in ((45.0, 77.0, 15.4, 229.3), (top, 77.0, 7.0, 229.3), (45.0, top + 35.0, 9.0, 224.0)):
        box(p, (x0, RY - hy, RB_Z[0] - 0.1), (x1, RY + hy, z1), cut=True)
    for lo, hi in ROLL.case_layers(CL):
        if hi[2] > RB_Z[0]:
            box(p, (lo[0], lo[1], RB_Z[0] - 0.1), hi, cut=True)
    for k in (2, 3):  # bottom-face far pilots (the screws come in from the bottom face, roll_fasteners)
        l, wv = mount_hole("bottom", k)
        geom.cyl(p, ROLL.at(0, l, wv), 0, FDM["m2_clear"] / 2, 76.9, RB_X[1] + 0.1, cut=True)  # to the pocket (77)
    printed(p.name.value, PLA15, orientation="top (+z face) down")
    return p


def roll_fasteners():
    out = [buy.screw_m3(Site((x, y, TOP), (0, 0, -1)), 16, f"HEAD ROLL BRACKET, {k + 1}") for k, (x, y) in
           enumerate(ROOF_SCREWS)]
    out += [buy.insert_m3((x, y, LUG_TOP), (0, 0, -1), f"HEAD ROLL BRACKET, {k + 1}") for k, (x, y) in
            enumerate(ROOF_SCREWS)]
    out += _case_screws(ROLL, -STS["height"], (2, 3), "HEAD ROLL", -1, head_off=RB_X[1] - ROLL.at(-STS["height"])[0])
    return out


def head_purchased():
    c = (sum(HEAD_BEARING_X) / 2, RY, RZ)
    return [buy.sts3215(ROLL, "HEAD ROLL"), buy.bearing_6804(c, 0, "HEAD ROLL")]


# ============================================================================================ antennas
SG90_POSE = {  # upstream sg90 placements (world = R · local + t); the library SG90's frame matches upstream's
    "l": (((-0.965, 0.0, -0.263), (-0.255, -0.245, 0.935), (-0.064, 0.97, 0.236)), (-60.86, 33.24, 187.6)),
    "r": (((-0.965, 0.0, -0.263), (0.255, -0.245, -0.935), (-0.064, -0.97, 0.236)), (-60.86, -33.04, 187.6)),
}
SG = dict(l=22.8, w=12.2, ear_z=15.9, ear_t=2.5, ear_pitch=27.8, out=(5.68, 0.0, 30.95))


def _pose(side):
    R, t = SG90_POSE[side]
    cols = [tuple(R[i][j] for i in range(3)) for j in range(3)]
    return quat_from_axes(*cols), t


def sg90(side):
    from cadbuildr.robotics import HobbyServo

    tag = "LEFT" if side == "l" else "RIGHT"
    s = buy.lib(HobbyServo("SG90"), "SG90", "SERVO, ANTENNA", tag)  # upstream: Miuzei MS18 (SG90 size)
    q, t = _pose(side)
    return place(s, q, t)


def antenna_cradle(side):
    """Cradle round the SG90 (modeled in the servo's frame), ears screwed on top, foot down to the head floor
    (ours: upstream screws the SG90 to head features; our closed head shell has none there)."""
    tag = "LEFT" if side == "l" else "RIGHT"
    p = new_part(f"OD-062{3 if side == 'l' else 4} CRADLE, ANTENNA SERVO, {tag}")
    hl, hw = SG["l"] / 2 + CL, SG["w"] / 2 + CL
    w = 2.4
    box(p, (-hl - w, -hw - w, -w), (hl + w, hw + w, SG["ear_z"] - 0.01))
    for x in (-SG["ear_pitch"] / 2, SG["ear_pitch"] / 2):  # ear bosses (cut back to the pocket below)
        geom.cyl(p, (x, 0, 0), 2, 3.0, 0, SG["ear_z"] - 0.01)
    box(p, (-hl, -hw, -0.01), (hl, hw, SG["ear_z"] + 0.1), cut=True)
    s = 1 if side == "l" else -1
    # foot towards the head floor (local −y on the left servo, +y on the right one), trimmed to the floor plane
    R, t = SG90_POSE[side]
    n = R[2]  # world z of a local point = n · p + t_z
    y0, y1 = sorted((-s * (hw - 0.01), -s * (hw + 30.0)))
    box(p, (-hl - w, y0, -w), (hl + w, y1, SG["ear_z"]))
    box(p, (-hl - w - 4.0, -2.5, 0.0), (-hl + 0.1, 2.5, 7.0), cut=True)  # lead exit, through the ear boss
    # cut below the floor plane: n·p ≤ zc; the plane tilts slightly along local x (n_x), so the trim is taken at
    # the end that sits lowest (≥ 0.3 clear of the floor everywhere)
    zc = FLOOR_TOP + 0.3 - t[2] + abs(n[0]) * (hl + w + 1)
    ys = [(zc - n[2] * z) / n[1] for z in (-10.0, 30.0)]
    far = -60.0 * s
    geom.prism(p, 0, [(ys[0], -10.0), (ys[1], 30.0), (far, 30.0), (far, -10.0)], -hl - w - 1, hl + w + 1, cut=True)
    for x in (-SG["ear_pitch"] / 2, SG["ear_pitch"] / 2):
        geom.cyl(p, (x, 0, 0), 2, 0.9, SG["ear_z"] - 8.0, SG["ear_z"] + 0.1, cut=True)  # M2 self-tapping
    printed(p.name.value, PLA15, orientation="ear face up")
    q, t = _pose(side)
    return place(p, q, t)


# upstream's antenna holder (left/right_antenna_holder) is a D-shaped tray on the SG90's spline, its rim notched
# where the antenna wire (antenna.stl: Ø1.8, 144 mm, a bead at the tip) lies across it; in the servo's frame
TRAY = dict(r=20.6, flat_x=0.7, wall=2.0, floor=(31.0, 33.0), top=38.0, hub=(2.5, 4.5, 27.9), notch=(2.0, 35.4))  # notch: Ø1.8 wire + 0.1 a side (upstream 1.42)
WIRE = dict(r=0.9, z=34.45, y=(-20.6, 123.4), bead=((4.5, 123.4, 32.5), (7.0, 129.4, 36.3)))


def _d_shape(r, flat_x, ox, oy):
    a0 = math.degrees(math.acos((flat_x - ox) / r))
    return [(flat_x, oy - r * math.sin(math.radians(a0)))] + [
        (ox + r * math.cos(math.radians(a)), oy + r * math.sin(math.radians(a))) for a in range(-int(a0), int(a0) + 1, 8)
    ] + [(flat_x, oy + r * math.sin(math.radians(a0)))]


def antenna_holder(side):
    """The tray on the SG90's spline that carries the antenna wire (upstream antenna_holder)."""
    tag = "LEFT" if side == "l" else "RIGHT"
    p = new_part(f"OD-062{1 if side == 'l' else 2} HOLDER, ANTENNA, {tag}", COLOR["accent"])
    ox, oy, _ = SG["out"]
    T = TRAY
    geom.prism(p, 2, _d_shape(T["r"], T["flat_x"], ox, oy), T["floor"][0], T["top"])
    geom.prism(p, 2, _d_shape(T["r"] - T["wall"], T["flat_x"] + T["wall"], ox, oy), T["floor"][1], T["top"] + 0.1, cut=True)
    r0, r1, zh = T["hub"]
    geom.cyl(p, (ox, oy, 0), 2, r1, zh, T["floor"][0] + 0.01)
    geom.cyl(p, (ox, oy, 0), 2, r0, zh - 0.1, T["floor"][0], cut=True)  # spline socket (press on the 21T spline)
    geom.cyl(p, (ox, oy, 0), 2, 1.3, T["floor"][0] - 0.1, T["floor"][1] + 0.1, cut=True)  # horn screw
    w, zt = T["notch"]
    box(p, (ox - w / 2, oy - T["r"] - 1, T["floor"][1] - 0.01), (ox + w / 2, oy + T["r"] + 1, zt), cut=True)
    printed(p.name.value, PLA15, orientation="tray floor down (posed tilted in the head: the library picks the face)")
    q, t = _pose(side)
    return place(p, q, t)


def antenna(side):
    """The antenna wire lying across the tray through its rim notches, the bead at its tip (upstream antenna.stl)."""
    tag = "LEFT" if side == "l" else "RIGHT"
    p = new_part(f"OD-063{1 if side == 'l' else 2} ANTENNA, {tag}", COLOR["accent"])
    ox, oy, _ = SG["out"]
    zc = WIRE["z"]  # held in the rim notches (as wide as the wire), 0.74 over the tray floor as upstream's
    s = 1 if side == "l" else -1  # the wire rises along local +y on the left servo, −y on the mirrored right one
    y0, y1 = sorted(s * v for v in WIRE["y"])
    geom.cyl(p, (ox, 0, zc), 1, WIRE["r"], y0, y1)
    (bx0, by0, _), (bx1, by1, _) = WIRE["bead"]
    b0, b1 = sorted((s * (by0 - 0.01), s * by1))
    box(p, (bx0, b0, zc - 1.9), (bx1, b1, zc + 1.9))
    printed(p.name.value, PLA15, orientation="along the bed")
    q, t = _pose(side)
    return place(p, q, t)


def antenna_fasteners(side):
    from cadbuildr.motion.fasteners import place_screw
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw

    tag = "LEFT" if side == "l" else "RIGHT"
    out = []
    q, t = _pose(side)
    for k, x in enumerate((-SG["ear_pitch"] / 2, SG["ear_pitch"] / 2)):
        name = bought(f"SG90-SCREW-M2X8 SCREW, EAR, {tag}, {k + 1}", "SG90-SCREW-M2X8", 0.3, 0.0, "ships with the SG90")
        seat, d = (x, 0, SG["ear_z"] + SG["ear_t"]), (0, 0, -1)
        sc = place_screw(lambda: DIN912Screw("M2", 8, with_thread=False), Site(seat, d), name)
        # re-place in the servo frame: compose the screw's local placement with the servo pose
        R = SG90_POSE[side][0]
        rot = lambda v: tuple(sum(R[i][j] * v[j] for j in range(3)) for i in range(3))  # noqa: E731
        sc = _compose(sc, q, t)
        out.append(buy.register(sc, "screw", tuple(a + b for a, b in zip(rot(seat), t)), rot(d), 8, 1.0))
    return out


def _compose(part, q, t):
    """Apply pose (q, t) on top of the part's current placement."""
    import numpy as np

    def m(qq):
        w, x, y, z = qq
        return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                         [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                         [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])

    f = part.frame
    q0 = getattr(f, "quaternion", None) or [1, 0, 0, 0]
    p0 = np.array(f.position, dtype=float)
    Rm = m(q) @ m(q0)
    cols = [tuple(Rm[:, j]) for j in range(3)]
    return place(part, quat_from_axes(*cols), tuple(m(q) @ p0 + np.array(t)))


# ============================================================================================ head electronics
PI_C = (35.55, 47.5)  # upstream Pi Zero 2 W centre (x, y); board under the crown, components down
PI_Z = (221.8, 225.9)
AMP_C, MIC_C = (86.0, -51.0), (86.0, -23.0)  # small breakouts on standoffs: their header pins hang below
BOARD_STANDOFF = 6.6  # amp / mic header pins hang 2.2 below the boards: 0.4 over the floor
PI_AXES = ((-1, 0, 0), (0, 0, -1))  # Pi placement (x, z): its holes come from the library model
BOARD_AXES = ((1, 0, 0), (0, 0, 1))  # amp and mic placement (x, z)


def _holes():
    import cadbuildr.electronics as E
    from cadbuildr.electronics.boards.raspberry_pi_zero import RaspberryPiZero2W

    from open_duck.features import board_holes

    boards = board_holes(E.AudioAmplifier("MAX98357A"), AMP_C, *BOARD_AXES) + board_holes(E.I2SMicrophone(), MIC_C, *BOARD_AXES)
    return boards, board_holes(RaspberryPiZero2W(), PI_C, *PI_AXES)


BOARD_HOLES, PI_HOLES = _holes()  # Adafruit 3006 / 3421 mount_1, mount_2; Pi Zero 2 W 58 x 23


def head_electronics():
    import cadbuildr.electronics as E
    from cadbuildr.electronics.boards.raspberry_pi_zero import RaspberryPiZero2W
    from cadbuildr.robotics import CameraModule

    pi = buy.lib(RaspberryPiZero2W(), "RPI-ZERO-2W", "BOARD, COMPUTE")
    out = [place_local(pi, (PI_C[0], PI_C[1], PI_Z[1]), *PI_AXES)]
    cam = buy.lib(CameraModule("Pi Zero camera OV5647"), "OV5647-ZERO", "CAMERA, FACE")
    out.append(place_local(cam, (CAMERA[0] - WALL - 1.2 - 5.6, CAMERA[1], CAMERA[2]), (0, 1, 0), (1, 0, 0)))
    ubec = buy.lib(E.UBEC(), "UBEC-8A", "BOARD, UBEC 5V")
    out.append(place_local(ubec, (64.0, -54.9, FLOOR_TOP), (0, 1, 0), (0, 0, 1)))
    for x, y, z in EYES:  # diffuser against the wall's inside, the reflector cup behind it, the LED in the cup
        tag = "LEFT" if y > 0 else "RIGHT"
        back = x - WALL - 2.0 - 0.2
        disc = buy.lib(E.AcrylicDisc(), "ACRYLIC-DISC-30X2", "DIFFUSER, EYE", f"{tag} SIDE")
        refl = buy.lib(E.LEDReflector(), "LED-REFLECTOR-20", "REFLECTOR, EYE", f"{tag} SIDE")
        led = buy.lib(E.PowerLED(), "LED-1W", "LED, EYE", f"{tag} SIDE")
        out += [place_local(disc, (back, y, z), (0, 1, 0), (1, 0, 0)),
                place_local(refl, (back - 12.0, y, z), (0, 1, 0), (1, 0, 0)),
                place_local(led, (back - 12.0 - 1.6, y, z), (0, 1, 0), (1, 0, 0))]
    spk = buy.lib(E.Speaker(), "ADA-3968", "SPEAKER, HEAD")
    out.append(place_local(spk, (76.0, 54.0, FLOOR_TOP + 20.0), (1, 0, 0), (0, 0, 1)))
    for cls, pn, noun, (cx, cy) in ((E.AudioAmplifier, "ADA-3006", "BOARD, AUDIO AMP", AMP_C),
                                    (E.I2SMicrophone, "ADA-3421", "BOARD, MICROPHONE", MIC_C)):
        b = buy.lib(cls("MAX98357A") if cls is E.AudioAmplifier else cls(), pn, noun)
        out.append(place_local(b, (cx, cy, FLOOR_TOP + BOARD_STANDOFF), *BOARD_AXES))
    return out


def head_electronics_fasteners():
    """M2.5 x 6 self-tapping screws fastening the Raspberry Pi Zero 2 W, audio amp and I2S mic to their head standoffs."""
    from cadbuildr.motion.fasteners import place_screw
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw

    out = []
    for k, (x, y) in enumerate(PI_HOLES):
        n = bought(f"ISO4762-M2P5X6 SCREW, COMPUTE BOARD, {k + 1}", "ISO4762-M2P5X6", 0.3, 0.05, "ISO 4762 A2")
        site = Site((x, y, PI_Z[1] - 1.6), (0, 0, 1))
        out.append(buy.register(place_screw(lambda: DIN912Screw("M2.5", 6, with_thread=False), site, n), "screw",
                                site.seat, site.direction, 6, 1.25))
    for k, (x, y) in enumerate(BOARD_HOLES):
        tag = "AUDIO AMP" if k < 2 else "MICROPHONE"
        idx = (k % 2) + 1
        n = bought(f"ISO4762-M2P5X6 SCREW, {tag}, {idx}", "ISO4762-M2P5X6", 0.3, 0.05, "ISO 4762 A2")
        site = Site((x, y, FLOOR_TOP + BOARD_STANDOFF + 1.6), (0, 0, -1))
        out.append(buy.register(place_screw(lambda: DIN912Screw("M2.5", 6, with_thread=False), site, n), "screw",
                                site.seat, site.direction, 6, 1.25))
    return out


__all__ = ["yoke", "yoke_fasteners", "yoke_purchased", "shell", "roll_bracket", "roll_fasteners", "head_purchased",
           "sg90", "antenna_cradle", "antenna_holder", "antenna", "antenna_fasteners", "head_electronics",
           "head_electronics_fasteners", "JOINTS"]
