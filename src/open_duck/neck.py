"""Neck: two plates on the neck-pitch horns carrying the head-pitch servo (upstream neck_left_sheet /
neck_right_sheet), and the head-pitch → yaw bracket (upstream head_pitch_to_yaw) that carries the head yaw
servo's horn.

The neck plates are the leg-segment plates turned upside down: the head-pitch servo hangs above the neck-pitch
joint with its far end down, clamped by two case screws per side."""

from __future__ import annotations

import math

from cadbuildr.motion import geom

from open_duck import purchased as buy
from open_duck.features import box, horn_holes, new_part
from open_duck.leg import _horn_screws, segment_fasteners, segment_plates
from open_duck.params import FDM, SERVOS, STS
from open_duck.sources import PLA15, printed

NECK, HEAD_PITCH, HEAD_YAW = SERVOS["neck_pitch"], SERVOS["head_pitch"], SERVOS["head_yaw"]
PLATE = 3.0
CL = FDM["clear_case"]


def neck_plates():
    return segment_plates(NECK, HEAD_PITCH, ("OD-0501 PLATE, NECK, DRIVE SIDE", "OD-0502 PLATE, NECK, IDLER SIDE"))


def neck_fasteners():
    return segment_fasteners(NECK, HEAD_PITCH, "NECK")


# ------------------------------------------------------------------------------------------ pitch → yaw
ARM_TOP = 175.9  # upstream's bridge top: under the yaw servo's stepped bottom cover (z 176.2), a groove for its boss
BRIDGE_Z = (172.4, ARM_TOP)  # ≥ 16.4 from the head-pitch axis: clears the servo-end corners (r 16.0) in pitch
TOP_T = 3.95  # upstream's top plate (the horn screws seat 3 mm up, in counterbores)
TOP_Z = (HEAD_YAW.a_coord(STS["drive_horn"][1]), HEAD_YAW.a_coord(STS["drive_horn"][1]) + TOP_T)  # 213.0 … 216.95
WALL_X = (-20.0, -17.0)
IDLER_BOSS = 0.1  # idler arm face on the idler horn (upstream), 0.15 off the stepped bottom cover (STS_LAYERS)
ARM_T = 4.0  # upstream's arms
WALL_Y = (-11.0, 11.2)


def pitch_to_yaw():
    """U-bracket: arm plates on both head-pitch horns, a bridge under the yaw servo, a back wall behind it and
    the top plate on the yaw servo's drive horn (the yaw servo and the head turn under it)."""
    p = new_part("OD-0510 BRACKET, HEAD PITCH TO YAW")
    xc, zc = HEAD_PITCH.O[0], HEAD_PITCH.O[2]
    r = 11.0  # upstream's arms: r 11 round the pitch axis, narrowing to ±10.2 at the bridge
    prof = [(xc - 10.2, ARM_TOP)] + [(xc + r * math.cos(math.radians(a)), zc + r * math.sin(math.radians(a)))
                                     for a in range(180, 361, 15)] + [(xc + 10.2, ARM_TOP)]
    ya = (HEAD_PITCH.a_coord(STS["drive_horn"][1]), HEAD_PITCH.a_coord(STS["drive_horn"][1]) + ARM_T)  # 19.15 … 23.15
    yi = (HEAD_PITCH.a_coord(STS["idler_horn"][0] - IDLER_BOSS) - ARM_T, HEAD_PITCH.a_coord(STS["idler_horn"][0] - IDLER_BOSS))
    for y0, y1 in (ya, yi):
        geom.prism(p, 1, prof, y0, y1)
    geom.cyl(p, HEAD_PITCH.O, 1, 9.5, yi[1] - 0.01, HEAD_PITCH.a_coord(STS["idler_horn"][0]))
    # bridge: full width over the arms, narrower behind (stays inside the yoke floor's Ø57 opening in yaw)
    # upstream's bridge runs full width back to the wall, its back corners rounded (r 5: 26.4 from the yaw axis)
    rc = 8.0  # back corners 27.1 from the yaw axis (inside the yoke floor's Ø57 opening)
    back = WALL_X[0]
    bridge = [(xc + 10.2, yi[0]), (xc + 10.2, ya[1])]
    for yc, a0 in ((ya[1] - rc, 90), (yi[0] + rc, 180)):
        bridge += [(back + rc + rc * math.cos(math.radians(a)), yc + rc * math.sin(math.radians(a)))
                   for a in range(a0, a0 + 91, 15)]
    geom.prism(p, 2, bridge, *BRIDGE_Z)
    box(p, (WALL_X[0], WALL_Y[0], BRIDGE_Z[0]), (back + 0.01, WALL_Y[1], BRIDGE_Z[1]))
    box(p, (WALL_X[0], WALL_Y[0], BRIDGE_Z[0]), (WALL_X[1], WALL_Y[1], TOP_Z[1]))
    # upstream's inside chamfers, where the yaw servo's stepped case ends (STS_LAYERS) leave the room in yaw
    for pts in (((WALL_X[1] - 0.01, ARM_TOP - 0.01), (-13.5, ARM_TOP - 0.01), (WALL_X[1] - 0.01, 179.2)),
                ((WALL_X[1] - 0.01, 209.5), (-13.5, TOP_Z[0] + 0.01), (WALL_X[1] - 0.01, TOP_Z[0] + 0.01))):
        geom.prism(p, 1, list(pts), WALL_Y[0], WALL_Y[1])
    box(p, (WALL_X[0], WALL_Y[0], TOP_Z[0]), (HEAD_YAW.O[0], WALL_Y[1], TOP_Z[1]))
    geom.cyl(p, HEAD_YAW.O, 2, 11.0, TOP_Z[0], TOP_Z[1])  # upstream's top plate: r 11 round the yaw axis
    horn_holes(p, HEAD_PITCH, STS["drive_horn"][1], STS["drive_horn"][1] + ARM_T + 0.1)
    a_out = STS["idler_horn"][0] - IDLER_BOSS - ARM_T
    horn_holes(p, HEAD_PITCH, a_out - 0.1, STS["idler_horn"][0] + 0.1, cbore_from=a_out + 2.0)  # heads 2 mm in
    horn_holes(p, HEAD_YAW, STS["drive_horn"][1], STS["drive_horn"][1] + TOP_T + 0.1, cbore_from=STS["drive_horn"][1] + PLATE)
    # the yaw servo's bottom boss (l 22 … 28, w ±3 under the case) sweeps an annulus over the bridge in yaw
    for a0 in (0, 180):  # two half-annuli
        ring = [(HEAD_YAW.O[0] + rr * math.cos(math.radians(a)), HEAD_YAW.O[1] + rr * math.sin(math.radians(a)))
                for rr, angs in ((28.6, range(a0, a0 + 181, 6)), (21.6, range(a0 + 180, a0 - 1, -6))) for a in angs]
        geom.prism(p, 2, ring, HEAD_YAW.at(-STS["height"])[2] - CL, ARM_TOP + 0.1, cut=True)
    # the bridge clears the head-pitch servo's near end and horns
    printed(p.name.value, PLA15, orientation="back wall (−x face) down", supports=True)
    return p


def pitch_to_yaw_fasteners():
    out = _horn_screws(HEAD_PITCH, STS["drive_horn"][1] + ARM_T, 8, "HEAD PITCH, DRIVE")
    out += _horn_screws(HEAD_PITCH, STS["idler_horn"][0] - IDLER_BOSS - ARM_T + 2.0, 5, "HEAD PITCH, IDLER", idler=True)
    out += _horn_screws(HEAD_YAW, STS["drive_horn"][1] + PLATE, 6, "HEAD YAW")
    return out


def neck_purchased():
    return [buy.sts3215(HEAD_PITCH, "HEAD PITCH"), buy.horn(NECK, "NECK PITCH"), buy.horn(NECK, "NECK PITCH", idler=True)]


def pitch_to_yaw_purchased():
    return [buy.horn(HEAD_PITCH, "HEAD PITCH"), buy.horn(HEAD_PITCH, "HEAD PITCH", idler=True), buy.horn(HEAD_YAW, "HEAD YAW")]

