"""Shared modeling helpers: part creation, frame placement and the recurring printed features
(servo pockets, horn plates, M3 heat-set bosses). Everything is in rest-pose world coordinates (mm)."""

from __future__ import annotations

import math
from typing import Sequence

from cadbuildr.foundation import Part
from cadbuildr.motion import geom, place

from open_duck.params import COLOR, FDM, STS, ServoSite

Vec = tuple[float, float, float]


def new_part(name: str, color: str = COLOR["white"]) -> Part:
    p = Part()
    p.name.value = name
    p.paint(color, 0.0)
    return p


# ------------------------------------------------------------------------------------------- placement
def quat_from_axes(x: Sequence[float], y: Sequence[float], z: Sequence[float]) -> tuple[float, float, float, float]:
    """Quaternion [w, x, y, z] of the rotation whose columns are the images of the local x, y, z axes."""
    m00, m10, m20 = x
    m01, m11, m21 = y
    m02, m12, m22 = z
    tr = m00 + m11 + m22
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        q = (0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s)
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        q = ((m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s)
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        q = ((m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s)
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2
        q = ((m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s)
    n = math.sqrt(sum(c * c for c in q))
    return tuple(c / n for c in q)  # type: ignore[return-value]


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def place_local(part: Part, origin: Vec, x: Vec, z: Vec, local_origin: Vec = (0.0, 0.0, 0.0)) -> Part:
    """Place ``part`` so its local axes x, z map to world ``x``, ``z`` and its local point ``local_origin``
    lands on world ``origin``."""
    y = cross(z, x)
    q = quat_from_axes(x, y, z)
    lo = local_origin
    R = ((x[0], y[0], z[0]), (x[1], y[1], z[1]), (x[2], y[2], z[2]))
    off = tuple(sum(R[i][k] * lo[k] for k in range(3)) for i in range(3))
    return place(part, q, tuple(origin[i] - off[i] for i in range(3)))


def board_holes(board: Part, centre: tuple[float, float], x: Vec, z: Vec) -> tuple[tuple[float, float], ...]:
    """World (x, y) of a library board's ``mount_<n>`` anchors when the board is placed with ``place_local(board,
    (centre, …), x, z)``: the hole pattern comes from the board's library model, not a copy here."""
    y = cross(z, x)
    out = []
    for a in board.anchors:
        n = a.name.value
        if n.startswith("mount_") and n[6:].isdigit():
            lx, ly = a.frame.position[0], a.frame.position[1]
            out.append((round(centre[0] + lx * x[0] + ly * y[0], 4), round(centre[1] + lx * x[1] + ly * y[1], 4)))
    return tuple(sorted(out))


def neg(v):
    return tuple(-c for c in v)


# ------------------------------------------------------------------------------------------- features
def box(part: Part, lo: Vec, hi: Vec, cut: bool = False, r: float = 0.0) -> None:
    geom.box(part, lo, hi, cut=cut, r=r)


def bbox(lo_hi, grow: float = 0.0):
    lo, hi = lo_hi
    return tuple(c - grow for c in lo), tuple(c + grow for c in hi)


def servo_pocket(part: Part, sv: ServoSite, clear: float = FDM["clear_case"], l: tuple[float, float] | None = None,
                 a_extra: tuple[float, float] = (0.0, 0.0)) -> None:
    """Cut the STS3215 case envelope (+ clearance) out of ``part``; ``a_extra`` lengthens the pocket along the
    output axis (bottom, top) so the cut runs through a plate."""
    if l is None and a_extra == (0.0, 0.0):  # the stepped case: parts hug its steps as upstream's do
        for lo, hi in sv.case_layers(clear):
            geom.box(part, lo, hi, cut=True)
        return
    e = STS["out_from_end"]
    l0, l1 = l if l is not None else (-e, STS["length"] - e)
    lo, hi = sv.box((-STS["height"] - clear - a_extra[0], clear + a_extra[1]), (l0 - clear, l1 + clear),
                    (-STS["width"] / 2 - clear, STS["width"] / 2 + clear))
    geom.box(part, lo, hi, cut=True)


def servo_collar(part: Part, sv: ServoSite, l: tuple[float, float], wall: float = FDM["wall"],
                 a: tuple[float, float] | None = None) -> None:
    """A rectangular sleeve round the case over the servo-frame range ``l`` (solid; pocket it afterwards)."""
    c = FDM["clear_case"] + wall
    a0, a1 = a if a is not None else (-STS["height"] - c, c)
    lo, hi = sv.box((a0, a1), l, (-STS["width"] / 2 - c, STS["width"] / 2 + c))
    geom.box(part, lo, hi)


def horn_holes(part: Part, sv: ServoSite, a0: float, a1: float, cbore_from: float | None = None) -> None:
    """4 × M3 clearance on the horn bolt circle + the centre clearance, through servo-frame A-range [a0, a1];
    ``cbore_from``: counterbore the screw heads from that A coordinate outward (away from the servo)."""
    i = sv.axis_index()
    r = STS["horn_bc"] / 2
    w_dir = sv.W
    l_dir = sv.L
    for k in range(4):
        ang = k * math.pi / 2
        c = tuple(sv.O[j] + r * (math.cos(ang) * l_dir[j] + math.sin(ang) * w_dir[j]) for j in range(3))
        geom.cyl(part, c, i, FDM["m3_clear"] / 2, sv.a_coord(a0), sv.a_coord(a1), cut=True)
        if cbore_from is not None:
            far = a1 if abs(a1) > abs(a0) else a0
            geom.cyl(part, c, i, FDM["m3_cbore"] / 2, sv.a_coord(cbore_from), sv.a_coord(far + math.copysign(1, far)), cut=True)
    geom.cyl(part, sv.O, i, 7.0 / 2, sv.a_coord(a0), sv.a_coord(a1), cut=True)  # horn centre screw head + driver


def horn_disc(part: Part, sv: ServoSite, a0: float, a1: float, r: float = 11.5) -> None:
    """Solid disc on the output axis between servo-frame A coordinates a0..a1 (the horn plate boss)."""
    geom.cyl(part, sv.O, sv.axis_index(), r, sv.a_coord(a0), sv.a_coord(a1))


def insert_boss(part: Part, center: Vec, axis: int, face: float, into: float, boss_r: float | None = None) -> None:
    """M3 heat-set insert: an optional boss of radius ``boss_r`` from ``face`` to ``into`` and the insert hole
    (Ø4.0, depth insert + 1 mm) from the face inward."""
    ins = FDM["insert_m3"]
    if boss_r:
        geom.cyl(part, center, axis, boss_r, face, into)
    d = ins["depth"] * (1 if into > face else -1)
    geom.cyl(part, center, axis, ins["hole"] / 2, face, face + d, cut=True)


def m3_through(part: Part, center: Vec, axis: int, a0: float, a1: float, head_from: float | None = None,
               head_to: float | None = None) -> None:
    geom.cyl(part, center, axis, FDM["m3_clear"] / 2, a0, a1, cut=True)
    if head_from is not None and head_to is not None:
        geom.cyl(part, center, axis, FDM["m3_cbore"] / 2, head_from, head_to, cut=True)
