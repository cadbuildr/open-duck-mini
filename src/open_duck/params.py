"""Every number of the duck in one place.

Frame: the upstream URDF world frame at the zero pose (legs straight), mm: +x forward, +y left, +z up,
origin on the hip-roll axes' height between the hips. Joint origins, axes and limits are taken from upstream
``mini_bdx/robots/open_duck_mini_v2/robot.urdf`` (Open_Duck_Mini branch v2, commit b23317a, Apache-2.0);
part envelopes and servo frames were measured on the upstream meshes (see ``00_admin/upstream_reference.json``).
Values marked *ours* are design choices of this edition (fits, walls, fastener stacks).
"""

from __future__ import annotations

import math

from cadbuildr.stdlib.bearings import DeepGrooveBearing as _DGB
from cadbuildr_vendor_feetech import dims as _FT
from dataclasses import dataclass

DEG = math.pi / 180
UPSTREAM = {"repo": "https://github.com/apirrone/Open_Duck_Mini", "branch": "v2",
            "commit": "b23317a485b3cec7d8417f352478778b3475173c", "onshape": "64074dfcfa379b37d8a47762"}

# ----------------------------------------------------------------------------------------------- joints
@dataclass(frozen=True)
class J:
    origin: tuple[float, float, float]
    axis: tuple[float, float, float]
    limits: tuple[float, float]  # rad


JOINTS = {  # upstream URDF, world frame at rest; limits are the upstream soft limits
    "left_hip_yaw": J((-19, 35, 45.941), (0, 0, 1), (-0.5236, 0.5236)),
    "left_hip_roll": J((0.05, 35, -0.074), (-1, 0, 0), (-0.4363, 0.4363)),
    "left_hip_pitch": J((-35.06, 109.15, -0.074), (0, -1, 0), (-1.2217, 0.5236)),
    "left_knee": J((-35.06, 109.05, -78.724), (0, -1, 0), (-1.5708, 1.5708)),
    "left_ankle": J((-35.06, 108.95, -157.374), (0, -1, 0), (-1.5708, 1.5708)),
    "right_hip_yaw": J((-19, -35, 45.941), (0, 0, 1), (-0.5236, 0.5236)),
    "right_hip_roll": J((0.05, -35, -0.074), (-1, 0, 0), (-0.4363, 0.4363)),
    "right_hip_pitch": J((-35.06, -109.15, -0.074), (0, 1, 0), (-0.5236, 1.2217)),
    "right_knee": J((-35.06, -72.15, -78.724), (0, -1, 0), (-1.5708, 1.5708)),
    "right_ankle": J((-35.06, -72.25, -157.374), (0, -1, 0), (-1.5708, 1.5708)),
    "neck_pitch": J((1, 19.15, 90.001), (0, -1, 0), (-0.3491, 1.1345)),
    "head_pitch": J((1, 19.15, 156.001), (0, -1, 0), (-0.7854, 0.7854)),
    "head_yaw": J((1, 0.1, 213.001), (0, 0, 1), (-2.7925, 2.7925)),
    "head_roll": J((41.95, 0.1, 193.851), (-1, 0, 0), (-0.5236, 0.5236)),
    "left_antenna": J((-74.485, 60.763, 194.555), (0.26308, -0.93541, -0.23621), (-1.5708, 1.5708)),
    "right_antenna": J((-74.485, -60.563, 194.555), (0.26308, 0.93541, -0.23621), (-1.5708, 1.5708)),
}
# Upstream's URDF soft limits go past what the parts allow on six joints (single-joint sweep over the meshed robot,
# 2.5° steps, first contact): knee −27.5 going back (the shin's plates and spacer on the thigh cover's back rim,
# kept as upstream's), ankle +52.5 / −70 (shin plates on the foot), neck pitch +30 (head shell on the body's
# back, power switch), head pitch +37.5 (head shell on the body top), head yaw ±112.5 (yaw servo on the pitch-to-yaw
# bracket). The robot's soft limits are those reach angles less 2.5°; upstream's values are kept here.
UPSTREAM_LIMITS = {k: j.limits for k, j in JOINTS.items()}
REACH_DEG = {"left_knee": (-25.0, 90.0), "right_knee": (-25.0, 90.0),
             "left_ankle": (-67.5, 50.0), "right_ankle": (-67.5, 50.0), "neck_pitch": (-20.0, 27.5),
             "head_pitch": (-45.0, 35.0), "head_yaw": (-110.0, 110.0)}
JOINTS = {k: (J(j.origin, j.axis, tuple(math.radians(v) for v in REACH_DEG[k])) if k in REACH_DEG else j)
          for k, j in JOINTS.items()}
# Right-leg segments (thigh, shin, foot) are the left ones translated by this (upstream does not mirror them:
# every knee/ankle servo has its drive horn on +y). The hip brackets and the thigh cover are mirrored.
RIGHT_LEG_DY = -181.2
# The right hip-pitch servo sits 0.25 mm further in than the URDF's mirror (axial: no kinematic effect) so its
# horn faces land where the translated thigh plates expect the left servo's opposite horn faces (drive horn
# 1.95 proud of the case, idler horn 0.8 recessed): left drive face 109.15 → −72.05 = right idler face.

# ----------------------------------------------------------------------------------------------- STS3215
# Feetech STS3215 (7.4 V, 19.5 kg·cm), measured on the upstream servo meshes. Servo frame: origin = output axis
# on the output-side (top) case face; A = output axis, pointing out of the drive side; L = along the case from the
# output end toward the far end; W = A × L.
STS = dict(
    length=45.22, width=24.72, height=35.7,  # along L, W, A
    out_from_end=10.11,  # output axis to the output-end face, along L
    drive_horn=(-3.1, 1.95),  # A-range of the drive horn (Ø20): proud of the top face by 1.95
    idler_horn=(-34.9, -31.8),  # A-range of the passive horn (Ø20) in its recess of the bottom face
    horn_d=20.0, horn_bc=14.0, horn_tap="M3",  # 4 × M3 tapped on Ø14 (Ø2.5 tap drill measured), Ø3.2 centre
    recess_d=21.5,  # bottom-face recess round the passive horn (ours: horn Ø20 + running clearance)
    # M2 mounting pilots (L, W) per face, from vendor-feetech (FEETECH's case CAD; its y is −W here). Index 0, 1: the
    # pair 8.35 off the output axis; 2, 3: the far pair (top 29.06, bottom 32.75). All at W ±10.25.
    mount_holes={"top": tuple((l, -w) for l, w in _FT.MOUNT_TOP), "bottom": tuple((l, -w) for l, w in _FT.MOUNT_BOTTOM)},
    mass_g=55.0, price_usd=14.0 * 1.08,
)


def mount_hole(face: str, k: int) -> tuple[float, float]:
    """(L, W) of STS3215 M2 mounting pilot ``k`` on ``face`` ("top" = drive / output side, "bottom" = idler side)."""
    return STS["mount_holes"][face][k]


def face_of(a: float) -> str:
    """The servo face nearest servo-frame A coordinate ``a``."""
    return "top" if a > -STS["height"] / 2 else "bottom"


# The case is not a full box: upstream's case meshes (wj-wk00-0122/0123/0124, the top / middle / bottom covers) step
# in at both faces. Layers (a0, a1, l0, l1, w_half) in the servo frame, bottom face (a = -35.7) up; measured by
# sectioning the three covers every 0.5 mm (2026-12-16). Brackets and sheets that hug the case (upstream's) sit in
# the steps: the far end's top cover is 2.85 lower than the output boss, the bottom cover's far end 3.85 shorter.
_H = 35.7
STS_STEP_L = 19.54  # where the top cover steps down, from the output axis
STS_LAYERS = (
    (-_H, -_H + 0.85, 22.0, 28.0, 3.0),  # a boss on the bottom face, toward the far end
    (-_H + 0.85, -_H + 2.35, -4.7, 28.0, 9.24),
    (-_H + 2.35, -_H + 2.85, -4.7, 28.0, 12.06),
    (-_H + 2.85, -_H + 3.85, -10.11, 28.0, 12.36),
    (-_H + 3.85, -2.85, -10.11, 35.11, 12.36),  # the full case
    (-2.85, -1.25, -10.11, 19.54, 12.36),
    (-1.25, 0.0, -10.11, 15.38, 7.0),  # the output boss on the top face
)


@dataclass(frozen=True)
class ServoSite:
    """One STS3215 in world coordinates (axis-aligned: A and L are ± unit axes)."""

    name: str  # joint it drives
    O: tuple[float, float, float]
    A: tuple[int, int, int]
    L: tuple[int, int, int]
    body: str  # link the case belongs to (upstream assignment); the horns ride on the other link

    @property
    def W(self) -> tuple[int, int, int]:
        a, l = self.A, self.L
        return (a[1] * l[2] - a[2] * l[1], a[2] * l[0] - a[0] * l[2], a[0] * l[1] - a[1] * l[0])

    def at(self, a: float = 0.0, l: float = 0.0, w: float = 0.0) -> tuple[float, float, float]:
        """World point from servo-frame coordinates."""
        return tuple(self.O[i] + a * self.A[i] + l * self.L[i] + w * self.W[i] for i in range(3))

    def box(self, a: tuple[float, float], l: tuple[float, float], w: tuple[float, float]):
        """World AABB (lo, hi) of a servo-frame box."""
        pts = [self.at(a_, l_, w_) for a_ in a for l_ in l for w_ in w]
        return tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3))

    def case_box(self, clear: float = 0.0, l: tuple[float, float] | None = None):
        e = STS["out_from_end"]
        l0, l1 = l if l is not None else (-e, STS["length"] - e)
        return self.box((-STS["height"] - clear, clear), (l0 - clear, l1 + clear),
                        (-STS["width"] / 2 - clear, STS["width"] / 2 + clear))

    def case_layers(self, clear: float = 0.0, a: tuple[float, float] | None = None):
        """World AABBs (lo, hi) of the stepped case (``STS_LAYERS``), each grown by ``clear`` every way (so the
        steps' faces keep it too); ``a`` clips them to a servo-frame A-range."""
        out = []
        for a0, a1, l0, l1, w in STS_LAYERS:
            a0, a1 = a0 - clear, a1 + clear
            if a is not None:
                a0, a1 = max(a0, a[0]), min(a1, a[1])
                if a1 <= a0:
                    continue
            out.append(self.box((a0, a1), (l0 - clear, l1 + clear), (-w - clear, w + clear)))
        return out

    def axis_index(self) -> int:
        return next(i for i in range(3) if self.A[i])

    def a_coord(self, a: float) -> float:
        """World coordinate along the output axis of servo-frame ``a``."""
        i = self.axis_index()
        return self.O[i] + a * self.A[i]


SERVOS = {  # measured: output point O, axis A (drive side), case direction L, owning link
    "left_hip_yaw": ServoSite("left_hip_yaw", (-19.0, 35.0, 47.891), (0, 0, -1), (-1, 0, 0), "trunk"),
    "right_hip_yaw": ServoSite("right_hip_yaw", (-19.0, -35.0, 47.891), (0, 0, -1), (-1, 0, 0), "trunk"),
    "left_hip_roll": ServoSite("left_hip_roll", (-1.9, 35.0, -0.074), (1, 0, 0), (0, 0, 1), "hip_l"),
    "right_hip_roll": ServoSite("right_hip_roll", (-1.9, -35.0, -0.074), (1, 0, 0), (0, 0, 1), "hip_r"),
    "left_hip_pitch": ServoSite("left_hip_pitch", (-35.06, 107.2, -0.074), (0, 1, 0), (1, 0, 0), "pelvis_l"),
    "right_hip_pitch": ServoSite("right_hip_pitch", (-35.06, -106.95, -0.074), (0, -1, 0), (1, 0, 0), "pelvis_r"),
    "left_knee": ServoSite("left_knee", (-35.06, 107.1, -78.724), (0, 1, 0), (0, 0, 1), "thigh_l"),
    "right_knee": ServoSite("right_knee", (-35.06, -74.1, -78.724), (0, 1, 0), (0, 0, 1), "thigh_r"),
    "left_ankle": ServoSite("left_ankle", (-35.06, 107.0, -157.374), (0, 1, 0), (0, 0, 1), "shin_l"),
    "right_ankle": ServoSite("right_ankle", (-35.06, -74.2, -157.374), (0, 1, 0), (0, 0, 1), "shin_r"),
    "neck_pitch": ServoSite("neck_pitch", (1.0, 17.2, 90.001), (0, 1, 0), (0, 0, -1), "trunk"),
    "head_pitch": ServoSite("head_pitch", (1.0, 17.2, 156.001), (0, 1, 0), (0, 0, -1), "neck"),
    "head_yaw": ServoSite("head_yaw", (1.0, 0.1, 211.051), (0, 0, 1), (1, 0, 0), "head_yoke"),
    "head_roll": ServoSite("head_roll", (43.9, 0.1, 193.851), (-1, 0, 0), (0, 0, 1), "head"),
}

# ----------------------------------------------------------------------------------------------- printing
FDM = dict(
    clear_running=0.3,  # per side, moving / purchased-part pockets (mechanical_design_review §3)
    clear_case=0.3,  # servo / board pockets
    wall=2.4,  # structural wall (6 perimeters at 0.4)
    plate=3.0,  # bracket plates (upstream sheets are 3 mm)
    m3_clear=3.4, m3_head_d=5.5, m3_head_h=3.0, m3_cbore=6.2,
    m2_clear=2.4, m2_self_tap=1.8,
    insert_m3=dict(hole=4.0, depth=5.7 + 1.0, wall=1.6),  # CNC Kitchen M3 x 5.7 standard insert
)

# ----------------------------------------------------------------------------------------------- body
# Body cross-section (y, z) — an octagon, constant along x from the back shell to the front plate (upstream).
BODY = dict(
    x_back=-154.0, x_battery=-114.0, x_front_in=36.0, x_front=46.0,
    z_bottom=-35.11, z_top=107.89, z_split=51.12, half_w=55.0,
    bottom_half_w=38.3, z_side_low=0.6, top_half_w=33.6, z_side_high=86.4,
    wall=3.0,
)
TRUNK = dict(  # inner frame holding the hip-yaw and neck servos (upstream trunk_bottom / trunk_top envelopes)
    bottom=((-38.0, -54.0, -23.88), (16.36, 54.0, 49.79)),
    top=((-109.11, -50.36, 44.79), (16.36, 50.36, 85.79)),
)
BEARING = dict(model="6804", **_DGB.TABLE["6804"])  # upstream roll_bearing: 20 x 32 x 7, sizes from stdlib (ISO 15)
HIP_BEARING_Z = (-20.38, -13.38)  # hip-yaw lower bearing seat in trunk_bottom (yaw axis)
HEAD_BEARING_X = (-47.1, -40.1)  # head-roll idler bearing seat in the head (roll axis)

# ----------------------------------------------------------------------------------------------- legs
LEG = dict(
    sheet_t=3.0,
    sheet_half_w=15.35,  # x half-width of the leg sheets round the servo (24.72/2 + 3)
    spacer_z=(-25.4, -15.4),  # thigh spacer, rest pose; shin spacer = thigh - 78.65
    segment=78.65,  # hip pitch → knee → ankle
)
FOOT = dict(
    x=(-74.65, 28.81), sole_z=(-188.2, -180.2), pad_z=(-196.2, -188.2), pad_t=8.0,
    y_left=(67.05, 113.95), upright_top=-142.7,
)
HEAD = dict(
    floor_z=(174.5, 177.5), top_z=233.9, front_x=101.0, back_x=-97.6,
    wall=2.4,
)

# The head is a convex box of flat faces: front, two front corners, two long sides, back, a sloped back and the crown.
# Each is (unit normal, distance from the origin) of upstream's head.stl (commit UPSTREAM) in the robot frame, y >= 0
# half; the other half is its mirror. The skins are these faces moved in by ``wall``.
HEAD_FACES = dict(
    front=((1.0, 0.0, 0.0), 100.95), corner=((0.0, 0.9397, 0.3420), 152.75), side=((-0.2631, 0.9354, 0.2362), 117.75),
    back=((-0.9864, 0.0, 0.1642), 126.6), slope=((-0.2169, 0.0, 0.9762), 228.1),
)
# plate on the head floor, at the edge of the opening: the neck sleeve's adhesive tie mount (12.7 square) sits on it
HEAD_TIE = dict(x=(-37.5, -22.5), y=(48.0, 51.2), top=198.0, cable=(-30.0, 40.6, 195.0))
HEAD_BEVEL = 1.0  # upstream's bevel round the floor and the crown


def head_outline(z: float, inset: float = 0.0, bevel: float = 0.0) -> list[tuple[float, float]]:
    """Half outline (y >= 0, front to back) of the head at height ``z``, its faces moved in by ``inset``, and the
    upright ones by ``bevel`` more (the sloped back runs straight into the crown, as upstream's does).
    Always the same three corners, so a ruled loft between two outlines has flat faces."""
    def line(name):
        (nx, ny, nz), d = HEAD_FACES[name]
        return nx, ny, d - inset - (0.0 if name == "slope" else bevel) - nz * z

    def meet(p, q):
        det = p[0] * q[1] - p[1] * q[0]
        return ((p[2] * q[1] - p[1] * q[2]) / det, (p[0] * q[2] - p[2] * q[0]) / det)

    rear = min((line("back"), line("slope")), key=lambda f: f[2] / -f[0])  # whichever wall comes first at this height
    return [meet(line("front"), line("corner")), meet(line("corner"), line("side")), meet(line("side"), rear)]


def head_knee(inset: float = 0.0) -> float:
    """Height where the back wall meets the sloped back."""
    (ax, _, az), a = HEAD_FACES["back"]
    (bx, _, bz), b = HEAD_FACES["slope"]
    return (ax * (b - inset) - bx * (a - inset)) / (ax * bz - bx * az)


# ----------------------------------------------------------------------------------------------- names
PN = "OD"
COLOR = dict(white="#f2efe9", grey="#9aa0a6", dark="#2b2d31", tpu="#3c3f44", accent="#f28c28")
SIDE = {"l": "LEFT", "r": "RIGHT"}
