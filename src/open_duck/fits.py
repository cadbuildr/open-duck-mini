"""Declared interfaces (``motion.checks.Fit``): where two parts are meant to touch or press, with their gap band.
Everything not declared here must keep the default running clearance."""

from __future__ import annotations

from cadbuildr.motion.checks import Fit

BEARING = "6804ZZ BEARING"


def _fits():
    out = []
    for side in ("LEFT", "RIGHT"):
        b = f"{BEARING}, HIP YAW, {side}"
        out += [Fit(b, "OD-0101 FRAME, TRUNK, LOWER", "press"), Fit(b, f"OD-0402 BRACKET, HIP, LOWER, {side} HIP", "press")]
    b = f"{BEARING}, HEAD ROLL"
    # the yoke's Ø19.9 pin turns with the inner race: a snug contact fit, not pressed (removable head)
    out += [Fit(b, "OD-0601 SHELL, HEAD", "press"), Fit(b, "OD-0610 BRACKET, HEAD YAW TO ROLL", "contact")]
    for S, n in (("LEFT", 1), ("RIGHT", 2)):  # antenna tray's hub pressed on the SG90's spline, the wire on its floor
        out.append(Fit(f"SG90 SERVO, ANTENNA, {S}", f"OD-062{n} HOLDER, ANTENNA, {S}", "press", gap=(-0.5, 0.0)))
        out.append(Fit(f"OD-062{n} HOLDER, ANTENNA, {S}", f"OD-063{n} ANTENNA, {S}", "contact"))
    # the cells rest in the wired holder's cradles (0.2 clear of the 0.6 divider); the holder's screw heads seat on
    # its mount anchors (the floor under them measures 0.1 lower)
    for k in (1, 2):
        out.append(Fit(f"INR18650-P30B CELL, BATTERY, {k}", "PRT-12900 HOLDER, BATTERY", "contact"))
        out.append(Fit(f"ISO4762-M3X6 SCREW, BATTERY HOLDER, {k}", "PRT-12900 HOLDER, BATTERY", "contact", gap=(0.0, 0.15)))
    # the lower trunk frame sits on the middle-bottom shell's floor (the body-floor screws clamp them)
    out.append(Fit("OD-0101 FRAME, TRUNK, LOWER", "OD-0111 SHELL, BODY, MIDDLE BOTTOM", "contact", gap=(0.0, 0.1)))
    return out


FITS = _fits()


def board_fits() -> list:
    """A bought board's soldered parts sit on (and their pins pass into) its bare PCB: declared per board from the
    sub-part names ``<PN>-PCB PCB, …`` / ``<PN>-<TAG> …`` (build first)."""
    from open_duck.sources import SOURCES

    out = []
    for pcb in [n for n in SOURCES if "-PCB PCB, " in n]:
        pn, mod = pcb.split("-PCB PCB, ")[0], pcb.split("-PCB PCB, ")[1]
        for n in SOURCES:
            if n != pcb and n.startswith(pn + "-") and n.endswith(", " + mod):
                out.append(Fit(pcb, n, "press", gap=(-2.0, 1.0)))  # library-internal: soldered, pins through the PCB
    return out


def _target(kind: str, fastener: str, other: str) -> bool:
    """What a fastener may legitimately land in: screws in horns, inserts, servo cases and printed bosses (self-
    tapping); inserts in printed parts. Anything else (a bearing, a board, another screw) stays an interference."""
    printed = other.startswith("OD-")
    if kind == "insert":
        return printed
    return printed or other.startswith(("FT-HORN-", "HSI-", "STS3215 SERVO", "SG90"))


def fastener_fits(mesh_dump: str, report: str | None = None) -> list:
    """Thread / press fits where a fastener lands in material, found from the meshes (rest pose).

    For every screw and insert registered by ``purchased.register`` (build the robot first): sample points on a
    cylinder just inside the screw's major radius along its shank (the insert's outer radius along its length) and
    test which other parts contain them (winding number). A screw in material is a ``thread`` fit (tapped horn,
    servo case, insert, self-tapping boss); an insert in its printed host is a press fit, band −0.35 … 0 (the hole
    is Ø4.0 for a Ø4.6 knurl: the plastic melts around it). Clearance holes leave no material on that cylinder, so
    a screw through a plate declares nothing there. ``report`` writes the derived list (CSV) for audit."""
    import json

    import igl
    import numpy as np

    from open_duck.purchased import FASTENERS

    d = json.load(open(mesh_dump))
    parts = {}
    for p in d["parts"]:
        v = np.array(p["vertices"], dtype=np.float64).reshape(-1, 3)
        T = np.array(p["tf"]).reshape(4, 4).T
        v = v @ T[:3, :3].T + T[:3, 3]
        parts[p["name"]] = (v, np.array(p["triangles"], dtype=np.int64).reshape(-1, 3), T[:3, 3], v.min(0), v.max(0))
    out, rows = [], []
    for name, (kind, seat, dr, length, r, pos0) in FASTENERS.items():
        if name not in parts:
            continue
        delta = parts[name][2] - np.array(pos0)
        s, a = np.array(seat) + delta, np.array(dr) / np.linalg.norm(dr)
        u = np.cross(a, (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0))
        u /= np.linalg.norm(u)
        w = np.cross(a, u)
        if kind == "screw":
            ts, rr = np.arange(1.0, length - 0.2, 0.5), r - 0.08  # just outside a pilot hole (M2 Ø1.8, M2.5 Ø2.2)
        else:  # insert: seat on the face, ``dr`` into the plastic
            ts, rr = np.arange(0.4, length - 0.3, 0.5), r - 0.1
        ang = np.linspace(0, 2 * np.pi, 8, endpoint=False)
        P = np.array([s + t * a + rr * (np.cos(g) * u + np.sin(g) * w) for t in ts for g in ang])
        lo, hi = P.min(0), P.max(0)
        for other, (v, f, _, blo, bhi) in parts.items():
            if other == name or np.any(bhi < lo) or np.any(blo > hi) or not _target(kind, name, other):
                continue
            n = int((igl.fast_winding_number(v, f, P) > 0.5).sum())
            if n == 0:
                continue
            if kind == "screw" and other.startswith("STS3215 SERVO") and " SCREW, CASE" not in name:
                out.append(Fit(name, other, "press", gap=(-6.0, 0.05)))  # horn screw tip in the library's boss (L1)
            elif kind == "screw":
                out.append(Fit(name, other, "thread"))
            else:
                out.append(Fit(name, other, "press", gap=(-0.35, 0.0)))
            rows.append((name, other, out[-1].kind, n, len(P)))
    if report:
        with open(report, "w") as fh:
            fh.write("fastener,part,kind,points_in,points\n")
            fh.writelines(f'"{a}","{b}",{k},{n},{m}\n' for a, b, k, n, m in rows)
    return out


# Printed parts that hold an STS3215's case in a pocket (FDM["clear_case"] 0.3 a side): a slip fit, the case
# screws do the clamping.
CASE_HOSTS = {
    "HIP YAW, {S}": ["OD-0102 FRAME, TRUNK, UPPER"],
    "NECK PITCH": ["OD-0102 FRAME, TRUNK, UPPER"],
    "HIP PITCH, {S}": ["OD-0{p}11 BRACKET, HIP PITCH, {S}"],
    "KNEE, {S}": ["OD-0414 PLATE, THIGH, DRIVE SIDE, {S} THIGH", "OD-0415 PLATE, THIGH, IDLER SIDE, {S} THIGH"],
    "ANKLE, {S}": ["OD-0410 PLATE, LEG, DRIVE SIDE, {S} SHIN", "OD-0411 PLATE, LEG, IDLER SIDE, {S} SHIN"],
    "HEAD PITCH": ["OD-0501 PLATE, NECK, DRIVE SIDE", "OD-0502 PLATE, NECK, IDLER SIDE"],
    "HEAD ROLL": ["OD-0602 BRACKET, HEAD ROLL"],
}


def servo_case_fits() -> list:
    out = []
    for servo, hosts in CASE_HOSTS.items():
        for S, p in (("LEFT", 2), ("RIGHT", 3)) if "{S}" in servo else ((None, None),):
            for h in hosts:
                out.append(Fit(f"STS3215 SERVO, {servo.format(S=S)}", h.format(S=S, p=p), "sliding", gap=(0.1, 0.5)))
    return out


def servo_horn_fits() -> list:
    """Each Feetech horn seated on its STS3215 (build the robot first): the drive horn's spline bore on the output
    spline, the idler horn on the idler boss (measured case)."""
    from open_duck.sources import SOURCES

    out = []
    for n in SOURCES:
        for kind in ("DRIVE", "IDLER"):
            tag = f"FT-HORN-{kind} HORN, {kind}, "
            if n.startswith(tag) and f"STS3215 SERVO, {n[len(tag):]}" in SOURCES:
                out.append(Fit(f"STS3215 SERVO, {n[len(tag):]}", n, "press", gap=(-0.5, 0.05)))
    return out
