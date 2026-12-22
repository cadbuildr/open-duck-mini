"""How close is the duck to upstream Open Duck Mini v2? Volume IoU, surface distances and volume ratio per printed part,
and the whole robot at the zero pose.

    uv run python scripts/review/compare_upstream.py out/meshes.json [--report 08_reports/upstream_iou.md]

Upstream files (apirrone/Open_Duck_Mini, commit ``params.UPSTREAM``, Apache-2.0) are downloaded to
``build/upstream/<commit>/`` and never committed: ``print/<name>.stl`` (what upstream prints) and the robot description's
``<name>.stl`` (the URDF visuals; ``00_admin/upstream_reference.json`` has their zero-pose world transforms).

Per printed part (one instance per part number; left side for mirrored pairs):

1. The URDF visual is placed at its zero-pose world transform: the URDF frame is the duck's frame (``params``).
2. Upstream's print STL is registered onto that placed visual (ICP from the 24 principal-axis frames, best by IoU) (they are the same Onshape part, printed orientation), so
   the reference is upstream's printed geometry in the robot frame. ``print≡urdf`` reports the IoU of that fit.
3. IoU at the URDF pose (``in place``), then after best rigid alignment (``aligned``): ICP on sampled points from the
   URDF pose and the 24 principal-axis frames; the five lowest-rms fits ranked by 1 mm IoU, the best kept.
4. Hausdorff and mean symmetric surface distance (mm, after alignment) and the volume ratio ours / upstream.

Volumes are 0.5 mm voxels (exact manifold booleans on three parts as a spot-check). Whole robot: union of every
mesh we build against the union of every URDF visual at the zero pose, 2 mm voxels, no alignment; also printed
parts only.

Each part runs in its own process, time-boxed, and checkpoints to ``build/iou/<pn>.json`` (a rerun skips done parts).
``evaluator()`` wraps this as a review check (``scripts/cad/review.py``): a part under ``IOU_MIN`` is a warning unless
``EXPLAINED`` names the decision that makes it differ.
"""

from __future__ import annotations

import argparse
import json
import urllib.request
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]
REF = json.loads((ROOT / "00_admin" / "upstream_reference.json").read_text())
COMMIT_FULL = "b23317a485b3cec7d8417f352478778b3475173c"
COMMIT = REF["source"]["commit"]
RAW = f"https://raw.githubusercontent.com/apirrone/Open_Duck_Mini/{COMMIT_FULL}"
URDF_DIR = "mini_bdx/robots/open_duck_mini_v2"
CACHE = ROOT / "build" / "upstream" / COMMIT
IOU_MIN = 0.8

# part number → (upstream print/ STL, URDF visual mesh). None: upstream does not print it (the URDF visual is the
# reference). Leg plates: upstream's knee_to_ankle_left_sheet is the drive (outer, servo) side, _right_sheet the idler.
MAP: dict[str, tuple[str | None, str]] = {
    "OD-0101": ("trunk_bottom", "trunk_bottom"),
    "OD-0102": ("trunk_top", "trunk_top"),
    "OD-0111": ("body_middle_bottom", "body_middle_bottom"),
    "OD-0112": ("body_middle_top", "body_middle_top"),
    "OD-0113": ("body_front", "body_front"),
    "OD-0114": ("body_back", "body_back"),
    "OD-0801": ("battery_pack_lid", "battery_pack_lid"),
    "OD-0401": ("roll_motor_top", "roll_motor_top"),
    "OD-0402": ("roll_motor_bottom", "roll_motor_bottom"),
    "OD-0211": ("left_roll_to_pitch", "left_roll_to_pitch"),
    "OD-0311": ("right_roll_to_pitch", "right_roll_to_pitch"),
    "OD-0216": ("left_cache", "left_cache"),
    "OD-0316": ("right_cache", "right_cache"),
    "OD-0414": ("knee_to_ankle_left_sheet", "left_knee_to_ankle_left_sheet"),
    "OD-0410": ("knee_to_ankle_left_sheet", "left_knee_to_ankle_left_sheet"),
    "OD-0411": ("knee_to_ankle_right_sheet", "left_knee_to_ankle_right_sheet"),
    "OD-0415": ("knee_to_ankle_right_sheet", "left_knee_to_ankle_right_sheet"),
    "OD-0412": ("leg_spacer", "leg_spacer"),
    "OD-0413": ("leg_spacer", "leg_spacer"),
    "OD-0420": ("foot_top", "foot_top"),
    "OD-0421": ("foot_side", "foot_side"),
    "OD-0422": ("foot_bottom_pla", "foot_bottom_pla"),
    "OD-0423": ("foot_bottom_tpu", "foot_bottom_tpu"),
    "OD-0501": ("neck_left_sheet", "neck_left_sheet"),
    "OD-0502": ("neck_right_sheet", "neck_right_sheet"),
    "OD-0510": ("head_pitch_to_yaw", "head_pitch_to_yaw"),
    "OD-0610": ("head_yaw_to_roll", "head_yaw_to_roll"),
    "OD-0601": ("head", "head"),
    "OD-0602": ("head_roll_mount", "head_roll_mount"),
    "OD-0621": ("left_antenna_holder", "left_antenna_holder"),
    "OD-0622": ("right_antenna_holder", "right_antenna_holder"),
    "OD-0631": (None, "antenna"),
    "OD-0632": (None, "antenna"),
}
# upstream printed parts with no part of ours, and why
UNMATCHED = {
    "head_bot_sheet": "the head's bottom sheet: our OD-0601 head shell is one closed print (see OD-0601)",
    "left_eye / right_eye": "eye bezels: our eyes are bought LED modules in printed sockets of the head shell",
    "speaker_stand / speaker_interface": "speaker mount: ours is printed into the head shell",
    "bulb / flash_light_module / flash_reflector_interface": "optional flashlight mod, not in the v2 robot",
}
# Why a part is under IOU_MIN, from the measured report (2026-12-12, 0.5 mm voxels). "decision": a logged decision
# (00_admin/decisions.md) or a documented departure in the design docstrings makes it differ; "gap": nothing logged, a
# fidelity gap. The parts were rebuilt from upstream's envelopes, servo sites and joints, not copied, and IoU is harsh on
# 3 mm walls: a plate 1 mm off scores ~0.5. Mean surface distance and volume ratio say how far the shapes really are.
WHY: dict[str, tuple[str, str]] = {
    "OD-0101": ("gap", "remodeled 2026-12-12 from upstream's sections (stadium base, solid core, tab, 6804 seats)"),
    "OD-0102": ("gap", "remodeled 2026-12-12 from upstream's sections (core, yaw bays, deck, neck walls)"),
    "OD-0111": ("gap", "remodeled 2026-12-12: upstream's octagon hull with its floor slab and front bosses; hip openings x −62 … 21.5 (upstream −55 … 15) for our hip-pitch bracket and thigh plates at hip yaw ±30°"),
    "OD-0113": ("gap", "remodeled 2026-12-12: upstream's solid front plate with stepped chamfers"),
    "OD-0114": ("decision", "decision 2026-12-09: the taper starts at x −125 (upstream −114) and the power switch is turned across the body (61% of the volume)"),
    "OD-0801": ("decision", "not upstream's battery_pack_lid: a full-section wall carrying the battery holder (decision 2026-12-09: holder floor screwed to the bulkhead standoffs)"),
    "OD-0401": ("decision", "decision 2026-12-09: cap top under the trunk floor at z 44.4 with a Ø22.5 boss up to the yaw horn"),
    "OD-0402": ("gap", "walls, base and ear as upstream; the columns up to the hip cap's tabs stay (cap screws now go down into inserts in them, so the walls are whole)"),
    "OD-0211": ("decision", "decision 2026-12-09: notched for the inner thigh plate and the roll swing (hips free over upstream's range); 86% of the volume, 1.3 mm mean distance"),
    "OD-0311": ("decision", "as OD-0211, mirrored"),
    "OD-0216": ("gap", "upstream's face, flare and rim, back rim included (decision 2026-12-20; knee −25 … +90°); the rim is cut where the hip-pitch bracket and servo swing through it and below z −62.5 forward of the back wall, which ends at z −92.5 as upstream's (shin)"),
    "OD-0316": ("gap", "as OD-0216, mirrored"),
    "OD-0414": ("gap", "upstream's 4 mm sheet on both thighs (left drive horn, right mirrored idler horn), relieved 0.35 where the mirrored bottom cover sweeps"),
    "OD-0410": ("gap", "upstream's 4 mm sheet, collar and band; it fills the lower servo's stepped top cover"),
    "OD-0411": ("gap", "upstream's 4 mm sheet, recessed round the upper servo's stepped bottom cover and filling the lower servo's"),
    "OD-0415": ("gap", "as OD-0411 on the thigh; also cut where the hip-pitch servo's stepped case sweeps over its ±range"),
    "OD-0412": ("gap", "upstream's bowtie spacer at upstream's height"),
    "OD-0413": ("gap", "upstream's bowtie spacer"),
    "OD-0420": ("gap", "remodeled 2026-12-12 from upstream's end profile, skirt and lips"),
    "OD-0421": ("gap", "remodeled 2026-12-12 from upstream's end profile, skirt and lips"),
    "OD-0422": ("gap", "upstream's stepped sole"),
    "OD-0423": ("gap", "upstream's frustum pad"),
    "OD-0501": ("gap", "upstream's 4 mm neck sheet and inner block; the block's bottom follows a 16.3 mm arc about the neck axis (neck servo sweep) where upstream's is flat at z 101.9"),
    "OD-0502": ("gap", "as OD-0501, recessed round the neck servo's stepped bottom cover"),
    "OD-0510": ("gap", "upstream's bracket: 4 mm arms, bridge to z 175.9 under the yaw servo's stepped bottom cover with a groove for its boss's sweep, inside chamfers at the case's stepped ends"),
    "OD-0610": ("gap", "upstream's yoke: 6 mm floor annulus, 5 mm front plate, arched back block"),
    "OD-0601": ("decision", "head shell and bottom sheet are one print (head.py: the floor carries the roll bearing seat) and the shell is lofted and closed (decision 2026-12-09); compared with head.stl alone (which fits its URDF visual at 0.91); 84% of the volume, 3.2 mm mean distance"),
    "OD-0602": ("gap", "upstream's block on four lugs and its pocket round the roll servo's stepped case ends"),
    "OD-0621": ("gap", "upstream's antenna tray on the SG90 spline"),
    "OD-0622": ("gap", "as OD-0621, mirrored"),
    "OD-0631": ("gap", "upstream's Ø1.8 antenna wire and tip bead, in place"),
    "OD-0632": ("gap", "as OD-0631, mirrored"),
}
EXPLAINED = {pn: why for pn, (kind, why) in WHY.items() if kind == "decision"}


def fetch(rel: str) -> Path:
    out = CACHE / rel
    if not out.exists():
        out.parent.mkdir(parents=True, exist_ok=True)
        with urllib.request.urlopen(f"{RAW}/{rel}", timeout=60) as r:
            out.write_bytes(r.read())
    return out


def load_stl(rel: str) -> trimesh.Trimesh:
    m = trimesh.load(fetch(rel), force="mesh")
    if m.extents.max() < 2.0:  # the robot description is in metres
        m.apply_scale(1000.0)
    return m


# ------------------------------------------------------------------------------------------------------- geometry
PITCH = 0.5  # per-part voxel size, mm
ROBOT_PITCH = 2.0  # whole-robot voxel size, mm
TIMEOUT_S = 120  # per part; a part that runs over is recorded as a timeout finding
SAMPLES = 3000  # surface points per mesh for alignment
SELECT_PITCH = 1.0  # coarse voxels to rank candidate alignments
EXACT_CHECK = ("OD-0112", "OD-0414", "OD-0510")  # spot-check the voxel IoU against exact manifold booleans
IOU_DIR = ROOT / "build" / "iou"  # one checkpoint per part: <pn>.json, robot.json


def _manifold(m: trimesh.Trimesh):
    import manifold3d as m3

    mesh = m3.Mesh(vert_properties=np.asarray(m.vertices, np.float32), tri_verts=np.asarray(m.faces, np.uint32))
    out = m3.Manifold(mesh)
    if out.status() != m3.Error.NoError or out.is_empty():
        return None
    return out


def occupancy(m: trimesh.Trimesh, pitch: float, lo: np.ndarray, shape: tuple[int, ...]) -> np.ndarray:
    """Voxels of m whose centre is inside it, on the grid with corner lo. Cells the surface crosses are found from
    dense surface samples and decided by their centre against the nearest sample's face normal; the rest by flood
    fill from the grid border (outside); a pocket it can't reach is inside if one of its cell centres is (point-in-mesh test). Works only inside m's own bbox, so memory
    stays at m's size. Surface cells are dilated by one so a missed sample can't open a leak; an open mesh still leaks\n    and comes out as the cells next to its surface only."""
    from scipy import ndimage
    from scipy.spatial import cKDTree

    i0 = np.clip(np.floor((m.bounds[0] - lo) / pitch).astype(int) - 1, 0, None)
    i1 = np.minimum(np.ceil((m.bounds[1] - lo) / pitch).astype(int) + 2, shape)
    surf = np.zeros(tuple(i1 - i0), bool)
    n = int(min(4e6, max(2e4, m.area / (pitch / 3) ** 2)))
    pts, fid = trimesh.sample.sample_surface(m, n, seed=0)
    idx = np.floor((pts - lo) / pitch).astype(int) - i0
    ok = np.all((idx >= 0) & (idx < surf.shape), axis=1)
    surf[tuple(idx[ok].T)] = True
    surf = ndimage.binary_dilation(surf)  # random samples can miss a cell and let the fill leak; widened cells are
    lab, _ = ndimage.label(~surf)  # decided by their centre below, so the dilation adds no volume
    border = np.unique(np.concatenate([lab[0].ravel(), lab[-1].ravel(), lab[:, 0].ravel(), lab[:, -1].ravel(),
                                       lab[:, :, 0].ravel(), lab[:, :, -1].ravel()]))
    enclosed = np.setdiff1d(np.unique(lab), np.append(border, 0))
    if len(enclosed) and m.is_watertight:  # the dilation can close a slot narrower than a cell: an enclosed pocket
        first = ndimage.labeled_comprehension(np.arange(lab.size).reshape(lab.shape), lab, enclosed, np.min, np.int64, -1)
        probe = lo + (np.array(np.unravel_index(first, lab.shape)).T + i0 + 0.5) * pitch
        enclosed = enclosed[m.contains(probe)]  # is solid only if its first cell's centre is inside m
    inside = np.isin(lab, enclosed)
    cells = np.argwhere(surf)
    centres = lo + (cells + i0 + 0.5) * pitch
    _, k = cKDTree(pts).query(centres)
    inside[tuple(cells.T)] = np.einsum("ij,ij->i", centres - pts[k], m.face_normals[fid[k]]) < 0
    grid = np.zeros(shape, bool)
    grid[i0[0]:i1[0], i0[1]:i1[1], i0[2]:i1[2]] = inside
    return grid


@dataclass
class Vol:
    a: float
    b: float
    inter: float
    exact: bool

    @property
    def iou(self) -> float:
        u = self.a + self.b - self.inter
        return self.inter / u if u > 0 else 0.0


def volumes(a: trimesh.Trimesh, b: trimesh.Trimesh, pitch: float = PITCH) -> Vol:
    lo = np.minimum(a.bounds[0], b.bounds[0]) - 2 * pitch
    hi = np.maximum(a.bounds[1], b.bounds[1]) + 2 * pitch
    shape = tuple(np.ceil((hi - lo) / pitch).astype(int))
    ga, gb = occupancy(a, pitch, lo, shape), occupancy(b, pitch, lo, shape)
    c = pitch**3
    return Vol(ga.sum() * c, gb.sum() * c, (ga & gb).sum() * c, False)


def volumes_exact(a: trimesh.Trimesh, b: trimesh.Trimesh) -> Vol | None:
    ma, mb = _manifold(a), _manifold(b)
    if ma is None or mb is None:
        return None
    return Vol(ma.volume(), mb.volume(), (ma ^ mb).volume(), True)


def best_by_iou(moving: trimesh.Trimesh, ref: trimesh.Trimesh, transforms: list[np.ndarray],
                pitch: float = 1.0) -> np.ndarray:
    """The transform of `moving` with the highest IoU against `ref` on one coarse grid (ref filled once)."""
    boxes = [trimesh.transform_points(trimesh.bounds.corners(moving.bounds), t) for t in transforms]
    lo = np.min([b.min(0) for b in boxes] + [ref.bounds[0]], 0) - 2 * pitch
    hi = np.max([b.max(0) for b in boxes] + [ref.bounds[1]], 0) + 2 * pitch
    shape = tuple(np.ceil((hi - lo) / pitch).astype(int))
    gr = occupancy(ref, pitch, lo, shape)

    def iou(t):
        g = occupancy(moving.copy().apply_transform(t), pitch, lo, shape)
        return (g & gr).sum() / max((g | gr).sum(), 1)

    return max(transforms, key=iou)


def surface_distances(a: trimesh.Trimesh, b: trimesh.Trimesh, n: int = 20000, dense: int = 200000) -> tuple[float, float]:
    """(Hausdorff, mean symmetric surface distance), mm: n samples of each surface against dense samples of the other
    (KD-tree; error under the dense sample spacing, ~0.3 mm on the largest part)."""
    from scipy.spatial import cKDTree

    def one_way(x, y):
        px = trimesh.sample.sample_surface(x, n, seed=0)[0]
        py = trimesh.sample.sample_surface(y, dense, seed=1)[0]
        return cKDTree(py).query(px)[0]

    da, db = one_way(a, b), one_way(b, a)
    return float(max(da.max(), db.max())), float((da.mean() + db.mean()) / 2)


def _frames(m: trimesh.Trimesh) -> list[np.ndarray]:
    """The 24 right-handed principal-axis frames of m (4x4, rotation about the centroid)."""
    c = m.centroid
    _, vec = np.linalg.eigh(np.cov((m.vertices - c).T))
    out = []
    for perm in ([0, 1, 2], [1, 2, 0], [2, 0, 1], [1, 0, 2], [0, 2, 1], [2, 1, 0]):
        for s in ([1, 1, 1], [1, -1, -1], [-1, 1, -1], [-1, -1, 1], [-1, 1, 1], [1, -1, 1], [1, 1, -1], [-1, -1, -1]):
            r = vec[:, perm] * s
            if np.linalg.det(r) > 0:
                t = np.eye(4)
                t[:3, :3], t[:3, 3] = r, c
                out.append(t)
    return out


def pca_starts(moving: trimesh.Trimesh, fixed: trimesh.Trimesh) -> list[np.ndarray]:
    fm = _frames(moving)[0]
    return [f @ np.linalg.inv(fm) for f in _frames(fixed)]


def icp(moving: trimesh.Trimesh, fixed: trimesh.Trimesh, starts: list[np.ndarray], iters: int = 30,
        keep_best: int = 6) -> list[tuple[float, np.ndarray]]:
    """Point-to-plane ICP on SAMPLES surface points each (KD-tree, worst 10% of pairs dropped, steps damped to
    0.2 rad and a tenth of the part's size): 8 iterations from every start, then the keep_best lowest-rms ones run
    to `iters`. Returns (rms mm, transform) sorted best first; fits that drift off the part are dropped."""
    from scipy.spatial import cKDTree

    src = trimesh.sample.sample_surface(moving, SAMPLES, seed=2)[0]
    dst, face = trimesh.sample.sample_surface(fixed, SAMPLES * 3, seed=3)
    nrm = fixed.face_normals[face]
    tree = cKDTree(dst)
    size = float(max(fixed.extents.max(), moving.extents.max()))
    centre = fixed.bounds.mean(axis=0)

    def run(t, n):
        t = t.copy()
        for _ in range(n):
            p = src @ t[:3, :3].T + t[:3, 3]
            d, i = tree.query(p)
            keep = d <= np.percentile(d, 90)
            p, q, nn = p[keep], dst[i[keep]], nrm[i[keep]]
            x, *_ = np.linalg.lstsq(np.hstack([np.cross(p - centre, nn), nn]),
                                    np.einsum("ij,ij->i", q - p, nn), rcond=1e-6)
            ang = np.linalg.norm(x[:3])
            if ang > 0.2:
                x[:3] *= 0.2 / ang
                ang = 0.2
            mv = np.linalg.norm(x[3:])
            if mv > size / 10:
                x[3:] *= size / 10 / mv
            step = np.eye(4)
            if ang > 1e-12:  # rotation about the fixed part's centre, then the translation
                step = trimesh.transformations.rotation_matrix(ang, x[:3] / ang, centre)
            step[:3, 3] += x[3:]
            t = step @ t
            if ang < 1e-6 and mv < 1e-4:
                break
        d, _ = tree.query(src @ t[:3, :3].T + t[:3, 3])
        return float(np.sqrt(np.mean(d**2))), t

    coarse = sorted((run(t, 8) for t in starts), key=lambda x: x[0])[:keep_best]
    out = sorted((run(t, iters - 8) for _, t in coarse), key=lambda x: x[0])
    near = [(r, t) for r, t in out
            if np.linalg.norm(trimesh.transform_points([moving.bounds.mean(axis=0)], t)[0] - centre) < size]
    return near or [(0.0, np.eye(4))]


# ------------------------------------------------------------------------------------------------------- the duck
def ours(src: str) -> dict[str, trimesh.Trimesh]:
    """Our parts in the robot frame: the whole-robot dump (.json), or a zip / folder of world-space STLs named after
    the parts (Prototype export_meshes, format stl-zip; underscores read as spaces)."""
    import io
    import zipfile

    p = Path(src)
    if p.suffix == ".json":
        from cadbuildr.motion.meshes import load_mesh_dump

        return {n: trimesh.Trimesh(m.vertices, m.triangles, process=True) for n, m in load_mesh_dump(src).items()}
    if p.suffix == ".zip":
        with zipfile.ZipFile(p) as z:
            files = {Path(n).stem: z.read(n) for n in z.namelist() if n.lower().endswith(".stl")}
    else:
        files = {f.stem: f.read_bytes() for f in sorted(p.glob("*.stl"))}
    return {n.replace("_", " "): trimesh.load(io.BytesIO(b), file_type="stl", process=True) for n, b in files.items()}


def visual(mesh: str, near: np.ndarray) -> tuple[trimesh.Trimesh, dict]:
    """The URDF visual instance of `mesh` whose bbox centre is nearest `near`, placed at its zero-pose transform."""
    cands = [v for v in REF["visuals"] if v["mesh"] == f"{mesh}.stl"]
    v = min(cands, key=lambda v: np.linalg.norm(np.mean(v["bbox_mm"], axis=0) - near))
    m = load_stl(f"{URDF_DIR}/{mesh}.stl")
    m.apply_transform(np.array(v["world_tf"]))
    return m, v


def pick(mine: dict[str, trimesh.Trimesh], pn: str) -> tuple[str, trimesh.Trimesh]:
    names = sorted(n for n in mine if n.split(" ", 1)[0] == pn)
    if not names:
        raise KeyError(pn)
    left = [n for n in names if "LEFT" in n]
    n = (left or names)[0]
    return n, mine[n]


def upstream_ref(pn: str, a: trimesh.Trimesh) -> tuple[trimesh.Trimesh, float | None]:
    """Upstream's part in the robot frame: its print STL registered onto its URDF visual (placed nearest our part),
    or the visual itself. Cached under build/iou/ref/ (upstream does not move), with the print↔URDF IoU."""
    print_stl, urdf = MAP[pn]
    stl, meta = IOU_DIR / "ref" / f"{pn}.stl", IOU_DIR / "ref" / f"{pn}.json"
    if stl.exists() and meta.exists():
        return trimesh.load(stl, process=True), json.loads(meta.read_text())["print_vs_urdf"]
    ref, _ = visual(urdf, a.bounds.mean(axis=0))
    fit = None
    if print_stl:  # upstream's print STL onto its own URDF visual; the two can differ (head.stl), so pick by IoU
        p = load_stl(f"print/{print_stl}.stl")
        t = best_by_iou(p, ref, [tc for _, tc in icp(p, ref, pca_starts(p, ref))], SELECT_PITCH)
        fit = volumes(p.copy().apply_transform(t), ref).iou
        ref = p.apply_transform(t)
    stl.parent.mkdir(parents=True, exist_ok=True)
    ref.export(stl)
    meta.write_text(json.dumps({"print_vs_urdf": fit}))
    return ref, fit


def compare_part(pn: str, mine: dict[str, trimesh.Trimesh]) -> dict:
    import time

    clock, t0 = {}, time.time()

    def lap(k):
        nonlocal t0
        clock[k] = round(time.time() - t0, 1)
        t0 = time.time()

    name, a = pick(mine, pn)
    print_stl, urdf = MAP[pn]
    lap("load")
    ref, fit = upstream_ref(pn, a)
    lap("print_to_urdf")
    placed = volumes(a, ref)
    lap("iou_in_place")
    # five lowest-rms ICP fits (URDF pose included as a start), ranked by IoU on a coarse grid; the best one and the
    # URDF pose get the full-resolution IoU
    cands = [tc for _, tc in icp(a, ref, [np.eye(4)] + pca_starts(a, ref))[:5]]
    tc = best_by_iou(a, ref, cands, SELECT_PITCH)
    v = volumes(a.copy().apply_transform(tc), ref)
    t, best = (tc, v) if v.iou > placed.iou else (np.eye(4), placed)
    lap("align")
    moved = a.copy().apply_transform(t)
    haus, mean = surface_distances(moved, ref)
    lap("distances")
    row = dict(
        part_number=pn, name=name, upstream=f"print/{print_stl}.stl" if print_stl else f"{urdf}.stl (URDF visual)",
        print_vs_urdf=round(fit, 3) if fit is not None else None,
        iou_in_place=round(placed.iou, 3), iou=round(best.iou, 3),
        shift_mm=round(float(np.linalg.norm(t[:3, 3] + t[:3, :3] @ a.centroid - a.centroid)), 1),
        rot_deg=round(float(np.degrees(np.arccos(np.clip((np.trace(t[:3, :3]) - 1) / 2, -1, 1)))), 1),
        hausdorff_mm=round(haus, 1), mean_dist_mm=round(mean, 2),
        vol_ours_cm3=round(best.a / 1000, 1), vol_upstream_cm3=round(best.b / 1000, 1),
        vol_ratio=round(best.a / best.b, 3) if best.b else None,
    )
    if pn in EXACT_CHECK:
        ex = volumes_exact(moved, ref)
        row["iou_exact"] = round(ex.iou, 3) if ex else None
        lap("exact_check")
    row["seconds"] = clock
    return row


def _one(pn: str, mine: dict, out: Path) -> None:
    try:
        row = compare_part(pn, mine)
    except KeyError:
        row = dict(part_number=pn, missing=True)
    except Exception as e:  # recorded, not raised: one bad part must not stop the run
        row = dict(part_number=pn, error=f"{type(e).__name__}: {e}")
    out.write_text(json.dumps(row, indent=1))


def run_parts(mine: dict, only: list[str] | None = None, force: bool = False) -> None:
    """Each part in a forked process, TIMEOUT_S each; results checkpointed to build/iou/<pn>.json, done ones skipped."""
    import multiprocessing as mp
    import time

    IOU_DIR.mkdir(parents=True, exist_ok=True)
    ctx = mp.get_context("fork")
    for pn in only or MAP:
        out = IOU_DIR / f"{pn}.json"
        if out.exists() and not force:
            continue
        t0 = time.time()
        proc = ctx.Process(target=_one, args=(pn, mine, out))
        proc.start()
        proc.join(TIMEOUT_S)
        if proc.is_alive():
            proc.terminate()
            proc.join()
            out.write_text(json.dumps(dict(part_number=pn, timeout=True, seconds=TIMEOUT_S)))
        elif not out.exists():
            out.write_text(json.dumps(dict(part_number=pn, error=f"worker exit code {proc.exitcode}")))
        row = json.loads(out.read_text())
        print(f"{pn} {time.time() - t0:5.1f}s", {k: row.get(k) for k in ("iou", "iou_exact", "seconds", "timeout", "error")}, flush=True)


def whole(mine: dict[str, trimesh.Trimesh], printed_only: bool, pitch: float = ROBOT_PITCH) -> dict:
    """Union of ours vs union of upstream URDF visuals at the zero pose, no alignment, on one voxel grid; each mesh
    is filled in its own bbox chunk and OR-ed in."""
    import time

    t0 = time.time()
    if printed_only:
        a_parts = [m for n, m in mine.items() if n.split(" ", 1)[0] in MAP]
        printed = {f"{u}.stl" for _, u in MAP.values()} | {"head_bot_sheet.stl", "holder.stl"}
        vis = [v for v in REF["visuals"] if v["mesh"] in printed]
    else:
        a_parts, vis = [m for m in mine.values() if len(m.faces)], REF["visuals"]
    b_parts = [load_stl(f"{URDF_DIR}/{v['mesh']}").apply_transform(np.array(v["world_tf"])) for v in vis]
    lo = np.min([m.bounds[0] for m in a_parts + b_parts], 0) - 2 * pitch
    hi = np.max([m.bounds[1] for m in a_parts + b_parts], 0) + 2 * pitch
    shape = tuple(np.ceil((hi - lo) / pitch).astype(int))
    ga, gb = np.zeros(shape, bool), np.zeros(shape, bool)
    for m in a_parts:
        ga |= occupancy(m, pitch, lo, shape)
    for m in b_parts:
        gb |= occupancy(m, pitch, lo, shape)
    c = pitch**3 / 1000
    return dict(printed_only=printed_only, parts_ours=len(a_parts), visuals_upstream=len(b_parts), pitch_mm=pitch,
                vol_ours_cm3=round(ga.sum() * c, 1), vol_upstream_cm3=round(gb.sum() * c, 1),
                iou=round((ga & gb).sum() / (ga | gb).sum(), 3), seconds=round(time.time() - t0, 1))


def collect() -> dict:
    parts = [json.loads((IOU_DIR / f"{pn}.json").read_text()) for pn in MAP if (IOU_DIR / f"{pn}.json").exists()]
    robot = IOU_DIR / "robot.json"
    return dict(commit=COMMIT, parts=parts, robot=json.loads(robot.read_text()) if robot.exists() else [])


# ------------------------------------------------------------------------------------------------------- outputs
def markdown(res: dict) -> str:
    rows = [r for r in res["parts"] if "iou" in r]
    bad = [r for r in res["parts"] if "iou" not in r]
    low = [r for r in rows if r["iou"] < IOU_MIN]
    ious = np.array([r["iou"] for r in rows]) if rows else np.array([np.nan])
    secs = [sum(r["seconds"].values()) for r in rows if isinstance(r.get("seconds"), dict)]
    out = [
        "# Fidelity to upstream Open Duck Mini v2",
        "",
        f"Generated by `scripts/review/compare_upstream.py` against apirrone/Open_Duck_Mini at `{res['commit']}` "
        "(Apache-2.0; files downloaded to `build/upstream/`, not committed). The duck's frame is upstream's URDF frame, "
        "so *in place* compares the parts where they sit in the robot; *aligned* is the best of the URDF pose and the "
        f"five lowest-rms ICP fits from the 24 principal-axis frames (ranked by 1 mm IoU). Volumes are {PITCH} mm voxels (exact manifold "
        f"booleans on {', '.join(EXACT_CHECK)} as a spot-check). Distances are after alignment; the volume ratio is "
        "ours / upstream. IoU is harsh on 3 mm walls: a plate 1 mm off scores about 0.5, so read it with the mean "
        "distance and the volume ratio.",
        "",
        f"## Whole robot, zero pose, URDF frame ({ROBOT_PITCH:g} mm voxels, no alignment)",
        "",
        "| Scope | IoU | Ours cm³ | Upstream cm³ |",
        "|---|---|---|---|",
        *[f"| {'printed parts' if w['printed_only'] else 'everything (printed, servos, boards, cells, horns)'} | "
          f"**{w['iou']:.3f}** | {w['vol_ours_cm3']} | {w['vol_upstream_cm3']} |" for w in res["robot"]],
        "",
        f"## Printed parts: {len(rows)} compared, median IoU {np.median(ious):.3f}, {len(low)} under {IOU_MIN}"
        + (f", {np.median(secs):.0f} s per part" if secs else ""),
        "",
        "| Part | Upstream | IoU in place | IoU aligned | Moved (mm / deg) | Hausdorff mm | Mean dist mm | Volume ratio |",
        "|---|---|---|---|---|---|---|---|",
        *[f"| {r['name']} | `{r['upstream']}` | {r['iou_in_place']:.3f} | "
          f"{'**' if r['iou'] < IOU_MIN else ''}{r['iou']:.3f}{'**' if r['iou'] < IOU_MIN else ''} | "
          f"{r['shift_mm']} / {r['rot_deg']} | {r['hausdorff_mm']} | {r['mean_dist_mm']} | {r['vol_ratio']} |"
          for r in rows],
        "",
    ]
    checks = [r for r in rows if "iou_exact" in r]
    if checks:
        out += ["Spot-check, voxel vs exact IoU: " + ", ".join(
            f"{r['part_number']} {r['iou']:.3f} / {r['iou_exact'] if r['iou_exact'] is not None else 'not a closed solid'}"
            for r in checks) + ".", ""]
    if low:
        nd = sum(WHY.get(r["part_number"], ("gap",))[0] == "decision" for r in low)
        out += [f"## Under {IOU_MIN}: {nd} from a logged decision, {len(low) - nd} fidelity gaps", "",
                "| Part | IoU | Mean dist mm | Volume ratio | Kind | Why |", "|---|---|---|---|---|---|"]
        out += [f"| {r['name']} | {r['iou']:.3f} | {r['mean_dist_mm']} | {r['vol_ratio']} | "
                f"{WHY.get(r['part_number'], ('gap', ''))[0]} | "
                f"{WHY.get(r['part_number'], ('gap', 'no reason recorded'))[1]} |" for r in low]
        out.append("")
    out += ["## Upstream printed parts with no part of ours", "", "| Upstream | Why |", "|---|---|"]
    out += [f"| `{k}` | {v} |" for k, v in UNMATCHED.items()]
    fits = [r for r in rows if r.get("print_vs_urdf") is not None and r["print_vs_urdf"] < 0.98]
    if fits:
        out += ["", "Upstream's print STL and URDF visual differ for: "
                + ", ".join(f"{r['upstream']} ({r['print_vs_urdf']:.3f})" for r in fits) + "."]
    if bad:
        out += ["", "Not compared: " + ", ".join(
            f"{r['part_number']} ({'no mesh' if r.get('missing') else 'timeout' if r.get('timeout') else r.get('error')})"
            for r in bad) + "."]
    return "\n".join(out) + "\n"


def evaluator():
    """Review check from the checkpoints in build/iou: a part under IOU_MIN is a warning unless a logged decision
    explains it (then info); a timeout, error or missing mesh is a warning."""
    from cadbuildr.motion.feedback import Finding, FnEvaluator

    def check(d):
        res = collect()
        if not res["parts"]:
            return [Finding("UPS-000", "info", (), "upstream comparison not run: scripts/review/compare_upstream.py")]
        out = []
        for r in res["parts"]:
            if "iou" not in r:
                what = "no mesh" if r.get("missing") else f"timed out ({TIMEOUT_S} s)" if r.get("timeout") else r.get("error")
                out.append(Finding("UPS-002", "warn", (r["part_number"],), f"upstream comparison: {what}"))
            elif r["iou"] < IOU_MIN:
                why = EXPLAINED.get(r["part_number"])
                out.append(Finding("UPS-001", "info" if why else "warn", (r["name"],),
                                   f"IoU {r['iou']:.3f} vs upstream {r['upstream']}" + (f": {why}" if why else ""),
                                   value=r["iou"], threshold=IOU_MIN))
        return out

    return FnEvaluator("upstream", check, ())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("meshes")
    ap.add_argument("--report", default=str(ROOT / "08_reports" / "upstream_iou.md"))
    ap.add_argument("--only", default="", help="comma list of part numbers (default: all in MAP)")
    ap.add_argument("--force", action="store_true", help="redo parts that already have a checkpoint")
    ap.add_argument("--no-robot", action="store_true", help="skip the whole-robot comparison")
    ap.add_argument("--report-only", action="store_true", help="re-render the report from the checkpoints")
    ap.add_argument("--dry", action="store_true", help="print the --only parts' rows; no checkpoint, no report")
    a = ap.parse_args()
    if a.dry:
        mine = ours(a.meshes)
        for pn in [p for p in a.only.split(",") if p]:
            r = compare_part(pn, mine)
            print(pn, {k: r.get(k) for k in ("iou_in_place", "iou", "shift_mm", "rot_deg", "hausdorff_mm", "mean_dist_mm",
                                             "vol_ours_cm3", "vol_upstream_cm3", "vol_ratio")}, flush=True)
        raise SystemExit
    if not a.report_only:
        mine = ours(a.meshes)
        run_parts(mine, [p for p in a.only.split(",") if p] or None, a.force)
        if not a.no_robot:
            robot = [whole(mine, True), whole(mine, False)]
            (IOU_DIR / "robot.json").write_text(json.dumps(robot, indent=1))
            print("robot", robot, flush=True)
    res = collect()
    Path(a.report).parent.mkdir(parents=True, exist_ok=True)
    Path(a.report).write_text(markdown(res))
    print("report →", a.report)
