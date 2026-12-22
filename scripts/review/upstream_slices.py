"""Section plots of our parts over upstream's, in the robot frame, to see where a part departs from upstream.

For each part number: upstream's part (compare_upstream.upstream_ref: its print STL registered onto its URDF visual,
cached in build/iou/ref/) filled red, ours outlined blue, sliced at five levels along x, y and z through the union of
both bounding boxes. Also prints both bounding boxes and volumes.

    python scripts/review/upstream_slices.py MESHES PN [PN ...] [--out build/slices] [--levels z=-20,-10,0]

MESHES is the whole-robot dump (out/meshes.json) or a folder / zip of world-space STLs named after the
parts (Prototype export_meshes, format stl-zip). Writes build/slices/<PN>.png.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.insert(0, str(Path(__file__).parent))
import compare_upstream as cu  # noqa: E402

AX = "xyz"


def section(m: trimesh.Trimesh, axis: int, at: float) -> list[np.ndarray]:
    n = np.zeros(3)
    n[axis] = 1.0
    o = np.zeros(3)
    o[axis] = at
    s = m.section(plane_normal=n, plane_origin=o)
    if s is None:
        return []
    keep = [k for k in range(3) if k != axis]
    return [d[:, keep] for d in s.discrete]


def plot(pn: str, a: trimesh.Trimesh, ref: trimesh.Trimesh, out: Path, levels: dict[int, list[float]]) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon

    lo = np.minimum(a.bounds[0], ref.bounds[0])
    hi = np.maximum(a.bounds[1], ref.bounds[1])
    cols = max(len(v) for v in levels.values())
    fig, axs = plt.subplots(3, cols, figsize=(4 * cols, 12), squeeze=False)
    for r, axis in enumerate(range(3)):
        keep = [k for k in range(3) if k != axis]
        for c in range(cols):
            ax = axs[r][c]
            if c >= len(levels[axis]):
                ax.axis("off")
                continue
            at = levels[axis][c]
            for d in section(ref, axis, at):
                ax.add_patch(Polygon(d, closed=True, fc=(1, 0.3, 0.3, 0.35), ec="r", lw=0.6))
            for d in section(a, axis, at):
                ax.plot(d[:, 0], d[:, 1], "b-", lw=0.8)
            ax.set_xlim(lo[keep[0]] - 2, hi[keep[0]] + 2)
            ax.set_ylim(lo[keep[1]] - 2, hi[keep[1]] + 2)
            ax.set_aspect("equal")
            ax.grid(True, lw=0.3)
            ax.set_title(f"{AX[axis]} = {at:.1f}", fontsize=9)
            ax.set_xlabel(AX[keep[0]], fontsize=8)
            ax.set_ylabel(AX[keep[1]], fontsize=8)
            ax.tick_params(labelsize=7)
    fig.suptitle(f"{pn}: upstream red (filled), ours blue", fontsize=11)
    fig.tight_layout()
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=90)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("meshes")
    ap.add_argument("pns", nargs="+")
    ap.add_argument("--out", default=str(cu.ROOT / "build" / "slices"))
    ap.add_argument("--levels", default="", help="e.g. 'z=-20,-10,0;x=5' (absolute mm), else 5 even levels per axis")
    a = ap.parse_args()
    mine = cu.ours(a.meshes)
    fixed: dict[int, list[float]] = {}
    for spec in filter(None, a.levels.split(";")):
        k, v = spec.split("=")
        fixed[AX.index(k.strip())] = [float(x) for x in v.split(",")]
    for pn in a.pns:
        name, ours_m = cu.pick(mine, pn)
        ref, fit = cu.upstream_ref(pn, ours_m)
        lo = np.minimum(ours_m.bounds[0], ref.bounds[0])
        hi = np.maximum(ours_m.bounds[1], ref.bounds[1])
        levels = {k: fixed.get(k, list(lo[k] + (hi[k] - lo[k]) * np.array([0.1, 0.3, 0.5, 0.7, 0.9]))) for k in range(3)}
        print(f"{pn} {name}")
        print(f"  ours     bbox {np.round(ours_m.bounds, 1).tolist()} vol {abs(ours_m.volume) / 1000:.1f} cm3")
        print(f"  upstream bbox {np.round(ref.bounds, 1).tolist()} vol {abs(ref.volume) / 1000:.1f} cm3 (print↔urdf {fit})")
        plot(pn, ours_m, ref, Path(a.out) / f"{pn}.png", levels)


if __name__ == "__main__":
    main()
