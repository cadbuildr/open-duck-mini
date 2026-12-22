"""Write renders/duck.glb, the full duck at the zero pose for the Hub project page's 3D hero.

    uv run python scripts/publish/duck_glb.py out/meshes.json [--out renders/duck.glb]

Reads the mesh dump that the Prototype's mesh export writes (world-space parts with their colours). Hardware that is
hidden inside the printed parts (heat-set inserts, screws, nuts, the boards in the trunk) is left out so the file
stays under the Hub's 5 MB file cap; everything you can see from outside is kept, one node per part, in metres
(glTF's unit) with +Y up.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh

from open_duck.views import HIDDEN
CAP = 5 * 1024 * 1024


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--out", default="renders/duck.glb")
    a = ap.parse_args()
    parts = json.load(open(a.dump))["parts"]
    scene = trimesh.Scene()
    # mm, Z up -> m, Y up
    to_gltf = np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, -1, 0, 0], [0, 0, 0, 1]], float) @ np.diag([1e-3] * 3 + [1])
    kept = 0
    for i, p in enumerate(parts):
        if HIDDEN.match(p["name"]):
            continue
        v = np.asarray(p["vertices"], float).reshape(-1, 3)
        f = np.asarray(p["triangles"], np.int64).reshape(-1, 3)
        if not len(f):
            continue
        m = trimesh.Trimesh(v, f, process=True)
        m.apply_transform(to_gltf @ np.asarray(p["tf"], float).reshape(4, 4).T)  # tf is column-major
        rgba = (np.r_[np.asarray(p["color"][:3], float), 1.0] * 255).astype(np.uint8)
        m.visual = trimesh.visual.ColorVisuals(m, face_colors=None)
        m.visual.material = trimesh.visual.material.PBRMaterial(baseColorFactor=rgba, metallicFactor=0.0, roughnessFactor=0.6)
        m.visual = trimesh.visual.TextureVisuals(material=m.visual.material)
        scene.add_geometry(m, node_name=f"{p['name']} #{i}", geom_name=f"g{i}")
        kept += 1
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    data = scene.export(file_type="glb")
    out.write_bytes(data)
    tris = sum(len(g.faces) for g in scene.geometry.values())
    print(f"{kept}/{len(parts)} parts, {tris} triangles, {len(data) / 1e6:.2f} MB -> {out}")
    if len(data) > CAP:
        raise SystemExit(f"{out} is over the Hub's 5 MB file cap")


if __name__ == "__main__":
    main()
