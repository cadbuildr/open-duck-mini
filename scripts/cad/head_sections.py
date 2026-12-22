"""Check ``params.HEAD_FACES`` against the upstream head shell (robots/open_duck_mini_v2/head.stl, URDF frame): the
largest distance between our outline and the mesh's convex outline, slice by slice.

uv run python scripts/cad/head_sections.py <path to upstream head.stl>
"""

import sys
from pathlib import Path

import shapely
import trimesh
from scipy.spatial import ConvexHull

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from open_duck.head import head_outline  # noqa: E402

m = trimesh.load(sys.argv[1])
m.apply_scale(1000.0)
m.apply_translation((-19.0, 0.1, 64.79094))  # head link origin in the URDF zero pose

for z in (176.0, 185.0, 195.0, 205.0, 212.0, 215.0, 218.0, 222.0, 226.0, 229.0, 231.5, 233.0):
    P = m.section((0, 0, 1), (0, 0, z)).vertices[:, :2]
    theirs = shapely.Polygon(P[ConvexHull(P).vertices])
    half = head_outline(z)
    ours = shapely.Polygon(half + [(x, -y) for x, y in reversed(half)])
    print(f"z {z:6.1f}  max distance {ours.hausdorff_distance(theirs):.2f} mm  "
          f"IoU {ours.intersection(theirs).area / ours.union(theirs).area:.4f}")
