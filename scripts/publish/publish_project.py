"""Write the BOM, the print files and the assembly steps of the current design.

    uv run python scripts/publish/publish_project.py out/meshes.json [--root DIR]

- 06_bom/bom.csv                              one line per part number: qty, make/buy, material, mass, price
- 05_manufacturing/print_list.csv             every printed part: profile, material, orientation, supports, qty
- build/manufacturing/print/<PN>_<name>.stl   every printed part, design orientation, moved to the origin
- 07_assembly/steps.json                      assembly steps from the assembly tree (leaf subassemblies first)

The mesh dump must be the current design's (the Prototype's mesh export, see README).
"""

import argparse
import collections
import csv
from dataclasses import replace
from pathlib import Path

from cadbuildr.motion.massprops import Printed
from cadbuildr.motion.meshes import load_mesh_dump
from cadbuildr.motion.project import HARDWARE, BomLine, Project, ProjectLayout, assembly_steps, bom_lines

from open_duck.harness import build_harness, purchase_rows
from open_duck.robot import build_robot
from open_duck.sources import SOURCES

ROOT = Path(__file__).resolve().parents[2]
ap = argparse.ArgumentParser()
ap.add_argument("meshes")
ap.add_argument("--root", default=str(ROOT))
a = ap.parse_args()
root = Path(a.root)

LAYOUT = ProjectLayout(tuple(replace(f, path="build/manufacturing") if f.key == "manufacturing" else f
                             for f in HARDWARE.folders))
proj = Project.init(root, "Open Duck Mini", "OD", LAYOUT)
robot = build_robot()
asm = robot.build({}, ground=False)  # fills SOURCES
src = dict(SOURCES)
meshes = load_mesh_dump(a.meshes)
out = proj.publish_manufacturing((), meshes, src)
wiring = [BomLine(**r) for r in purchase_rows(build_harness(build_robot()))]
bom = proj.publish_bom([*bom_lines(robot, src, meshes), *wiring])
steps = proj.publish_assembly(assembly_steps(robot, src))

# print list: one row per printed part number (mirrored parts keep their own PN)
rows = collections.OrderedDict()
for name, s in src.items():
    if not isinstance(s, Printed):
        continue
    pn = name.split(" ", 1)[0]
    r = rows.setdefault(pn, dict(part_number=pn, name=name.split(" ", 1)[1].split(", LEFT")[0].split(", RIGHT")[0],
                                 qty=0, profile=s.profile.name, material=s.profile.material.name,
                                 layer_mm=s.profile.layer_mm, nozzle_mm=s.profile.nozzle_mm,
                                 perimeters=s.profile.perimeters, infill=s.profile.infill,
                                 orientation=s.profile.orientation, supports=s.profile.supports))
    r["qty"] += 1
pl = root / "05_manufacturing" / "print_list.csv"
pl.parent.mkdir(parents=True, exist_ok=True)
with open(pl, "w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(next(iter(rows.values())).keys()))
    w.writeheader()
    w.writerows(rows.values())
print(f"{len(out.get('stl', {}))} STL → {proj.dir('manufacturing')}; BOM → {bom}; print list → {pl}; steps → {steps}")
