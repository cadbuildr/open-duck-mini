"""The order pack's build plates in the CADbuildr viewer: every printed copy rebuilt from the robot's own part
factories and posed with the design-to-bed transform in ``plates.csv`` (bed = R · design + t), on Bambu Lab
P1S beds (256 x 256 mm) in a grid. What you see is what each plate 3MF puts on the bed.

Run in Prototype, or ``uv run python 03_design/view_plates.py [N]`` (plate N alone). Needs
``build/order/print/plates/plates.csv`` (``scripts/order/make_order.py``).
"""

import csv
import math
import sys
from pathlib import Path

import numpy as np
from cadbuildr.foundation import Assembly, Extrusion, Part, Point, RectangleRounded, Sketch, show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.robot import build_robot

ROOT = Path(__file__).resolve().parents[1]
PLATES = ROOT / "build" / "order" / "print" / "plates" / "plates.csv"
PLATE = int(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].isdigit() else None
BED = (256.0, 256.0)
GAP, COLS = 40.0, 4


def rotation(axis, deg):
    a = np.asarray(axis, float)
    t = math.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(t) * K + (1 - math.cos(t)) * K @ K


class Bed(Part):
    def __init__(self, n):
        sk = Sketch(self.xy())
        self.add_operation(Extrusion(RectangleRounded(Point(sk, BED[0] / 2, BED[1] / 2), w=BED[0], h=BED[1], radius=4),
                                     -1.0, 0.0))
        self.paint("#2b2b2b")
        self.name.value = f"PLATE {n}, BED {BED[0]:.0f} x {BED[1]:.0f}"


class PlateView(Assembly):
    def __init__(self, plate=None):
        rows = list(csv.DictReader(open(PLATES)))
        robot = build_robot()
        # part number → (link, instance name) of the instance the order pack used: the first by name
        where: dict[str, tuple] = {}
        for link in robot.links.values():
            for p in link.make():
                pn = p.name.value.split(" ", 1)[0]
                if any(r["part_number"] == pn for r in rows):
                    if pn not in where or p.name.value < where[pn][1]:
                        where[pn] = (link, p.name.value)
        plates = sorted({int(r["plate"]) for r in rows}) if plate is None else [plate]
        for i, n in enumerate(plates):
            shift = np.array([(i % COLS) * (BED[0] + GAP), -(i // COLS) * (BED[1] + GAP), 0.0])
            bed = Bed(n)
            bed.translate(shift.tolist())
            self.add_component(bed)
            for r in (r for r in rows if int(r["plate"]) == n):
                link, name = where[r["part_number"]]
                p = next(q for q in link.make() if q.name.value == name)  # a fresh copy
                offset = np.array(p.frame.position, float)  # right-side parts are the left ones translated
                p.frame.position = [0.0, 0.0, 0.0]
                axis = [float(v) for v in r["rot_axis"].split()]
                deg = float(r["rot_deg"])
                t = np.array([float(v) for v in r["translation_mm"].split()])
                if deg > 1e-6:
                    p.rotate(math.radians(deg), axis)
                p.translate((rotation(axis, deg) @ offset + t + shift).tolist())
                p.name.value = f"{r['part_number']} {r['name']} #{r['copy']} (plate {n})"
                self.add_component(p)


if __name__ == "__main__":
    show(PlateView(PLATE))
