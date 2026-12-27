"""Showcase tables for the Hub project page: the routed harness and the mass properties.

uv run python scripts/publish/showcase.py <mesh_dump.json>   (the Prototype's mesh export, see README)

Writes 08_reports/harness/{cables,cut_list,connectors,harness_bom}.csv (``open_duck.harness``) and
08_reports/mass_properties.csv (one row per part: printed parts by profile, bought parts by part number).
"""

import argparse
import csv
from pathlib import Path

from cadbuildr.motion.massprops import build_sheet
from cadbuildr.motion.meshes import load_mesh_dump

from open_duck.harness import build_harness, purchase_rows
from open_duck.robot import build_robot
from open_duck.sources import SOURCES

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "08_reports"

ap = argparse.ArgumentParser()
ap.add_argument("meshes")
a = ap.parse_args()

bus = build_harness(build_robot())
bus.write(str(OUT / "harness"))
buy = purchase_rows(bus)
with open(OUT / "harness" / "harness_bom.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(buy[0]))
    w.writeheader()
    w.writerows(buy)

ms = load_mesh_dump(a.meshes)
s = build_sheet(ms, {k: v for k, v in SOURCES.items() if k in ms})
rows = []
for profile, r in s["printed"].items():
    for p in r["parts"]:
        rows.append(dict(part=p["name"], kind="printed", part_number="", profile=profile, qty=1,
                         unit_g=p["grams"], total_g=p["grams"], unit_usd="", source=""))
for pn, r in s["purchased"].items():
    rows.append(dict(part=sorted(r["used_by"])[0] if r["qty"] == 1 else f"{r['qty']} places, e.g. {sorted(r['used_by'])[0]}", kind="bought", part_number=pn, profile="",
                     qty=r["qty"], unit_g=r["unit_g"], total_g=round((r["unit_g"] or 0) * r["qty"], 1),
                     unit_usd=r["unit_usd"], source=(r["source"] or "").split(";")[0]))
rows.sort(key=lambda r: -(r["total_g"] or 0))
rows.append(dict(part="TOTAL", kind="", part_number="", profile="", qty="", unit_g="", total_g=s["total_mass_g"],
                 unit_usd=s["parts_cost_usd"], source=""))
OUT.mkdir(exist_ok=True)
with open(OUT / "mass_properties.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
print("harness →", OUT / "harness", "; mass →", OUT / "mass_properties.csv", s["total_mass_g"], "g")
