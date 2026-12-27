"""Build web/src/data/site.json from the repo: nothing on the site is typed by hand.

    .venv/bin/python scripts/publish/site_data.py        (run by ``npm run data`` / ``npm run build`` in web/)

Reads the design (``build_robot()``: joints, actuators), the wiring harness (``build_harness()``: runs, connectors), the committed generated files (``06_bom/bom.csv``, ``07_assembly/steps.json``,
``00_admin/order_pack.json`` from ``scripts/order/make_order.py --doc``, ``00_admin/decisions.md``) and the site
images under ``web/public/assets`` (CADbuildr Prototype screenshots, see ``web/README.md``).
"""

import csv
import json
import re
import sys
import tempfile
import warnings
from collections import Counter, defaultdict
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SITE = ROOT / "web"
OUT = SITE / "src" / "data" / "site.json"
REPO_URL = "https://github.com/cadbuildr/open-duck-mini"
UPSTREAM_URL = "https://github.com/apirrone/Open_Duck_Mini"

sys.path.insert(0, str(ROOT / "src"))
warnings.filterwarnings("ignore")


def rows(path: Path) -> list[dict]:
    return list(csv.DictReader(open(path, newline="")))


def num(v, default=None):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def design() -> dict:
    from open_duck.robot import build_robot

    robot = build_robot()
    joints = [j for j in robot.joints if j.kind != "fixed"]
    def kind(a) -> str:
        n = (a if isinstance(a, str) else f"{type(a).__name__} {getattr(a, 'name', '')}").upper()
        return "STS3215" if "STS3215" in n else "SG90" if ("SG9" in n or "TOWERPRO" in n) else n.split()[0]

    actuators = Counter(kind(j.actuator) if j.actuator else "passive" for j in joints)
    bom = rows(ROOT / "06_bom" / "bom.csv")
    mass = sum(num(r["unit_mass_g"], 0.0) * int(r["qty"]) for r in bom)
    return dict(
        joints=[dict(name=j.name, kind=j.kind, limits=j.limits) for j in joints],
        dof=len(joints), actuators=dict(actuators),
        bom_lines=len(bom), bom_mass_g=round(mass, 0),
        make=dict(Counter(r["make"] for r in bom)),
    )


def harness() -> dict:
    from open_duck.harness import TRUNKS, build_harness, purchase_rows
    from open_duck.robot import build_robot

    bus = build_harness(build_robot())
    with tempfile.TemporaryDirectory() as d:
        bus.write(d)
        cables = [c for c in rows(Path(d) / "cables.csv") if c["run"] not in TRUNKS]  # sleeves are not cables
        cut = rows(Path(d) / "cut_list.csv")
        conns = rows(Path(d) / "connectors.csv")
    hbom = purchase_rows(bus)
    groups = defaultdict(list)
    for c in cables:
        groups[c["run"].split("-")[0]].append(c)
    names = {"BUS": "Servo bus", "PWR": "Power", "USB": "USB data", "CAM": "Camera", "AMP": "Audio amplifier",
             "MIC": "Microphone", "IMU": "IMU", "EYE": "Eye LEDs", "ANT": "Antenna servos", "FOOT": "Foot switches", "SPK": "Speaker"}
    return dict(
        runs=len(cables), connectors=len(conns),
        groups=[dict(key=k, label=names.get(k, k), runs=len(v),
                     cut_mm=round(sum(num(c["cut_mm"], 0) for c in v)),
                     sections=sorted({c["section"] for c in v}),
                     examples=[f"{c['from']} → {c['to']}" for c in v[:3]]) for k, v in sorted(groups.items())],
        cut_list=[dict(section=c["section"], part_number=c["part_number"], cuts=int(c["cuts"]),
                       total_mm=num(c["total_mm"]), buy_m=num(c["buy_m"]), cost=num(c["cost"]),
                       currency=c["currency"]) for c in cut],
        bom=[dict(part_number=b["part_number"], description=b["description"], qty=int(b["qty"]),
                  unit_usd=num(b["unit_usd"])) for b in hbom],
        bom_usd=round(sum((num(b["unit_usd"]) or 0) * int(b["qty"]) for b in hbom), 2),
    )


def order() -> dict:
    o = json.loads((ROOT / "00_admin" / "order_pack.json").read_text())
    plates_dir = SITE / "public" / "assets" / "plates"
    for p in o["plates"]:
        img = plates_dir / f"plate_{int(p['plate']):02d}.webp"
        p["image"] = f"assets/plates/{img.name}" if img.exists() else None
    vendors = defaultdict(lambda: dict(lines=[], total=0.0, unpriced=0))
    for b in o["buy"]:
        v = vendors[b["vendor"]]
        v["lines"].append(b)
        if b["line_cost"]:
            v["total"] += float(b["line_cost"])
        else:
            v["unpriced"] += 1
    o["vendors"] = [dict(vendor=k, total=round(v["total"], 2), unpriced=v["unpriced"], lines=v["lines"])
                    for k, v in sorted(vendors.items(), key=lambda kv: -kv[1]["total"])]
    o["unpriced"] = [b["id"] for b in o["buy"] if not b["line_cost"]]
    return o


def steps() -> list[dict]:
    out = []
    for s in json.loads((ROOT / "07_assembly" / "steps.json").read_text()):
        parts = s.get("parts", [])
        out.append(dict(number=s["number"], title=s["title"],
                        printed=sum(p.get("qty", 1) for p in parts if p.get("make") == "print"),
                        bought=sum(p.get("qty", 1) for p in parts if p.get("make") == "buy"),
                        fasteners=sum(p.get("qty", 1) for p in parts if p.get("make") == "fastener")))
    return out


def fidelity() -> dict:
    """Volume overlap with upstream's print files, per part (``08_reports/upstream_iou.md``)."""
    iou = {}
    for line in (ROOT / "08_reports" / "upstream_iou.md").read_text().splitlines():
        c = [x.strip().strip("*") for x in line.strip().strip("|").split("|")]
        if len(c) >= 8 and c[0].startswith("OD-") and num(c[3]) is not None:
            iou[c[0]] = num(c[3])
    v = sorted(iou.values())
    n = len(v)
    return dict(parts=n, median=round((v[(n - 1) // 2] + v[n // 2]) / 2, 2), above_08=sum(x >= 0.8 for x in v))


def main():
    site = dict(repo=REPO_URL, upstream=UPSTREAM_URL, design=design(), harness=harness(), order=order(), steps=steps(),
                fidelity=fidelity())
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(site, indent=1, default=str) + "\n")
    print(f"{OUT}: {site['design']['dof']} joints, {site['order']['summary']['print']['pieces']} printed pieces, "
          f"{site['harness']['runs']} cables, {site['fidelity']}")


if __name__ == "__main__":
    main()
