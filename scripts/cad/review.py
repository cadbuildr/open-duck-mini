"""Design review of the Open Duck Mini: structure lint, interference / fits / clearance / sweep / printability,
mass and DFA — one report.

uv run python scripts/cad/review.py <mesh_dump.json>   (the Prototype's mesh export, see README)

Each evaluator runs in its own process and this one merges their findings, so the peak memory is the heaviest
evaluator's (clearance, about 1.7 GB) times ``--jobs``, not the sum of all of them (one process went past 5 GB).
``--in-process`` runs them all in this process instead.
"""

import argparse
import dataclasses
import json
import resource
import subprocess
import tempfile
from concurrent.futures import ThreadPoolExecutor

from cadbuildr.motion.dfm import dfa_evaluator
from types import SimpleNamespace

from cadbuildr.motion.feedback import Design, Finding, FnEvaluator, Report, evaluate, geometry
from cadbuildr.motion.structure import lint_assembly
from cadbuildr.motion.massprops import Printed, build_sheet, physical_findings
from cadbuildr.motion.meshes import load_mesh_dump

from open_duck.fits import FITS, board_fits, fastener_fits, servo_case_fits, servo_horn_fits
from open_duck.robot import build_robot
from open_duck.sim import boards_as_one
from open_duck.sources import SOURCES

import sys
from pathlib import Path as _P

sys.path.insert(0, str(_P(__file__).resolve().parents[1] / "review"))
import compare_upstream  # noqa: E402  (scripts/review/compare_upstream.py: reads its cached results)

ap = argparse.ArgumentParser()
ap.add_argument("meshes")
ap.add_argument("--only", default="", help="comma list of evaluators to run (default: all)")
ap.add_argument("--report", default="", help="also write the report as Markdown here (e.g. 08_reports/review.md)")
ap.add_argument("--save", default="", help="write the report as JSON here (what each evaluator's process returns)")
ap.add_argument("--jobs", type=int, default=3, help="evaluators to run at the same time (each needs up to 1.7 GB)")
ap.add_argument("--in-process", action="store_true", help="run every evaluator in this process")
a = ap.parse_args()
EVALUATORS = ["structure", "interference", "fits", "clearance", "sweep", "printability", "mass", "dfa", "upstream"]
only = [k for k in a.only.split(",") if k] or EVALUATORS
src: dict = {}  # SOURCES is filled while the robot's link factories run: read it after build_robot().build()
printed: list[str] = []


def sources_after_build(_robot) -> None:
    src.update(SOURCES)
    printed[:] = [n for n, s in src.items() if isinstance(s, Printed)]


def bought_as_leaf(node):
    """The tree as procured: a bought assembly (a library PCB with its connectors and chips) is one BOM item,
    so its internals are not part of our assembly tree and are linted as a leaf."""
    name = node.name.value
    kids = [] if name in src and not isinstance(src[name], Printed) else list(getattr(node, "components", None) or [])
    return SimpleNamespace(name=SimpleNamespace(value=name), components=[bought_as_leaf(c) for c in kids])


def run_here(keys: list[str]) -> Report:
    """Run the ``keys`` evaluators in this process."""
    r = build_robot()
    asm = r.build({}, ground=False)
    sources_after_build(r)
    ms = load_mesh_dump(a.meshes)
    fits = FITS + board_fits() + servo_horn_fits() + servo_case_fits() + fastener_fits(
        a.meshes, a.meshes.replace(".json", "_fastener_fits.csv"))
    print("declared fits", len(fits))

    def on_links(make):
        """Clearance and sweep look parts up by robot link: a bought board is one link part (its sub-part meshes
        merged)."""
        ev = make()
        merged = boards_as_one(ms, r.part_links())
        return FnEvaluator(ev.name, lambda d: ev(dataclasses.replace(d, meshes=merged)), ev.needs)

    evs = {  # built only when asked for: clearance and sweep copy the meshes
        "structure": lambda: FnEvaluator("structure_lint", lambda d: lint_assembly(bought_as_leaf(d.assembly)), ("assembly",)),
        "interference": lambda: geometry("interference", fits=fits),
        "fits": lambda: geometry("fits", declared=fits),
        "clearance": lambda: clearance_by_pair(r, ms, fits),
        "sweep": lambda: on_links(lambda: geometry("sweep", steps=9, grid=1.0)),
        "printability": lambda: geometry("printability", parts=[p for p in printed if p in ms]),
        "mass": lambda: FnEvaluator("mass", lambda d: physical_findings(d.meshes, {k: v for k, v in src.items() if k in d.meshes})),
        "dfa": dfa_evaluator,
        "upstream": compare_upstream.evaluator,
    }
    assert list(evs) == EVALUATORS
    d = Design("open-duck-mini", assembly=asm, robot=r, meshes=ms, artifacts={"sources": src})
    return evaluate(d, [evs[k]() for k in keys])


def clearance_by_pair(r, ms, fits, near: float = 3.0) -> FnEvaluator:
    """CLR-001 as ``checks.clearance`` computes it (same pairs, overlap test, sampled minimum gap and 0.3 mm limit), one
    candidate pair at a time, with the closest-point queries chunked and memory freed after each pair. In one call
    the check went past 4 GB on this robot. Pairs: parts on different
    bodies, not a declared fit, bounding boxes within ``near`` mm. Bought boards count as one part (their sub-part
    meshes merged)."""
    import ctypes
    import gc
    import itertools

    import numpy as np
    import trimesh
    from cadbuildr.motion import checks

    min_gap_mm = 0.3  # checks.clearance's default
    try:
        libc = ctypes.CDLL("libc.so.6")

        def trim():
            libc.malloc_trim(0)  # hand freed arenas back to the OS: the per-pair meshes otherwise pile up
    except OSError:  # not glibc (macOS)
        def trim():
            pass

    def min_gap(ta, tb, samples: int = 1500, chunk: int = 100) -> float:
        """checks._min_gap with the closest-point queries in chunks: on a 29k-triangle board one query of all 1500
        points went past 2.5 GB."""
        def side(src, dst):
            pts, _ = trimesh.sample.sample_surface_even(src, samples)
            return min(float(trimesh.proximity.closest_point(dst, pts[i:i + chunk])[1].min())
                       for i in range(0, len(pts), chunk))

        return min(side(ta, tb), side(tb, ta))

    def run(d):
        merged = boards_as_one(ms, r.part_links())
        owner = r.part_bodies()
        declared = {frozenset((f.a, f.b)) for f in fits}
        box = {n: (m.vertices.min(0), m.vertices.max(0)) for n, m in merged.items() if len(m.vertices)}
        out, pairs = [], 0
        for a, b in itertools.combinations(box, 2):
            if owner[a] == owner[b] or frozenset((a, b)) in declared:
                continue
            if np.any(np.maximum(box[a][0], box[b][0]) - np.minimum(box[a][1], box[b][1]) > near):
                continue
            pairs += 1
            sa, sb = checks._Solid(merged[a]), checks._Solid(merged[b])
            if checks._overlap_volume(sa, sb, grid=1.0) > 0:
                continue  # interference() owns this pair
            g = min_gap(sa.tm, sb.tm)
            if g < min_gap_mm - 1e-3:
                out.append(Finding("CLR-001", "warn", (a, b), f"running clearance {g:.2f} mm < {min_gap_mm} mm", g, min_gap_mm))
            del sa, sb
            gc.collect()
            trim()
        print(f"clearance: {pairs} candidate pairs", flush=True)
        return out

    return FnEvaluator("clearance", run, ("meshes", "robot"))


def run_split(keys: list[str]) -> Report:
    """Run each evaluator in its own process (this script with ``--only K --save``), ``--jobs`` at a time, and merge
    their reports in the order of ``keys``."""
    rep = Report()
    with tempfile.TemporaryDirectory() as tmp:
        def one(k):
            cmd = [sys.executable, __file__, a.meshes, "--only", k, "--save", str(_P(tmp) / f"{k}.json")]
            return subprocess.run(cmd).returncode

        with ThreadPoolExecutor(max(1, a.jobs)) as pool:
            codes = list(pool.map(one, keys))
        for k, rc in zip(keys, codes):
            out = _P(tmp) / f"{k}.json"
            peak = resource.getrusage(resource.RUSAGE_CHILDREN).ru_maxrss // 1024
            print(f"evaluator {k}: exit {rc}, peak so far {peak} MB", flush=True)
            if rc or not out.exists():
                rep.runs.append({"evaluator": k, "seconds": 0.0, "error": f"its process exited with {rc}"})
                continue
            part = json.loads(out.read_text())
            rep.runs += part["runs"]
            rep.extend(Finding(**{**f, "parts": tuple(f["parts"])}) for f in part["findings"])
    return rep


if a.save or a.in_process or len(only) == 1:
    rep = run_here(only)
    if a.save:
        _P(a.save).write_text(json.dumps(rep.to_dict(), default=str))
        raise SystemExit(0)
else:
    rep = run_split(only)  # this process stays small while the evaluators run
    build_robot().build({}, ground=False)
    sources_after_build(None)
ms = load_mesh_dump(a.meshes)
print(rep)
for run in rep.runs:
    print("  run", run)
s = build_sheet(ms, {k: v for k, v in src.items() if k in ms})
print("mass g", s["total_mass_g"], "parts cost", s["parts_cost_usd"])
if a.report:
    from pathlib import Path

    sev = {"error": 0, "warn": 1, "info": 2}
    md = [
        "# Design review: Open Duck Mini v2",
        "",
        f"Generated by `scripts/cad/review.py` from `{Path(a.meshes).name}`.",
        "",
        f"**{'PASS' if rep.ok else 'FAIL'}**: {len(rep.errors)} errors, {len(rep.findings)} findings. "
        f"Mass {s['total_mass_g']} g, parts ${s['parts_cost_usd']}.",
        "",
        "## Evaluators",
        "",
        "| Evaluator | Findings | Seconds | Crashed |",
        "|---|---|---|---|",
        *[f"| {r.get('evaluator')} | {r.get('findings')} | {r.get('seconds', 0):.1f} | {r.get('error') or ''} |" for r in rep.runs],
        "",
        "## Findings by rule",
        "",
        "| Rule | Count |",
        "|---|---|",
        *[f"| {k} | {v} |" for k, v in sorted(rep.summary().items())],
        "",
        "## Findings",
        "",
        "| Severity | Rule | Parts | Message |",
        "|---|---|---|---|",
        *[
            f"| {f.severity} | {f.rule} | {', '.join(f.parts)} | {f.message.replace('|', '/')} |"
            for f in sorted(rep.findings, key=lambda f: (sev.get(f.severity, 3), f.rule, f.parts))
        ],
        "",
    ]
    Path(a.report).parent.mkdir(parents=True, exist_ok=True)
    Path(a.report).write_text("\n".join(md))
    print("report →", a.report)
