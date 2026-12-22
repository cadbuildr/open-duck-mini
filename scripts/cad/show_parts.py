"""Show only some parts of the duck, at rest in the robot frame (x forward, y left, z up, mm), for a quick per-part
mesh export from Prototype (export_meshes, format stl-zip) instead of meshing the whole robot.

The part-number prefixes come from build/show_parts.txt (one per line or ``;`` separated, e.g. ``OD-0101`` or ``STS3215 SERVO, KNEE``); every
part whose name starts with one is shown, both sides.
"""

from pathlib import Path

from cadbuildr.foundation import Assembly, show

from open_duck.robot import build_robot

ROOT = Path(__file__).resolve().parents[2]
want = [w.strip() for w in (ROOT / "build" / "show_parts.txt").read_text().replace(";", "\n").splitlines() if w.strip()]
robot = build_robot()
assembly = Assembly()
for link in robot.links.values():
    for part in link.make():
        if any(part.name.value.startswith(w) for w in want):
            assembly.add_component(part)

if __name__ == "__main__":
    show(assembly)
