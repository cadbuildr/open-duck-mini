"""OD-0200 LEG ASSEMBLY, LEFT (hip, thigh, shin, foot), at the rest pose (run in Prototype, or `uv run python 03_design/view_leg.py`)."""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import links_assembly

assembly = links_assembly("OD-0200 LEG ASSEMBLY, LEFT (hip, thigh, shin, foot)", ["hip_l", "pelvis_l", "thigh_l", "shin_l", "foot_l"])

if __name__ == "__main__":
    show(assembly)
