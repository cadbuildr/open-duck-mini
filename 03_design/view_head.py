"""OD-0600 HEAD ASSEMBLY with its electronics, eyes and antennas, at the rest pose (run in Prototype, or `uv run python 03_design/view_head.py`)."""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import links_assembly

assembly = links_assembly("OD-0600 HEAD ASSEMBLY with its electronics, eyes and antennas", ["head_yoke", "head", "head_electronics", "head_eyes", "antenna_mount_l", "antenna_l", "antenna_mount_r", "antenna_r"])

if __name__ == "__main__":
    show(assembly)
