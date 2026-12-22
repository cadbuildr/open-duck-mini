"""Trunk: frames, hip-yaw and neck servos, body shells, body electronics and battery pack, at the rest pose (run in Prototype, or `uv run python 03_design/view_trunk.py`)."""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import links_assembly

assembly = links_assembly("Trunk: frames, hip-yaw and neck servos, body shells, body electronics and battery pack", ["trunk", "shells", "body_electronics", "battery"])

if __name__ == "__main__":
    show(assembly)
