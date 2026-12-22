"""Open Duck Mini v2 at rest in the CADbuildr viewer (run in Prototype, or `uv run python 03_design/view_duck.py`).

The robot frame is upstream's (x forward, y left, z up). The viewer's front view looks along +y, so the view turns the
duck -90 deg about z to face it (forward becomes -y) and stands its feet on the grid (``ground=True``). Hidden hardware (screws, inserts, boards) is left out (``views.HIDDEN``). Display only:
the MJCF, review and BOM use the robot frame.
"""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import duck_assembly

assembly = duck_assembly("view_duck", -90.0)

if __name__ == "__main__":
    show(assembly)
