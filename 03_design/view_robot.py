"""The complete robot in the robot frame, every screw, insert, board and hidden part included.

This is the view to export meshes from (CADbuildr Prototype, JSON): the review, order pack, BOM and simulation scripts
read that file. For a picture, use ``view_duck_hero.py``.
"""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.robot import build_robot

assembly = build_robot().build({}, ground=False)

if __name__ == "__main__":
    show(assembly)
