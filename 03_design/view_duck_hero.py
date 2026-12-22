"""The project page's hero: the whole duck seen three-quarter from the front by the site's 3D viewer and thumbnail
camera (cadbuildr artifact build), which looks the way ``view_duck.py``'s front view does. Turned -55 deg about z from
the robot frame (``view_duck`` turns it -90, straight at the camera), so the face and the left side both show.
Hidden hardware and the links inside the shells are left out (``views.duck_assembly``). Display only.
"""

from cadbuildr.foundation import show

import duck_src  # noqa: F401  (src/ on sys.path for the Hub viewer)

from open_duck.views import duck_assembly

assembly = duck_assembly("view_duck_hero", -55.0)

if __name__ == "__main__":
    show(assembly)
