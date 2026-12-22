"""Put the repo's ``src/`` on ``sys.path`` so the view scripts import ``open_duck`` without installing the project.

The Hub's 3D view runtime adds only the repo root and the script's folder to ``sys.path``; it does not install the
project itself. Locally, ``uv sync`` installs ``open_duck`` and this is a no-op.
"""

import os
import sys

_SRC = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "src")
if os.path.isdir(_SRC) and _SRC not in sys.path:
    sys.path.insert(0, _SRC)
