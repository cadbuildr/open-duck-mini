"""Stand test: the exported MJCF duck stays up for 5 s holding its zero pose. Needs the ``sim`` extra and a mesh
dump (the Prototype's mesh export, see README); skipped otherwise."""

from pathlib import Path

import pytest

MESHES = Path(__file__).resolve().parents[1] / "out" / "meshes.json"


@pytest.mark.skipif(not MESHES.exists(), reason="no mesh dump: see README")
def test_duck_stands(tmp_path):
    pytest.importorskip("mujoco")
    from open_duck.sim import export, stand

    rep = stand(export(MESHES, tmp_path))
    assert not rep.fell, rep
    assert rep.max_tilt_deg < 10.0, rep
