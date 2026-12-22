"""Regression tests ensuring exterior fasteners are never silently omitted from whole-duck 3D views."""

from open_duck.views import duck_assembly


def _component_names(asm) -> set[str]:
    names: set[str] = set()
    stack = list(getattr(asm, "components", None) or [])
    while stack:
        c = stack.pop()
        name = getattr(getattr(c, "name", None), "value", None)
        if name:
            names.add(name)
        stack.extend(getattr(c, "components", None) or [])
    return names


def test_exterior_fasteners_present_in_duck_view():
    asm = duck_assembly("test_duck", -90.0)
    names = _component_names(asm)
    # 8 front body plate M3 screws
    front = [n for n in names if "BODY FRONT" in n and "SCREW" in n]
    assert len(front) == 8, f"Expected 8 front shell screws, got {len(front)}"
    # 4 back shell bulkhead M3 screws (seated on exterior side walls of OD-0114)
    bulkhead = [n for n in names if "BULKHEAD" in n and "SCREW" in n]
    assert len(bulkhead) == 4, f"Expected 4 exterior bulkhead screws, got {len(bulkhead)}"
    # 4 body floor M3 screws
    floor = [n for n in names if "BODY FLOOR" in n and "SCREW" in n]
    assert len(floor) == 4, f"Expected 4 body floor screws, got {len(floor)}"
    # Power switch visible in top slot
    assert any(n.startswith("SW-SLIDE") for n in names), "Expected power switch SW-SLIDE in exterior view"
