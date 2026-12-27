"""Purchased parts, all from the CADbuildr part libraries (never redrawn here).

Missing or inaccurate library parts are temporary stand-ins: their part number ends in ``-STANDIN`` and
``sources.STANDINS`` says why.
"""

from __future__ import annotations

from cadbuildr.foundation import Part, make_anchor
from cadbuildr.motion.fasteners import Site, place_screw
from cadbuildr.robotics import BusServo, FeetechHorn
from cadbuildr.stdlib.fasteners.inserts.heat_set_insert_part import HeatSetInsert
from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw
from cadbuildr_vendor_feetech import catalog as _FT_CAT

from open_duck.features import box, neg, new_part, place_local
from open_duck.params import BEARING, COLOR, STS, STS_LAYERS, ServoSite
from open_duck.sources import bought

FEETECH = "https://www.feetechrc.com/"

# name -> (kind, seat, direction, length, radius, position at creation): the review turns these into the declared
# thread / press fits (fits.fastener_fits) where the fastener actually lands in material
FASTENERS: dict[str, tuple] = {}


def register(part, kind: str, seat, d, length: float, r: float):
    FASTENERS[part.name.value] = (kind, tuple(seat), tuple(d), float(length), r, tuple(part.frame.position))
    return part


def lib(obj, pn: str, noun: str, label: str = "", verify: tuple[str, ...] = (), standin: str = ""):
    """Name a library part ``<PN> <NOUN>, <label>`` and register it as bought, with mass, price and vendor read
    from the library's ``__bom__`` (the library is the purchasing source of truth)."""
    b = obj.__bom__() if hasattr(obj, "__bom__") else {}
    b = b or {}
    v = (b.get("vendors") or [{}])[0]
    mass = 1000.0 * (b.get("mass_kg") or 0.0)
    src = "; ".join(x for x in (b.get("designation", ""), b.get("part_number", ""), v.get("vendor", ""), v.get("url", ""),
                                b.get("notes", "")) if x)
    name = f"{pn} {noun}" + (f", {label}" if label else "")
    obj.name.value = bought(name, pn, round(mass, 2), v.get("unit_cost"), src, verify, standin)
    if getattr(obj, "components", None):
        _name_components(obj, pn, name[len(pn) + 1:], mass)
    return obj


def _name_components(asm, pn: str, mod: str, mass_g: float):
    """A library PCB is an assembly of generic sub-parts (``pcb_board``, ``pin_header`` …). Give each its own
    vendor-style PN under the board (``WS-BSA-A-PINHDR2 PIN HEADER, BOARD, SERVO DRIVER``) and a source so mass
    checks see them: the bare PCB carries the board's catalog mass, the mounted parts 0 g. The BOM line stays the
    board (the link part). Foundation's slug de-dup pass (``name_1``/``name_2``) would overwrite these names at
    serialisation, so the auto-slug tag is cleared."""
    import re

    seen: dict[str, int] = {}
    stack = list(asm.components)
    asrc = getattr(asm, "_source_component", None)
    stack += list(getattr(asrc, "components", None) or [])
    while stack:
        c = stack.pop(0)
        kind = re.sub(r"[^A-Za-z0-9]+", " ", c.name.value).strip().upper() or "PART"
        kind = re.sub(r"\s+\d+$", "", kind)
        kind = "PCB" if kind == "PCB BOARD" else kind
        seen[kind] = seen.get(kind, 0) + 1
        tag = re.sub(r"[^A-Z0-9]", "", kind)[:8] + (str(seen[kind]) if seen[kind] > 1 else "")
        c.name.value = f"{pn}-{tag} {kind}, {mod}"
        kids = list(getattr(c, "components", None) or [])
        for o in (c, getattr(c, "_source_component", None)):
            if o is None:
                continue
            o.__dict__.pop("_foundation_auto_slug", None)
            if o is not c:
                o.name.value = c.name.value
                kids += list(getattr(o, "components", None) or [])
        if kids:
            stack.extend(kids)
        else:
            bought(c.name.value, f"{pn}-{tag}", round(mass_g, 2) if kind == "PCB" else 0.0, None,
                   f"part of {pn} {mod} (bought as one board)")


BUS_X, BUS_Y = 13.4, 5.05  # STS3215 bus sockets, from the output axis and from the middle of the case


def _feetech(part: Part, pn: str, title: str, mass_g: float, price: float | None, sku: str) -> None:
    """Name and register a Feetech part with the part data of ``cadbuildr-vendor-feetech``'s catalog."""
    row = _FT_CAT.STS3215_ROW
    part.name.value = bought(f"{pn} {title}", pn, round(mass_g, 2), price,
                             f"{_FT_CAT.VENDOR.name}; {sku}; {row.datasheet}")


def sts3215(sv: ServoSite, label: str) -> Part:
    """Feetech STS3215 bus servo, placed on the measured upstream frame (output axis, top face).

    The part data comes from the vendor catalog. The case is cut to the steps measured on upstream's servo
    (``STS_LAYERS``): the brackets clamp on those steps, which the catalog's datasheet outline does not have."""
    s = BusServo("STS3215")
    s.paint(COLOR["dark"])
    row = _FT_CAT.STS3215_ROW
    _feetech(s, "STS3215", f"SERVO, {label}", float(row.specs.get("mass_g", 55.0)), 20.0, row.sku)
    _step_case(s)
    _mount_pilots(s)
    _bus_sockets(s)
    # Both bus sockets (Molex 5264, 3 pins at 2.5) open through the bottom face, the side away from the drive horn:
    # Feetech's STS3215 drawing puts the pin row 13.4 from the output axis and the sockets 5.05 either side of the
    # middle, ground towards +y in both. Upstream's bottom-case mesh is open at the same place.
    for name, y in (("socket_1", -BUS_Y), ("socket_2", BUS_Y)):
        s.add_anchor(make_anchor(name, (s.shaft_dx - BUS_X, y, 0.0), z_axis=(0.0, 0.0, -1.0), x_axis=(0.0, 1.0, 0.0)))
    return place_local(s, sv.O, neg(sv.L), sv.A, (s.shaft_dx, 0.0, s.spec["body_h"]))


def _step_case(s: Part) -> None:
    """Cut the library's box case down to the stepped case (``STS_LAYERS``): local x = shaft_dx − l, z = H + a."""
    H, dx = s.spec["body_h"], s.shaft_dx
    X, Y = s.spec["body_l"] / 2 + 1.0, s.spec["body_w"] / 2 + 1.0
    for a0, a1, l0, l1, w in STS_LAYERS:
        z0, z1 = H + a0 - (0.01 if a0 <= -H else 0.0), H + a1 + (0.01 if a1 >= 0 else 0.0)
        x0, x1 = dx - l1, dx - l0
        for lo, hi in (((-X, -Y, z0), (x0, Y, z1)), ((x1, -Y, z0), (X, Y, z1)),
                       ((-X, -Y, z0), (X, -w, z1)), ((-X, w, z0), (X, Y, z1))):
            if all(hi[i] > lo[i] + 1e-6 for i in range(3)):
                box(s, lo, hi, cut=True)


def _bus_sockets(s: Part) -> None:
    """Open the two bus sockets where Feetech's drawing has them (``BUS_X``, ``BUS_Y``), one Molex 5264 housing each, and
    close the two the library's servo has in its end face instead."""
    H, L, dx = s.spec["body_h"], s.spec["body_l"], s.shaft_dx
    for y in (-BUS_Y, BUS_Y):
        side = 5.0 if y > 0 else -5.0
        box(s, (-L / 2, side - 3.6, H - 10.1), (-L / 2 + 1.7, side + 3.6, H - 3.9))
        box(s, (dx - BUS_X - 2.05, y - 4.15, -0.1), (dx - BUS_X + 2.05, y + 4.15, 8.0), cut=True)


def _mount_pilots(s: Part) -> None:
    """Cut the M2 mounting pilots (vendor-feetech, ``STS["mount_holes"]``) into the case faces, 4 deep from the local
    surface (``STS_LAYERS``): local x = shaft_dx − l, y = −W, z = H + a."""
    from cadbuildr.motion import geom

    H, dx = s.spec["body_h"], s.shaft_dx
    for face, depth in (("top", 4.0), ("bottom", 5.0)):
        for l, w in STS["mount_holes"][face]:
            on = [(a0, a1) for a0, a1, l0, l1, hw in STS_LAYERS if l0 <= l <= l1 and abs(w) <= hw]
            if face == "top":
                a = max(a1 for _, a1 in on)
                z0, z1 = H + a - depth, H + a + 0.01
            else:
                a = min(a0 for a0, _ in on)
                z0, z1 = H + a - 0.01, H + a + depth
            geom.cyl(s, (dx - l, -w, 0.0), 2, 0.8, z0, z1, cut=True)


def horn(sv: ServoSite, label: str, idler: bool = False) -> Part:
    """Feetech Ø20 aluminium disc horn on the output (drive) or the back-side idler; 4 × M3 on Ø14 at 0/90°."""
    kind = "idler" if idler else "drive"
    h = FeetechHorn(kind)
    if idler:
        h = lib(h, "FT-HORN-IDLER", "HORN, IDLER", label)
    else:
        h.paint("#b8bcc1")
        _feetech(h, "FT-HORN-DRIVE", f"HORN, DRIVE, {label}", 0.0, None, "STS3215-HORN")
    fz = {a.name.value: a.frame.position for a in h.anchors}["face"][2]
    if idler:
        return place_local(h, sv.at(STS["idler_horn"][0]), sv.L, neg(sv.A), (0.0, 0.0, fz))
    return place_local(h, sv.at(STS["drive_horn"][1]), sv.L, sv.A, (0.0, 0.0, fz))


def bearing_6804(center, axis: int, label: str) -> Part:
    """6804ZZ (20 x 32 x 7), centred on ``center`` along world ``axis``."""
    from cadbuildr.stdlib.bearings import DeepGrooveBearing

    b = lib(DeepGrooveBearing("6804"), "6804ZZ", "BEARING", label)
    z = tuple(1.0 if k == axis else 0.0 for k in range(3))
    x = (0.0, 0.0, 1.0) if axis != 2 else (1.0, 0.0, 0.0)
    return place_local(b, center, x, z, (0.0, 0.0, BEARING["B"] / 2))


def screw_m3(site: Site, length: float, label: str) -> Part:
    pn = f"ISO4762-M3X{int(length)}"
    name = bought(f"{pn} SCREW, {label}", pn, 0.6 + 0.05 * length, 0.05, "ISO 4762 / DIN 912 A2")
    return register(place_screw(lambda: DIN912Screw("M3", int(length), with_thread=False), site, name), "screw",
                    site.seat, site.direction, length, 1.5)


def insert_m3(seat, direction, label: str) -> Part:
    """CNC Kitchen M3 x 5.7 heat-set insert, top face flush with the printed face at ``seat``; ``direction``
    points into the plastic."""
    pn = "HSI-M3-STD"
    name = bought(f"{pn} INSERT, {label}", pn, 0.35, 0.06, "CNC Kitchen M3 standard (upstream BOM: amazon B09ZPF48VK)")
    ins = HeatSetInsert("M3")
    ins.name.value = name
    # insert built along +Z from its bottom (z=0) to the top face (z=length): top on the seat, +Z out of the plastic
    from cadbuildr.stdlib.fasteners.inserts.heat_set_insert_part import HeatSetInsert as _H

    length = _H.TABLE["M3"]["l"]
    out = neg(direction)
    x = (1.0, 0.0, 0.0) if abs(out[0]) < 0.9 else (0.0, 1.0, 0.0)
    return register(place_local(ins, seat, x, out, (0.0, 0.0, length)), "insert", seat, direction, length,
                    _H.TABLE["M3"]["od"] / 2)


def standin_box(name: str, pn: str, lo, hi, mass_g: float, price: float | None, why: str, source: str = "",
                color: str = COLOR["dark"]) -> Part:
    """A box of the measured envelope for a part the libraries do not have yet."""
    bought(name, pn, mass_g, price, source, standin=why)
    p = new_part(name, color)
    box(p, lo, hi)
    return p
