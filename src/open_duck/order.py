"""What to print and what to buy for one Open Duck Mini, in the shape ``cadbuildr.fabrication.order_pack`` reads.

Everything comes from the design's own declarations, so the order pack follows the CAD:

- printed parts: ``SOURCES`` print profiles (material, infill, perimeters, layer height, the designer's
  build-plate face and support call) and the part's paint colour, one :class:`PrintItem` per part number with
  the number of instances in the robot as its quantity; right-hand parts that are mirror images of a left-hand
  part number say so (``mirror_of``);
- heat-set inserts: each insert is assigned to the printed part whose surface is nearest to it;
- purchased parts: ``SOURCES`` purchased lines (library ``__bom__`` data: vendor, link, unit price), grouped by
  part number; commodity hardware the libraries do not price per pack gets the pack below.

    from open_duck.order import order_inputs
    printed, buy, included = order_inputs(meshes, sources)   # after build_robot().build(...)
"""

from __future__ import annotations

import re
from dataclasses import dataclass

import numpy as np
from cadbuildr.bom import VendorRef
from cadbuildr.bom.carts import BuyItem
from cadbuildr.fabrication.print3d.job import Insert, PrintItem, PrintSpec
from cadbuildr.fabrication.print3d.mesh import Mesh
from cadbuildr.motion.massprops import Printed, Purchased

from open_duck.params import COLOR

#: paint colour (design) → filament colour name
FILAMENT_COLOR = {COLOR["white"]: "white", COLOR["accent"]: "orange", COLOR["tpu"]: "black", COLOR["dark"]: "black"}

#: right-hand part number → the left-hand part number it mirrors (checked: same volume and extents)
MIRRORS = {"OD-0311": "OD-0211", "OD-0316": "OD-0216", "OD-0622": "OD-0621", "OD-0624": "OD-0623", "OD-0632": "OD-0631"}

#: purchased lines that come in another purchase's box: not ordered, listed in the checklist
INCLUDED_WITH = {
    "FT-HORN-DRIVE": "STS3215",
    "FT-HORN-IDLER": "STS3215",
    "STS-SCREW-M2X8": "STS3215",
    "SG90-SCREW-M2X8": "SG90",
}


@dataclass(frozen=True)
class Pack:
    """How a commodity part is sold when the library gives only a unit price: ``size`` pieces per pack, the pack
    price is ``size`` x the library unit price unless ``price`` is given."""

    vendor: str
    url: str
    size: int
    price: float | None = None


def _search(q: str) -> str:
    return "https://www.amazon.com/s?k=" + q.replace(" ", "+")


#: commodity hardware: pack sizes and where to buy (search links: pick any seller; never a guessed SKU)
PACKS = {
    "HSI-M3-STD": Pack("Amazon", "https://www.amazon.com/dp/B09ZPF48VK", 100),  # upstream BOM's insert kit
    "ISO4762-M2P5X6": Pack("Amazon", _search("M2.5x6 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X5": Pack("Amazon", _search("M3x5 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X6": Pack("Amazon", _search("M3x6 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X8": Pack("Amazon", _search("M3x8 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X10": Pack("Amazon", _search("M3x10 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X12": Pack("Amazon", _search("M3x12 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ISO4762-M3X16": Pack("Amazon", _search("M3x16 socket head cap screw ISO 4762 A2 stainless"), 100),
    "ST-M2X10": Pack("Amazon", _search("M2x10 self tapping screw for plastic PT pan head"), 100),
}

_FACE = re.compile(r"(?:^|[\s(])([+\-−]?)\s*([xyz]) face\)?\s+down", re.I)


def plate_face(orientation: str, mesh=None) -> str:
    """The designer's build-plate face as an orientation label (``"-z face down"`` → ``"-Z"``). An unsigned
    axis (``"x face down"``) takes the sign with less overhang on ``mesh``. ``"auto"`` when the note names no
    axis face ("plate face down", "rod along the bed"): the library picks a stable, low-overhang face."""
    m = _FACE.search(orientation or "")
    if not m:
        return "auto"
    axis = m.group(2).upper()
    if m.group(1):
        return ("-" if m.group(1) in "-−" else "+") + axis
    if mesh is None:
        return "auto"
    from cadbuildr.fabrication.print3d.orient import orient

    tries = [(orient(mesh, f"{sg}{axis}"), f"{sg}{axis}") for sg in "-+"]
    return min(tries, key=lambda t: (round(t[0].overhang_mm2 / 5.0), -t[0].contact_mm2))[1]


def part_number(name: str) -> str:
    return name.split(" ", 1)[0]


def part_noun(name: str) -> str:
    """``"OD-0410 PLATE, LEG, DRIVE SIDE, LEFT THIGH"`` → ``"PLATE, LEG, DRIVE SIDE"`` (instance location dropped)."""
    rest = name.split(" ", 1)[1] if " " in name else name
    return re.sub(r", (LEFT|RIGHT) (HIP|THIGH|SHIN|FOOT)$", "", rest)


def _hex(rgb) -> str:
    return "#" + "".join(f"{round(float(c) * 255):02x}" for c in rgb[:3])


def _spec(src: Printed, color: str, inserts: int, quantity: int, mirror_of: str | None, mesh=None) -> PrintSpec:
    p = src.profile
    face = plate_face(p.orientation, mesh)
    return PrintSpec(
        material=p.material.name.split()[0],
        color=color,
        infill=float(p.infill),
        walls=int(p.perimeters),
        layer_height=float(p.layer_mm),
        quantity=quantity,
        mirror_of=mirror_of,
        orientation=face,
        supports="buildplate" if p.supports else "auto",
        inserts=(Insert("M3", inserts),) if inserts else (),
        notes=p.orientation,
    )


def assign_inserts(meshes: dict, printed_names: list[str], insert_names: list[str]) -> dict[str, list[str]]:
    """Printed part name → the insert part names it holds: each insert goes to the printed part whose surface is
    nearest to the insert's centre (the wall of the hole it is pressed into)."""
    import trimesh

    tms = {n: trimesh.Trimesh(Mesh.of(meshes[n]).vertices, Mesh.of(meshes[n]).triangles, process=False)
           for n in printed_names}
    boxes = {n: (t.bounds[0] - 5.0, t.bounds[1] + 5.0) for n, t in tms.items()}
    out: dict[str, list[str]] = {n: [] for n in printed_names}
    for ins in insert_names:
        c = Mesh.of(meshes[ins]).vertices.mean(axis=0)
        cand = [n for n, (lo, hi) in boxes.items() if np.all(c >= lo) and np.all(c <= hi)]
        if not cand:
            raise ValueError(f"insert {ins!r} at {np.round(c, 1).tolist()} is not near any printed part")
        d = {n: float(trimesh.proximity.closest_point(tms[n], [c])[1][0]) for n in cand}
        host = min(d, key=d.get)
        if d[host] > 4.0:
            raise ValueError(f"insert {ins!r}: nearest printed surface ({host}) is {d[host]:.1f} mm away")
        out[host].append(ins)
    return out


def print_items(meshes: dict, sources: dict, colors: dict[str, str]) -> list[PrintItem]:
    """One :class:`PrintItem` per printed part number, quantity = instances in the robot. Instances of one part
    number must be the same part (equal volume): a part number is one thing to print."""
    printed = [n for n, s in sources.items() if isinstance(s, Printed)]
    # a printed instance with no mesh means the dump is older than the design (base names that were renamed per
    # instance, like "OD-0410 PLATE, LEG, DRIVE SIDE" → "…, LEFT THIGH", are not instances)
    stale = [n for n in printed if n not in meshes and not any(o != n and o.startswith(n + ",") for o in printed)]
    if stale:
        raise ValueError(f"mesh dump has no mesh for {stale[:5]}: export it again (see README)")
    names = [n for n in printed if n in meshes]
    inserts = [n for n, s in sources.items() if isinstance(s, Purchased) and s.part_number == "HSI-M3-STD"
               and n in meshes]
    held = assign_inserts(meshes, names, inserts)
    by_pn: dict[str, list[str]] = {}
    for n in sorted(names):
        by_pn.setdefault(part_number(n), []).append(n)
    items = []
    for pn, inst in by_pn.items():
        vols = [Mesh.of(meshes[n]).volume for n in inst]
        if max(vols) - min(vols) > 0.01 * max(vols):
            raise ValueError(f"{pn}: instances differ in volume {np.round(vols, 0).tolist()}: give them their own PN")
        counts = {len(held[n]) for n in inst}
        if len(counts) != 1:
            raise ValueError(f"{pn}: instances hold different insert counts {sorted(counts)}")
        first = inst[0]
        mesh = Mesh.of(meshes[first])
        spec = _spec(sources[first], colors.get(first, ""), counts.pop(), len(inst), MIRRORS.get(pn), mesh)
        items.append(PrintItem(pn, part_noun(first), mesh, spec))
    for right, left in MIRRORS.items():
        r = next((i for i in items if i.part_number == right), None)
        lft = next((i for i in items if i.part_number == left), None)
        if r is None or lft is None:
            continue
        if not np.allclose(np.sort(r.mesh.extents), np.sort(lft.mesh.extents), atol=0.5) or \
                abs(r.mesh.volume - lft.mesh.volume) > 0.01 * lft.mesh.volume:
            raise ValueError(f"{right} is declared the mirror of {left} but their sizes differ")
    return items


def _vendor(src: Purchased) -> tuple[str, str]:
    """(vendor, url) from the library source string ``designation; mpn; vendor; url[; notes]``."""
    parts = [x.strip() for x in (src.source or "").split(";")]
    for i, x in enumerate(parts):
        if x.startswith("http"):
            v = parts[i - 1] if i else ""
            v = re.sub(r"\s*\(upstream BOM[^)]*\)", "", v)
            if i >= 2 and v == parts[1]:  # "maker; part number; url": no shop is named, so the maker is
                v = parts[0]
            return ("Link from the original parts list" if not v or v.lower().startswith("upstream bom") else v), x
    return "", ""


def _label(pn: str, name: str, src: Purchased) -> str:
    """The library designation when it describes the part, else the part's noun and PN (``"SCREW, ISO4762-M3X6
    (ISO 4762 A2)"``)."""
    des = (src.source or "").split(";")[0].strip()
    if len(des.split()) >= 3 and not des.lower().startswith(("iso ", "din ", "self-tapping", "ships with")):
        return des
    noun = name[len(pn):].strip().split(",")[0] or "PART"
    return f"{noun}, {pn}" + (f" ({des})" if des and des != _vendor(src)[0] else "")


def board_subpart(src: Purchased) -> bool:
    """A modelled sub-part of a bought board (``purchased._name_components``: header, chip, connector …), bought
    with the board, not on its own."""
    return (src.source or "").startswith("part of ")


def buy_items(sources: dict) -> tuple[list[BuyItem], dict[str, tuple[int, str]]]:
    """Purchased lines grouped by part number → (``BuyItem`` list, {included PN: (qty, comes with)})."""
    groups: dict[str, list[str]] = {}
    for n, s in sources.items():
        if isinstance(s, Purchased) and not board_subpart(s):
            groups.setdefault(s.part_number, []).append(n)
    items, included = [], {}
    for pn, names in sorted(groups.items()):
        s, qty = sources[names[0]], len(names)
        if pn in INCLUDED_WITH:
            included[pn] = (qty, INCLUDED_WITH[pn])
            continue
        label = _label(pn, names[0], s)
        pack = PACKS.get(pn)
        if pack is not None:
            price = pack.price if pack.price is not None else (
                round(s.price_usd * pack.size, 2) if s.price_usd is not None else None)
            v = VendorRef(pack.vendor, url=pack.url, unit_cost=price, currency="USD", pack_size=pack.size)
            note = f"pack of {pack.size}" + (" at the library unit price" if pack.price is None else "")
        else:
            vendor, url = _vendor(s)
            if not vendor:
                raise ValueError(f"{pn}: no vendor in the library data and no PACKS entry ({s.source!r})")
            v = VendorRef(vendor, url=url or None, unit_cost=s.price_usd,
                          currency="USD" if s.price_usd is not None else None)
            note = ""
        verify = "; ".join(s.verify)
        items.append(BuyItem(pn, label, qty, v, mpn=pn, mass_kg=s.mass_g / 1000.0,
                             notes="; ".join(x for x in (note, verify) if x)))
    return items, included


def order_inputs(meshes: dict, sources: dict, colors: dict[str, str] | None = None):
    """(printed ``PrintItem`` list, purchased ``BuyItem`` list, included-with lines) for one robot."""
    return print_items(meshes, sources, colors or {}), *buy_items(sources)


def colors_from_dump(dump: dict) -> dict[str, str]:
    """Part name → filament colour name from the mesh dump's paint colours."""
    out = {}
    for p in dump.get("parts", []):
        c = p.get("color")
        if c is not None:
            out[p["name"]] = FILAMENT_COLOR.get(_hex(c), "")
    return out
