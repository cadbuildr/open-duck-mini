"""Where every part comes from: print profiles for made parts, vendor data for purchased parts.

``SOURCES`` (part name → ``Printed`` / ``Purchased``) is filled while the robot's link factories run, so the
review, the BOM and the MJCF masses all read the same declarations. Print settings follow upstream
``docs/print_guide.md``: PLA 15 % infill, TPU 40 % for the foot pads.
"""

from __future__ import annotations

from dataclasses import dataclass

from cadbuildr.motion.massprops import Printed, Purchased


@dataclass(frozen=True)
class Material:
    name: str
    density_g_cm3: float
    price_usd_kg: float


@dataclass(frozen=True)
class PrintProfile:
    name: str
    material: Material
    infill: float  # 0..1
    perimeters: int = 3
    layer_mm: float = 0.2
    nozzle_mm: float = 0.4
    orientation: str = ""  # build-plate face, e.g. "-z" (world −z face down)
    supports: bool = False

    def mass_g(self, volume_mm3: float, area_mm2: float) -> float:
        shell = min(volume_mm3, area_mm2 * self.perimeters * self.nozzle_mm * 0.5)  # skin counted on both sides
        return (shell + self.infill * (volume_mm3 - shell)) * self.material.density_g_cm3 / 1000.0

    def slicer_summary(self) -> str:
        sup = "supports" if self.supports else "no supports"
        return (f"{self.material.name}, {self.layer_mm} mm layers, {self.perimeters} perimeters, "
                f"{round(self.infill * 100)}% infill, {sup}" + (f", {self.orientation} on the plate" if self.orientation else ""))


PLA = Material("PLA", 1.24, 20.0)
TPU = Material("TPU 95A", 1.21, 35.0)
PLA15 = PrintProfile("PLA 15%", PLA, 0.15)
TPU40 = PrintProfile("TPU 40%", TPU, 0.40, perimeters=2)

SOURCES: dict[str, Printed | Purchased] = {}
STANDINS: dict[str, str] = {}  # part name → why it is a stand-in


def printed(name: str, profile: PrintProfile = PLA15, orientation: str = "", supports: bool = False) -> str:
    prof = profile if not (orientation or supports) else PrintProfile(
        profile.name, profile.material, profile.infill, profile.perimeters, profile.layer_mm, profile.nozzle_mm,
        orientation, supports)
    SOURCES[name] = Printed(prof)
    return name


def bought(name: str, pn: str, mass_g: float, price_usd: float | None, source: str = "", verify: tuple[str, ...] = (),
           standin: str = "") -> str:
    SOURCES[name] = Purchased(pn, mass_g, price_usd, source, verify)
    if standin:
        STANDINS[name] = standin
    return name
