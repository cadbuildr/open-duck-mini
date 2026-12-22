"""Body electronics and the battery bay, at the upstream positions.

Body (on the upper trunk frame): the bus-servo driver board (Waveshare Bus Servo Adapter A) on four standoffs
above the frame floor and the BNO055 IMU under it. Battery bay (inside the back shell): 2 x 18650 in series in a
2-cell holder, the 2S BMS and the USB-C charger on its side, the power switch through the back shell's top, all
carried by a printed bulkhead screwed to the back shell. Every bought part is a CADbuildr library part."""

from __future__ import annotations

from cadbuildr.motion import geom
from cadbuildr.motion.fasteners import Site

from open_duck import purchased as buy
from open_duck.features import box, insert_boss, new_part, place_local
from open_duck.purchased import lib
from open_duck.params import BODY, COLOR, FDM
from open_duck.sources import PLA15, bought, printed
from open_duck.trunk import _octagon

# ------------------------------------------------------------------------------------------ body electronics
DRIVER = ((-105.5, -16.51, 58.79), (-63.48, 16.51, 60.39))  # upstream board.stl in the trunk (42 x 33 x 1.6)
DRIVER_C = ((DRIVER[0][0] + DRIVER[1][0]) / 2, 0.0)
# board placements (x, z axes) and their mounting holes, read from the boards' library models
DRIVER_AXES = ((1, 0, 0), (0, 0, 1))
IMU_AXES = ((0, 1, 0), (0, 0, -1))
IMU = ((-97.11, -13.5, 41.79), (-77.11, 13.5, 44.79))  # BNO055 breakout, under the frame floor, components down
IMU_C = (-87.11, 0.0)


def _holes():
    import cadbuildr.electronics as E

    from open_duck.features import board_holes

    return (board_holes(E.BusServoAdapter(), DRIVER_C, *DRIVER_AXES),  # Waveshare Bus Servo Adapter (A)
            board_holes(E.BNO055Breakout(), IMU_C, *IMU_AXES))  # Adafruit 2472, long side along y


DRIVER_HOLES, IMU_HOLES = _holes()
FLOOR_TOP = 55.79  # top of the upper trunk frame's rear deck (trunk.DECK): the driver standoffs start here


def body_electronics():
    import cadbuildr.electronics as E

    drv = lib(E.BusServoAdapter(), "WS-BSA-A", "BOARD, SERVO DRIVER")
    imu = lib(E.BNO055Breakout(), "ADA-2472", "BOARD, IMU")
    return [place_local(drv, (DRIVER_C[0], DRIVER_C[1], DRIVER[0][2]), *DRIVER_AXES),
            place_local(imu, (IMU_C[0], IMU_C[1], IMU[1][2]), *IMU_AXES)]


def standoffs(frame):
    """Driver standoffs on the frame floor and IMU pads under it (called by trunk.frame_upper's caller)."""
    for x, y in DRIVER_HOLES:
        geom.cyl(frame, (x, y, 0), 2, 3.0, FLOOR_TOP - 0.01, DRIVER[0][2])
        geom.cyl(frame, (x, y, 0), 2, 1.1, DRIVER[0][2] - 6.0, DRIVER[0][2] + 0.1, cut=True)  # M2.5 self-tapping
    for x, y in IMU_HOLES:
        geom.cyl(frame, (x, y, 0), 2, 1.1, IMU[1][2] - 0.1, IMU[1][2] + 5.0, cut=True)  # M2.5 self-tapping


def body_fasteners():
    from cadbuildr.motion.fasteners import place_screw
    from cadbuildr.stdlib.fasteners.screws_and_bolts.din912_part import DIN912Screw

    out = []
    for k, (x, y) in enumerate(DRIVER_HOLES):
        n = bought(f"ISO4762-M2P5X6 SCREW, SERVO DRIVER, {k + 1}", "ISO4762-M2P5X6", 0.3, 0.05, "ISO 4762 A2")
        site = Site((x, y, DRIVER[0][2] + 1.6), (0, 0, -1))
        out.append(buy.register(place_screw(lambda: DIN912Screw("M2.5", 6, with_thread=False), site, n), "screw",
                                site.seat, site.direction, 6, 1.25))
    for k, (x, y) in enumerate(IMU_HOLES):
        n = bought(f"ISO4762-M2P5X6 SCREW, IMU, {k + 1}", "ISO4762-M2P5X6", 0.3, 0.05, "ISO 4762 A2")
        site = Site((x, y, IMU[1][2] - 1.6), (0, 0, 1))
        out.append(buy.register(place_screw(lambda: DIN912Screw("M2.5", 6, with_thread=False), site, n), "screw",
                                site.seat, site.direction, 6, 1.25))
    return out


# ------------------------------------------------------------------------------------------ battery bay
HOLDER = ((-139.62, -20.5, -5.49), (-119.62, 20.5, 70.51))  # upstream envelope; library holder floor on +x
HOLDER_C = (HOLDER[1][0], 0.0, (HOLDER[0][2] + HOLDER[1][2]) / 2)  # floor underside centre
CELL_X = HOLDER_C[0] - 10.8  # WiredCellHolder cell_n anchors: axis 10.8 above the floor, y ±9.7, from x -32.6
CELL_Y = (-9.78, 9.78)  # WiredCellHolder cell_1/2 anchors
CELL_Z0 = HOLDER_C[2] - 32.6
BULK_X = (-117.0, -114.0)
BULK_SCREWS = tuple((s, z) for s in (-1, 1) for z in (15.0, 65.0))  # through the back shell's side walls
BULK_BOSS_Y = (44.0, BODY["half_w"] - BODY["wall"] - 0.3)  # 44 … 51.7
HOLDER_SCREWS = tuple((0.0, HOLDER_C[2] + d) for d in (-25.0, 25.0))  # WiredCellHolder mount_1/2 (pitch 50)
HOLDER_FLOOR = 1.5
SWITCH = ((-132.99, -3.68, 83.78), (-114.56, 3.68, 103.33))
# PanelSlideSwitch centre, its long axis (ears ±9.5, knob travel) across the body: under the back shell's full-height
# band (x −125 … −114), behind the bulkhead (x −117)
SWITCH_X = -120.9
SWITCH_CUT = ((SWITCH_X - 3.0, -7.0, 95.0), (SWITCH_X + 3.0, 7.0, BODY["z_top"] + 1.0))  # knob slot


def cells():
    from cadbuildr.electronics.batteries.cells import CylindricalCell

    out = []
    for k, y in enumerate(CELL_Y):
        c = lib(CylindricalCell("Molicel INR18650-P30B"), "INR18650-P30B", "CELL, BATTERY", str(k + 1))
        up = (0, 0, 1) if k == 0 else (0, 0, -1)  # series pack: cells alternate
        out.append(place_local(c, (CELL_X, y, CELL_Z0 if k == 0 else CELL_Z0 + 65.2), (1, 0, 0), up))
    return out


def holder():
    """2 x 18650 wired holder, floor against the bulkhead's standoffs (cells toward the back), long side vertical."""
    from cadbuildr.electronics.batteries.holders import WiredCellHolder

    try:
        h = WiredCellHolder("2 x 18650 series", with_cells=False)
    except TypeError:
        h = WiredCellHolder("2 x 18650 series")
    lib(h, "PRT-12900", "HOLDER, BATTERY")
    return place_local(h, HOLDER_C, (0, 0, 1), (-1, 0, 0))


def bulkhead():
    p = new_part("OD-0801 BULKHEAD, BATTERY BAY")
    geom.prism(p, 0, _octagon(BODY["wall"] + 0.3), *BULK_X)
    box(p, (BULK_X[0] - 0.1, -10.0, 80.0), (BULK_X[1] + 0.1, 10.0, 96.0), cut=True, r=3.0)  # harness pass
    for s, z in BULK_SCREWS:
        y0, y1 = sorted((s * BULK_BOSS_Y[0], s * BULK_BOSS_Y[1]))
        box(p, (BULK_X[0] - 5.0, y0, z - 5.0), (BULK_X[1], y1, z + 5.0))
        insert_boss(p, (BULK_X[0] - 1.0, 0, z), 1, s * BULK_BOSS_Y[1], s * BULK_BOSS_Y[0])
    for y, z in HOLDER_SCREWS:  # standoffs to the holder floor, an insert from the holder side
        geom.cyl(p, (0, y, z), 0, 3.5, HOLDER[1][0], BULK_X[1] + 1.2)
        insert_boss(p, (HOLDER[1][0], y, z), 0, HOLDER[1][0], HOLDER[1][0] + 5.7)
    printed(p.name.value, PLA15, orientation="x face down")
    return p


def bay_fasteners():
    out = []
    for k, (s, z) in enumerate(BULK_SCREWS):
        y = s * BODY["half_w"]
        out.append(buy.screw_m3(Site((BULK_X[0] - 1.0, y, z), (0, -s, 0)), 8, f"BULKHEAD, {k + 1}"))
        out.append(buy.insert_m3((BULK_X[0] - 1.0, s * BULK_BOSS_Y[1], z), (0, -s, 0), f"BULKHEAD, {k + 1}"))
    for k, (y, z) in enumerate(HOLDER_SCREWS):  # from inside the holder (before the cells), through its floor
        out.append(buy.screw_m3(Site((HOLDER[1][0] - HOLDER_FLOOR, y, z), (1, 0, 0)), 6, f"BATTERY HOLDER, {k + 1}"))
        out.append(buy.insert_m3((HOLDER[1][0], y, z), (1, 0, 0), f"BATTERY HOLDER, {k + 1}"))
    return out


def bay_electronics():
    """BMS and charger on the holder's −y side (boards facing −y), the power switch under the back shell's top."""
    import cadbuildr.electronics as E

    bms = lib(E.BMSBoard("2S 20A (Open Duck)"), "BMS-2S-20A", "BOARD, BMS")
    chg = lib(E.USBCCharger(), "CHG-USBC-2S", "BOARD, CHARGER")
    sw = lib(E.PanelSlideSwitch(), "SW-SLIDE", "SWITCH, POWER")
    return [place_local(bms, (-126.3, -24.9, 18.86), (0, 0, 1), (0, -1, 0)),
            place_local(chg, (-126.3, -25.7, 58.26), (0, 0, -1), (0, -1, 0)),
            place_local(sw, (SWITCH_X, 0.0, BODY["z_top"] - BODY["wall"]), (0, 1, 0),
                        (0, 0, 1))]


def back_shell_cuts(back_shell):
    """Holes the bay needs in the back shell: bulkhead screws (sides) and the power switch (top)."""
    for s, z in BULK_SCREWS:
        y0, y1 = sorted((s * (BODY["half_w"] - BODY["wall"] - 0.5), s * (BODY["half_w"] + 0.5)))
        geom.cyl(back_shell, (BULK_X[0] - 1.0, 0, z), 1, FDM["m3_clear"] / 2, y0, y1, cut=True)
    box(back_shell, SWITCH_CUT[0], SWITCH_CUT[1], cut=True)
