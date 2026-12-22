"""The Open Duck Mini v2 as a ``cadbuildr.motion.Robot``: links in rest-pose world coordinates (upstream URDF
frame: x forward, y left, z up, mm, origin on the hip-roll axes' height), upstream joints and soft limits, and
BOM-shaped subassemblies.

Tree::

    OD-0000 ROBOT, OPEN DUCK MINI
      trunk (base): frames, hip-yaw + neck-pitch servos, hip bearings
      OD-0110 BODY SHELL ASSEMBLY · OD-0700 ELECTRONICS ASSEMBLY, BODY · OD-0800 BATTERY PACK ASSEMBLY
      OD-0200/0300 LEG ASSEMBLY > THIGH > SHIN > FOOT (LEFT / RIGHT)
      OD-0500 NECK ASSEMBLY > OD-0600 HEAD ASSEMBLY > OD-0650 ELECTRONICS ASSEMBLY, HEAD
"""

from __future__ import annotations

from cadbuildr.motion import Joint, Link, Robot

from open_duck import electronics as el
from open_duck import head as hd
from open_duck import leg as lg
from open_duck import neck as nk
from open_duck import purchased as buy
from open_duck import trunk as tr
from open_duck.params import JOINTS, RIGHT_LEG_DY, SERVOS, SIDE
from open_duck.sources import SOURCES, STANDINS

STS_TORQUE_NM = 1.91  # 19.5 kg·cm at 7.4 V
STS_SPEED = 4.7  # rad/s (0.222 s / 60° at 7.4 V)
SG90_TORQUE_NM = 0.18
SG90_SPEED = 10.0
HIP_DY = -70.0  # the right hip yoke is the left one translated


def _rename(parts, suffix: str, prefix: str = "OD-04"):
    """Common leg parts (``OD-04xx``) get the instance's location so names stay unique; same part number."""
    for p in parts:
        n = p.name.value
        if n.startswith(prefix) and not n.endswith(suffix):
            new = f"{n}, {suffix}"
            if n in SOURCES:
                SOURCES[new] = SOURCES[n]
                if n in STANDINS:
                    STANDINS[new] = STANDINS[n]
            p.name.value = new
    return parts


def _plain(objs):
    """Drop the library provenance stamps (``LibraryRef``): the pinned kernel and the Prototype viewer have no
    handler for them yet; the geometry is inline either way."""
    stack = list(objs)
    while stack:
        o = stack.pop()
        o.__dict__.pop("_library_ref", None)
        stack.extend(getattr(o, "components", None) or [])
    return objs


def _anchor_names(part):
    return {a.name.value for a in (getattr(part, "anchors", None) or [])}


def _order(parts):
    """``Robot.build`` ties every extra part to the link's first part with anchors named ``mount_{i}``; library
    parts that already carry ``mount_k`` anchors (STS3215 mounting holes, PCB holes) would be tied by those
    instead. Order the parts so the part in slot i+1 never owns ``mount_{i}``: plain
    parts first, then a small backtracking search."""
    plain = [p for p in parts if not any(n.startswith("mount_") for n in _anchor_names(p))]
    cands = plain + [p for p in parts if p not in plain]

    def place(out, pool):
        if not pool:
            return out
        i = len(out) - 1
        for q in pool:
            if (out or q in plain) and (not out or f"mount_{i}" not in _anchor_names(q)):
                r = place(out + [q], [x for x in pool if x is not q])
                if r is not None:
                    return r
        return None

    out = place([], cands)
    if out is None:
        raise RuntimeError(f"anchor clash: no part order avoids mount_<i> in {[p.name.value for p in parts]}")
    return out


def _link(name, make, **kw):
    return Link(name, lambda: _order(_plain(make())), **kw)


def _leg_links(side: str):
    L = SIDE[side]
    sv = lambda n: SERVOS[f"{'left' if side == 'l' else 'right'}_{n}"]  # noqa: E731
    dy = 0.0 if side == "l" else RIGHT_LEG_DY
    hip_dy = 0.0 if side == "l" else HIP_DY
    left = lambda n: SERVOS[f"left_{n}"]  # noqa: E731

    def hip():
        ps = lg._shift([lg.hip_upper(), lg.hip_lower()] + lg.hip_fasteners(L), hip_dy)
        ps += [buy.horn(sv("hip_yaw"), f"HIP YAW, {L}"), buy.sts3215(sv("hip_roll"), f"HIP ROLL, {L}")]
        return _rename(ps, f"{L} HIP")

    def pelvis():
        return [lg.pelvis(side)] + lg.pelvis_fasteners(side) + [
            buy.horn(sv("hip_roll"), f"HIP ROLL, {L}"), buy.horn(sv("hip_roll"), f"HIP ROLL, {L}", idler=True),
            buy.sts3215(sv("hip_pitch"), f"HIP PITCH, {L}")]

    def thigh():
        ps = lg._shift(lg.segment_plates(left("hip_pitch"), left("knee")) + [lg.spacer(left("hip_pitch"))]
                       + lg.segment_fasteners(left("hip_pitch"), left("knee"), f"THIGH, {L}")
                       + [lg.thigh_cover(side)], dy)
        ps += [buy.horn(sv("hip_pitch"), f"HIP PITCH, {L}"), buy.horn(sv("hip_pitch"), f"HIP PITCH, {L}", idler=True),
               buy.sts3215(sv("knee"), f"KNEE, {L}")]
        return _rename(ps, f"{L} THIGH")

    def shin():
        ps = lg._shift(lg.segment_plates(left("knee"), left("ankle")) + [lg.spacer(left("knee"))]
                       + lg.segment_fasteners(left("knee"), left("ankle"), f"SHIN, {L}"), dy)
        ps += [buy.horn(sv("knee"), f"KNEE, {L}"), buy.horn(sv("knee"), f"KNEE, {L}", idler=True),
               buy.sts3215(sv("ankle"), f"ANKLE, {L}")]
        return _rename(ps, f"{L} SHIN")

    def foot():
        ps = lg._shift(list(lg.foot_parts()) + lg.foot_fasteners(L) + [lg.foot_switch(L)], dy)
        ps += [buy.horn(sv("ankle"), f"ANKLE, {L}"), buy.horn(sv("ankle"), f"ANKLE, {L}", idler=True)]
        return _rename(ps, f"{L} FOOT")

    contacts = [(x, y + dy, z) for x, y, z in lg.FOOT_CONTACTS]
    links = [_link(f"hip_{side}", hip), _link(f"pelvis_{side}", pelvis), _link(f"thigh_{side}", thigh),
             _link(f"shin_{side}", shin), _link(f"foot_{side}", foot, contacts=contacts)]
    chain = (("hip_yaw", "trunk", f"hip_{side}"), ("hip_roll", f"hip_{side}", f"pelvis_{side}"),
             ("hip_pitch", f"pelvis_{side}", f"thigh_{side}"), ("knee", f"thigh_{side}", f"shin_{side}"),
             ("ankle", f"shin_{side}", f"foot_{side}"))
    joints = []
    for n, par, ch in chain:
        j = JOINTS[f"{'left' if side == 'l' else 'right'}_{n}"]
        joints.append(Joint(f"{'left' if side == 'l' else 'right'}_{n}", par, ch, j.origin, j.axis, limits=j.limits,
                            actuator="STS3215-C001", max_torque_nm=STS_TORQUE_NM, max_velocity=STS_SPEED))
    return links, joints


def _trunk():
    lower, upper = tr.frame_lower(), tr.frame_upper()
    el.standoffs(upper)
    return [lower, upper] + tr.frame_purchased() + tr.frame_fasteners()


def _shells():
    ps = tr.shells()
    el.back_shell_cuts(ps[3])
    return ps + tr.shell_fasteners()


def _head():
    return [hd.shell(), hd.roll_bracket()] + hd.roll_fasteners() + hd.head_purchased()


def _antenna_mount(side):
    return lambda: [hd.antenna_cradle(side), hd.sg90(side)] + hd.antenna_fasteners(side)


def _rev(name, parent, child, actuator="STS3215-C001"):
    j = JOINTS[name]
    t, v = (STS_TORQUE_NM, STS_SPEED) if actuator == "STS3215-C001" else (SG90_TORQUE_NM, SG90_SPEED)
    return Joint(name, parent, child, j.origin, j.axis, limits=j.limits, actuator=actuator, max_torque_nm=t,
                 max_velocity=v)


def _fixed(name, parent, child):
    return Joint(name, parent, child, (0.0, 0.0, 0.0), kind="fixed")


def build_robot() -> Robot:
    SOURCES.clear()
    STANDINS.clear()
    r = Robot("OD-0000 ROBOT, OPEN DUCK MINI", _link("trunk", _trunk))
    r.add(_link("shells", _shells), _fixed("shells_mount", "trunk", "shells"))
    r.add(_link("body_electronics", lambda: el.body_electronics() + el.body_fasteners()),
          _fixed("body_electronics_mount", "trunk", "body_electronics"))
    r.add(_link("battery", lambda: el.cells() + [el.holder(), el.bulkhead()] + el.bay_fasteners() + el.bay_electronics()),
          _fixed("battery_mount", "shells", "battery"))
    r.group("OD-0110 BODY SHELL ASSEMBLY", ["shells"])
    r.group("OD-0700 ELECTRONICS ASSEMBLY, BODY", ["body_electronics"])
    r.group("OD-0800 BATTERY PACK ASSEMBLY", ["battery"])
    for side, pn in (("l", "OD-02"), ("r", "OD-03")):
        links, joints = _leg_links(side)
        for link, j in zip(links, joints):
            r.add(link, j)
        L = SIDE[side]
        r.group(f"{pn}00 LEG ASSEMBLY, {L}", [f"hip_{side}", f"pelvis_{side}"])
        r.group(f"{pn}10 THIGH ASSEMBLY, {L}", [f"thigh_{side}"])
        r.group(f"{pn}20 SHIN ASSEMBLY, {L}", [f"shin_{side}"])
        r.group(f"{pn}30 FOOT ASSEMBLY, {L}", [f"foot_{side}"])
    r.add(_link("neck", lambda: nk.neck_plates() + nk.neck_fasteners() + nk.neck_purchased()),
          _rev("neck_pitch", "trunk", "neck"))
    r.add(_link("pitch_to_yaw", lambda: [nk.pitch_to_yaw()] + nk.pitch_to_yaw_fasteners() + nk.pitch_to_yaw_purchased()),
          _rev("head_pitch", "neck", "pitch_to_yaw"))
    r.add(_link("head_yoke", lambda: [hd.yoke()] + hd.yoke_fasteners() + hd.yoke_purchased()),
          _rev("head_yaw", "pitch_to_yaw", "head_yoke"))
    r.add(_link("head", _head), _rev("head_roll", "head_yoke", "head"))
    split = (("head_electronics", ("ADA-", "RPI-", "OV5647", "UBEC")), ("head_eyes", ("ACRYLIC", "LED-")))
    for ln, pns in split:
        if ln == "head_electronics":
            r.add(_link(ln, lambda pns=pns: [p for p in hd.head_electronics() if p.name.value.startswith(pns)] + hd.head_electronics_fasteners()),
                  _fixed(f"{ln}_mount", "head", ln))
        else:
            r.add(_link(ln, lambda pns=pns: [p for p in hd.head_electronics() if p.name.value.startswith(pns)]),
                  _fixed(f"{ln}_mount", "head", ln))
    for side, n, L in (("l", "left", "LEFT"), ("r", "right", "RIGHT")):
        r.add(_link(f"antenna_mount_{side}", _antenna_mount(side)), _fixed(f"antenna_mount_{side}", "head", f"antenna_mount_{side}"))
        r.add(_link(f"antenna_{side}", lambda s=side: [hd.antenna_holder(s), hd.antenna(s)]),
              _rev(f"{n}_antenna", f"antenna_mount_{side}", f"antenna_{side}", "TowerPro SG90"))
    r.group("OD-0500 NECK ASSEMBLY", ["neck", "pitch_to_yaw"])
    r.group("OD-0600 HEAD ASSEMBLY", ["head_yoke", "head"])
    r.group("OD-0620 ANTENNA ASSEMBLY, LEFT", ["antenna_mount_l", "antenna_l"])
    r.group("OD-0630 ANTENNA ASSEMBLY, RIGHT", ["antenna_mount_r", "antenna_r"])
    r.group("OD-0650 ELECTRONICS ASSEMBLY, HEAD", ["head_electronics"])
    r.group("OD-0660 EYE ASSEMBLY", ["head_eyes"])
    return r


def sources() -> dict:
    """Part name → Printed / Purchased, filled by the last ``build`` (build first)."""
    return dict(SOURCES)
