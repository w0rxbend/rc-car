"""Whole-car assembly of the real parts, plus envelopes for the bought ones. Car frame, see params.py."""
import math

from . import chassis, corner, params as p, suspension as sus
from .corner import block, cyl, turn, vcyl
from .suspension import xcyl

PRINTED = {**corner.PRINTED, **sus.PRINTED, **chassis.PRINTED}
PRINT_POSE = {**corner.PRINT_POSE, **sus.PRINT_POSE, **chassis.PRINT_POSE}
MATERIAL = {**corner.MATERIAL, **sus.MATERIAL, **chassis.MATERIAL}
QTY = {**corner.QTY, **sus.QTY, **chassis.QTY}
# Printed for testing only; not on the car.
FIXTURES = ("bench_fork", "coupon_screw", "coupon_bushing", "coupon_pivot", "coupon_spring", "coupon_saver")

# Electronics envelopes by name; anything else keeps the colour given by its module.
BOUGHT_COLOUR = {"battery": "black", "esp32": "pcb", "driver_1": "pcb", "driver_2": "pcb", "bms": "pcb", "buck_1": "module",
                 "buck_2": "module", "battery_wires_front": "orange", "battery_wires_rear": "orange", "capacitor": "metal",
                 "fuse": "module", "switch": "black"}

M3_CORE, M2_CORE = 2.5, 1.5     # shanks are drawn at core diameter, so they fit the pilot holes
M2_HEAD = (3.8, 1.6)


# --- Screws ---------------------------------------------------------------------

def _screw(length, axis, seat, at, core=M3_CORE, head=(p.M3_HEAD_D, p.M3_HEAD_H)):
    """axis: 'x', 'y' or 'z' with a sign = direction from head to tip. seat = position on that axis."""
    sign, ax = (-1 if axis[0] == "-" else 1), axis[-1]
    tip, top = sorted((seat, seat + sign * length)), sorted((seat, seat - sign * head[1]))
    make = {"x": lambda d, r: xcyl(d, *r, *at), "y": lambda d, r: cyl(d, *r, x=at[0], z=at[1]),
            "z": lambda d, r: vcyl(d, *at, *r)}[ax]
    return make(core, tip).union(make(head[0], top))


def _wheel_screws():
    """Corner frame: (name, solid)."""
    cap = p.BRG_Y1 + p.CAP_T
    out = [(f"screw_M2x8_cap{i}", _screw(8, "-y", cap, (0, z), M2_CORE, M2_HEAD))
           for i, z in enumerate((p.CAP_SCREW_Z, -p.CAP_SCREW_Z))]
    seat = p.HOUSING_Y1 + p.PLATE_T
    return out + [(f"screw_M3x12_plate{i}", turn(_screw(12, "-y", seat, (p.PLATE_SCREW_R, 0)), a))
                  for i, a in enumerate(corner.SCREW_DEG)]


def screws(bump=0.0, rack=0.0):
    """Every screw of one axle, in the axle frame: [(name, solid)]."""
    out = []
    for side, tag in ((1, "left"), (-1, "right")):
        pose = sus.solve_pose(bump, side * rack)

        def add(name, s):
            out.append((f"{tag}/{name}", s))
        for n, s in _wheel_screws():
            add(n, sus.place_corner(s, pose, side))
        ax, ay = p.STEER_ARM
        # The right upright is turned over, so its tie rod screw enters from the other end of the hole.
        z = p.TIE_OUTER[2] + p.TIE_EYE_T / 2
        add("screw_M3x12_tie_outer", sus.place_corner(_screw(12, f"{'-' if side > 0 else ''}z", side * z, (ax, ay)),
                                                      pose, side))
        x, y, z = p.TIE_INNER
        add("screw_M3x12_tie_inner", _screw(12, "-z", z + p.TIE_EYE_T / 2, (x, side * y)).translate((0, rack, 0)))
        for i, s in enumerate((1, -1)):
            k = _screw(12, f"{'-' if s > 0 else ''}z", s * p.HUB_FORK_Z[1], (0, p.PIVOT_Y))
            add(f"screw_M3x12_kingpin{i}", sus.place_hub(k, pose, side))
        for n, inner, outer in (("lower", p.LOWER_INNER, p.LOWER_OUTER), ("upper", p.UPPER_INNER, p.UPPER_OUTER)):
            k = sus.rot_x(_screw(30, "x", -p.EAR_X[1], outer), pose[n + "_deg"], *inner)
            add(f"screw_M3x30_{n}_pin", sus.mirrored(k) if side < 0 else k)
        seat = -p.SHOCK_LUG_GAP / 2 - p.SHOCK_LUG_T
        k = sus.rot_x(_screw(20, "x", seat, p.SHOCK_LOWER), pose["lower_deg"], *p.LOWER_INNER)
        add("screw_M3x20_shock_lower", sus.mirrored(k) if side < 0 else k)
        y, z = p.SHOCK_UPPER
        add("screw_M3x20_shock_upper", _screw(20, "x", seat, (side * y, z)))
    sink, (dx, dy) = chassis.HEAD_SINK, chassis.DECK_SCREW
    for i, (sx, sy) in enumerate(((1, 1), (1, -1), (-1, 1), (-1, -1))):
        out.append((f"screw_M3x12_deck{i}", _screw(12, "-z", chassis.DECK_Z1 - sink, (sx * dx, sy * dy))))
    for i, s in enumerate((1, -1)):
        out.append((f"screw_M3x12_skid{i}", _screw(12, "z", p.MODULE_BOTTOM_Z - p.SKID_T + sink, (s * dx, 0))))
        out.append((f"screw_M3x12_lid{i}", _screw(12, "-z", chassis.LID_SEAT_Z,
                                                  (chassis.LID_X, s * chassis.LID_SCREW_Y))))
    out.append(("screw_M3x12_lock", _screw(12, "z", p.MODULE_BOTTOM_Z + sink, (chassis.LOCK_X, 0))))
    return out


# --- Assembly -------------------------------------------------------------------

def _esp32(env):
    """Board, antenna module and two USB-C ports, inside the envelope; the ports face the slot in the tub."""
    b = env.val().BoundingBox()
    zb, x = b.zmin + 5.5, (b.xmin + b.xmax) / 2
    pcb = block((b.xmin, b.xmax), (b.ymin, b.ymax - 5), (zb, zb + 1.6))
    for y0 in (b.xmin + .6, b.xmax - 3.1):      # pin headers
        pcb = pcb.union(block((y0, y0 + 2.5), (b.ymin + 4, b.ymax - 9), (b.zmin, zb + .1)))
    can = block((x - 9, x + 9), (b.ymax - 25, b.ymax - 6), (zb + 1.6, zb + 4.8))
    usb = None
    for dx in (-6.5, 6.5):
        u = block((x + dx - 4.5, x + dx + 4.5), (b.ymin, b.ymin + 7.3), (zb + 1.6, zb + 4.8)).edges("|Y").fillet(1.4)
        usb = u if usb is None else usb.union(u)
    ant = block((x - 9, x + 9), (b.ymax - 6, b.ymax), (zb + 1.6, zb + 2.4))
    return [("esp32", "pcb", pcb.union(ant)), ("esp32_module", "metal", can), ("esp32_usb", "metal", usb)]


def _battery():
    """Open-top holder with four cells, inside the nominal holder envelope."""
    (bx, by, bz), z0 = p.BATTERY, chassis.FLOOR_Z
    d = 18.4
    tray = block((-bx / 2, bx / 2), (-by / 2, by / 2), (z0, z0 + 15.0))
    zc, cells, slots = z0 + bz - d / 2, None, None
    for y in p.BATTERY_CELL_Y:
        c = xcyl(d, -32.5, 32.5, y, zc)
        s = xcyl(d + .4, -37.5, 37.5, y, zc)
        cells = c if cells is None else cells.union(c)
        slots = s if slots is None else slots.union(s)
    return [("battery_holder", "black", tray.cut(slots)), ("cells", "cell", cells)]


def build(bump=0.0, rack=0.0, rear_bump=None, shell=True, bought=True, detail=True):
    """[(name, colour, shape)] in the car frame. rack = -7.8 steers 25 deg to the left.

    detail=False keeps the plain electronics envelopes, for interference checks.
    """
    out = []
    swap = {"left": "right", "right": "left"}
    for end in ("front", "rear"):
        b, r = (bump, rack) if end == "front" else (bump if rear_bump is None else rear_bump, 0.0)
        items = [(n, c, s) for n, c, s in sus.axle(end, b, r)]
        items += [(n, chassis.MATERIAL[n][1], chassis.PRINTED[n]()) for n in chassis.axle_parts(end)]
        if bought:
            items += [(n, "screw", s) for n, s in screws(b, r)]
        else:
            items = [i for i in items if i[0].split("/")[-1] not in ("motor", "servo")]
        for n, c, s in items:
            head, _, tail = n.partition("/")
            if end == "rear" and tail:          # the turned axle swaps its sides
                n = f"{swap[head]}/{tail}"
            out.append((f"{end}/{n}", c, chassis.to_axle(s, end)))
    out += [(n, chassis.MATERIAL[n][1], f()) for n, f in chassis.PRINTED.items()
            if n not in chassis.AXLE_PARTS and (shell or n != "shell")]
    for n, _, s in chassis.electronics() if bought else ():
        if detail and n in ("battery", "esp32"):
            out += _battery() if n == "battery" else _esp32(s)
        elif not (detail and n.startswith("battery_wires")):    # an envelope, not a part
            out.append((n, BOUGHT_COLOUR[n], s))
    return out


def base(name):
    return name.split("/")[-1]


# --- Exploded view ----------------------------------------------------------------

_WHEEL_OUT = {"upright": 28, "motor": 46, "bushing": 60, "motor_cap": 70, "coupler": 84, "tire": 112, "rim": 146,
              "drive_plate": 180, "rim_ring": 206}
_CENTRE = {"shell": 118, "battery_strap": 84, "cells": 60, "battery_holder": 38, "signal_sled": 34, "driver_1": 34,
           "driver_2": 34, "esp32": 58, "esp32_module": 58, "esp32_usb": 58, "tub": 0}
_AXLE = {"axle_module": (0, 0), "skid_plate": (0, -34), "shock_deck": (0, 66), "servo": (0, 104),
         "servo_lid": (0, 132), "toe_lid": (0, 104), "bumper": (44, 0), "horn_adapter": (0, 50), "peg_carrier": (0, 40), "rack": (0, 24),
         "saver_spring": (0, 32)}
_ARMS = {"c_hub": (58, 0), "lower_arm": (32, -16), "upper_arm": (32, 20), "tie_rod": (32, 4), "shock_rod": (46, 26),
         "shock_spring": (46, 62), "shock_tube": (46, 98)}
FRONT_OUT, REAR_OUT, RIGHT_OUT = 80, 60, 46
# Screws that would hang in the air once their second part is taken away.
LOOSE = ("screw_M3x20_shock_upper", "screw_M3x12_tie_inner", "screw_M3x12_lock")


def explode(name):
    """Offset (x, y, z) in the exploded view; None hides the part.

    The front axle and its left corner come apart; the rear axle and the right corner stay whole.
    """
    n = base(name)
    if n.startswith("screw") and (n in LOOSE or name.startswith("front/") and "/right/" not in name):
        return None
    if name.startswith("rear/"):
        return (-REAR_OUT, 0, 0)
    if "/right/" in name:
        return (FRONT_OUT, -RIGHT_OUT, 0)
    if n in _AXLE:
        return (FRONT_OUT + _AXLE[n][0], 0, _AXLE[n][1])
    if n in _WHEEL_OUT:
        return (FRONT_OUT, 34 + _WHEEL_OUT[n], 0)
    if n in _ARMS:
        return (FRONT_OUT, *_ARMS[n])
    return (0, 0, _CENTRE.get(n, 34))           # the rear bay lifts out with its sled


# --- Mass estimate ------------------------------------------------------------------

DENSITY = {"PETG": 1.27, "TPU": 1.21}                   # g/cm3
# Print settings: skin in mm (3 or 2 walls of 0.4 mm with matching top and bottom) and infill.
STRUCTURAL, LIGHT = (1.2, .15), (.8, .10)
LIGHT_PARTS = ("tire", "rim_ring", "shell", "bumper", "servo_lid", "toe_lid", "signal_sled", "power_sled")
SOLID = ("shock_spring", "saver_spring", "coupler", "bushing", "shock_rod", "tie_rod")
# Bought parts, g. Cells and motors from published figures, the rest is a guess.
BOUGHT_G = {"cells": 195, "holder": 30, "motors": 40, "servo": 9, "boards, bucks, BMS": 60, "wiring, fuse, switch": 35}


def printed_mass(name):
    """Grams for one part: a solid skin plus infill. A slicer will give a better number."""
    s, rho = PRINTED[name]().val(), DENSITY[MATERIAL[name][0]] / 1000
    v = s.Volume()
    skin, infill = LIGHT if name in LIGHT_PARTS else STRUCTURAL
    core = 0.0 if name in SOLID else max(0.0, v - s.Area() * skin)
    return rho * (v - core * (1 - infill))


def screw_mass():
    """Both axles, steel, with the shank scaled from core to mean thread diameter."""
    g = 0.0
    for n, s in screws() * 2:
        d, core, ln = (3, M3_CORE, float(n.split("x")[1].split("_")[0])) if "M3" in n else (2, M2_CORE, 8.0)
        mean = d - .3
        g += (s.val().Volume() + math.pi / 4 * (mean ** 2 - core ** 2) * ln) * 7.85e-3
    return g


def mass_table():
    """[(name, quantity, grams each, grams total)] for the printed parts on the car."""
    return [(n, QTY[n], g := printed_mass(n), g * QTY[n]) for n in PRINTED if n not in FIXTURES]
