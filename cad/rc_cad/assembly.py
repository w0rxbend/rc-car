"""The assembly order as data. tests/test_assembly.py walks through it and checks every path; spec section 13 describes it.

A Step adds parts to a unit. `path` lists the poses a part passes through, from its seat outwards; `screws` follow the part.
Axle steps are in the axle frame at full droop, body steps in the car frame.
"""
from dataclasses import dataclass

import cadquery as cq

from . import car, chassis, params as p, suspension as sus

DROOP = -p.TRAVEL_DROOP
REACH = (.5, 2, 5, 10, 18, 30, 50, 75)          # mm along a straight path
SERVICE_RACK = 5.0                              # rack position that brings the inner tie-rod screw under the slot in the arm
KEY_D, KEY_L = 2.5, 60.0                        # straight end of a 2.0 mm hex key, with some play
SHOCK_PATH = ((0, 0, -2), (-1, 0, -2), (-2, 0, -4), (-2, 0, -7), (-3, 0, -10), (-3.5, 1, -11), (-4, 2, -12), (-4, 5, -12),
              (-5, 8, -12), (-5.5, 13, -12), (-6, 20, -12), (-6, 28, -12), (-6, 36, -14), (-6, 50, -14), (-6, 90, -14))   # y, z, deg


@dataclass
class Step:
    title: str
    parts: tuple = ()           # part names, or names of finished units
    path: object = None         # None: first part of a unit; str: why no path is checked; else a list of transforms
    screws: tuple = ()
    unit: str = "axle"
    snap: tuple = ()            # (partner, distance): printed snaps bend within this distance of the seat


def along(x, y, z, reach=REACH):
    return [lambda s, k=k: s.translate((k * x, k * y, k * z)) for k in reach]


UP, DOWN = along(0, 0, 1), along(0, 0, -1)


def _shock_path(side):
    y, z = sus.solve_pose(DROOP)["shock_eye"]

    def move(s, dy, dz, deg):
        return sus.rot_x(s, side * deg, side * y, z).translate((0, side * dy, dz))
    return [lambda s, q=q: move(s, *q) for q in SHOCK_PATH]


def _wheel_axis(side):
    """Outboard direction of the wheel axis in the axle frame."""
    pose = sus.solve_pose(DROOP)
    a, b = (sus.place_corner(cq.Workplane("XY").box(1, 1, 1).translate((0, y, 0)), pose, side).val().Center() for y in (0, 1))
    return (b - a).toTuple()


# --- One axle ---------------------------------------------------------------------

def axle_items(kind):
    """name -> solid of one complete axle at full droop."""
    out = {n: s for n, _, s in sus.axle(kind, DROOP)}
    out |= {n: chassis.PRINTED[n]() for n in chassis.axle_parts(kind)}
    return out | dict(car.screws(DROOP))


def _arm(which, side):
    return f"{which}_arm" + ("_mirrored" if side == "right" else "")


def axle_steps(kind):
    front, steps, sides = kind == "front", [], (("left", 1), ("right", -1))
    for t, side in sides:
        out = along(*_wheel_axis(side))
        inboard = along(*(-v for v in _wheel_axis(side)))
        c, w, k = f"{t} corner", f"{t} wheel", f"{t} shock"
        steps += [Step("Corner", (f"{t}/upright",), unit=c), Step("Corner", (f"{t}/motor",), out, unit=c),
                  Step("Corner", (f"{t}/c_hub",), inboard, (f"{t}/screw_M3x12_kingpin0", f"{t}/screw_M3x12_kingpin1"), c),
                  Step("Wheel", (f"{t}/rim",), unit=w), Step("Wheel", (f"{t}/tire",), "TPU stretches over the rim", unit=w),
                  Step("Wheel", (f"{t}/rim_ring",), out, unit=w, snap=(f"{t}/tire", 10)),
                  Step("Wheel", (f"{t}/bushing",), out, unit=w),
                  Step("Shock", (f"{t}/shock_rod", f"{t}/shock_spring", f"{t}/shock_tube"), unit=k)]
    if front:
        steps += [Step("Rack", ("rack",), unit="steering"), Step("Rack", ("saver_spring",), UP, unit="steering"),
                  Step("Rack", ("peg_carrier",), UP, unit="steering"),
                  Step("Servo", ("servo",), unit="servo unit"), Step("Servo", ("horn_adapter",), DOWN, unit="servo unit")]
    bar = "steering" if front else "toe_bar"
    steps += [Step("Module", ("axle_module",)), Step("Module", (bar,), along(0, 1, 0))]
    steps += [Step("Inner tie-rod screws", (f"{t}/tie_rod",), UP, (f"{t}/screw_M3x12_tie_inner",)) for t, _ in sides]
    steps += [Step("Upper arms and deck", (f"{t}/{_arm('upper', t)}",), UP) for t, _ in sides]
    steps += [Step("Upper arms and deck", ("shock_deck",), UP, tuple(f"screw_M3x12_deck{i}" for i in range(4))),
              Step("Bumper", ("bumper",), DOWN)]
    steps += [Step("Lower arms and skid", (f"{t}/{_arm('lower', t)}",), DOWN) for t, _ in sides]
    steps += [Step("Lower arms and skid", ("skid_plate",), DOWN, ("screw_M3x12_skid0", "screw_M3x12_skid1"))]
    for t, side in sides:
        steps.append(Step("Shocks", (f"{t} shock",), _shock_path(side),
                          (f"{t}/screw_M3x20_shock_upper", f"{t}/screw_M3x20_shock_lower")))
    for t, side in sides:
        steps.append(Step("Hubs", (f"{t} corner",), along(0, side, 0),
                          tuple(f"{t}/screw_{n}" for n in ("M3x30_lower_pin", "M3x30_upper_pin", "M3x12_tie_outer"))))
    for t, side in sides:
        out = along(*_wheel_axis(side))
        steps += [Step("Wheels", (f"{t} wheel",), out),
                  Step("Wheels", (f"{t}/motor_cap",), out, tuple(f"{t}/screw_M2x8_cap{i}" for i in range(2))),
                  Step("Wheels", (f"{t}/coupler",), out),
                  Step("Wheels", (f"{t}/drive_plate",), out, tuple(f"{t}/screw_M3x12_plate{i}" for i in range(3)))]
    steps += [Step("Servo and lid", ("servo unit" if front else "toe_lock",), UP),
              Step("Servo and lid", ("servo_lid" if front else "toe_lid",), UP, ("screw_M3x12_lid0", "screw_M3x12_lid1"))]
    return steps


# --- Body -------------------------------------------------------------------------

BAYS = {"power bay": ("power_sled", "bms", "fuse", "buck_1", "buck_2", "capacitor"),
        "signal bay": ("signal_sled", "driver_1", "driver_2", "esp32")}


def body_items():
    return {n: s for n, _, s in car.build(DROOP, detail=False)}


def body_steps():
    axles = tuple(n for n in body_items() if n.split("/")[0] in ("front", "rear") and not n.endswith("screw_M3x12_lock"))
    steps = [Step("Bays", v, unit=k) for k, v in BAYS.items()]
    steps += [Step("Tub", axles), Step("Tub", ("tub",), UP, ("front/screw_M3x12_lock", "rear/screw_M3x12_lock"))]
    steps += [Step("Sleds", (k,), UP, snap=("tub", 6)) for k in BAYS]
    return steps + [
        Step("Sleds", ("switch",), along(0, 1, 0, (.5, 2, 5, 10, 18, 30))),
        Step("Battery", ("battery",), UP),
        Step("Battery", ("battery_wires_front", "battery_wires_rear"), "flexible wires"),
        Step("Battery", ("battery_strap",), "TPU strap stretches over its hooks"),
        Step("Shell", ("shell",), "fingers bend; see test_shell_comes_off")]


# --- Screws -------------------------------------------------------------------------

def screw_axis(name, solid):
    """(unit vector from tip to head, centre of the head's top face)."""
    flat = max(solid.faces("%PLANE").vals(), key=lambda f: f.Area() if f.normalAt().Length else 0)
    ends = [f for f in solid.faces("%PLANE").vals() if abs(f.Area() - flat.Area()) > .3]
    tip = min(ends, key=lambda f: f.Area()).Center()
    heads = [f for f in solid.faces("%PLANE").vals() if f.Area() > flat.Area() - .3]
    top = max(heads, key=lambda f: (f.Center() - tip).Length).Center()
    return (top - tip).normalized(), top


def screw_tools(name, solid):
    """(space the screw needs on its way in, space for the key)."""
    d, top = screw_axis(name, solid)
    m2 = "M2x" in name
    length = float(name.split("x")[1].split("_")[0])
    head_d, head_h = car.M2_HEAD if m2 else (p.M3_HEAD_D, p.M3_HEAD_H)
    seat = top - d * (head_h - .02)
    entry = cq.Solid.makeCylinder(head_d / 2, length + head_h + 1, seat, d)
    key = cq.Solid.makeCylinder(KEY_D / 2, KEY_L, top + d * .02, d)
    return cq.Workplane(obj=entry), cq.Workplane(obj=key)
