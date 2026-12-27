"""Chassis checks. Parts from the other modules are represented by dummies built from params only."""
import itertools
import re
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from rc_cad import chassis as c, params as p, suspension as sus

box, cyl_x, cyl_z = c._box, c._cx, c._cz
COLOURS = {"white", "charcoal", "orange", "black"}


def overlap(a, b):
    ba, bb = a.val().BoundingBox(), b.val().BoundingBox()
    if (ba.xmin > bb.xmax or bb.xmin > ba.xmax or ba.ymin > bb.ymax or bb.ymin > ba.ymax
            or ba.zmin > bb.zmax or bb.zmin > ba.zmax):
        return 0.0
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


def rod(a, b, d):
    a, b = cq.Vector(*map(float, a)), cq.Vector(*map(float, b))
    return cq.Workplane(obj=cq.Solid.makeCylinder(d / 2, (b - a).Length, a, b - a))


def both(s):
    return s.union(s.mirror("XZ"))


@pytest.fixture(scope="module")
def ax():
    """Everything of ours at the front axle, in the axle frame. The rear one differs only in its lid."""
    return {n: c.PRINTED[n]() for n in c.axle_parts("front")}


@pytest.fixture(scope="module")
def car():
    return {n: s for n, _, s in c.chassis()}


def clash(parts, dummy, skip=()):
    return {n: round(v, 2) for n, s in parts.items() if n not in skip and (v := overlap(s, dummy)) > 0.05}


# --- printing ----------------------------------------------------------------
@pytest.mark.parametrize("name", c.PRINTED)
def test_part_is_one_valid_printable_solid(name):
    s = c.PRINTED[name]()
    assert s.solids().size() == 1 and s.val().isValid()
    b = c.PRINT_POSE[name](s).val().BoundingBox()
    assert b.zmin == pytest.approx(0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT and b.zlen <= p.MAX_PRINT
    assert c.MATERIAL[name][0] in ("PETG", "TPU") and c.MATERIAL[name][1] in COLOURS and c.QTY[name] >= 1


@pytest.mark.parametrize("name,area", [("axle_module", 900), ("shock_deck", 1500), ("skid_plate", 1500), ("tub", 8000),
                                       ("shell", 200), ("bumper", 700), ("servo_lid", 350), ("toe_lid", 350)])
def test_flat_first_layer(name, area):
    s = c.PRINT_POSE[name](c.PRINTED[name]())
    assert overlap(s, box(-300, 300, -300, 300, 0, .2)) / .2 > area


def test_radii_come_from_params():
    """The three named radii, plus the exceptions listed beside them in params.py."""
    literal = set(re.findall(r"\.fillet\(([\d.]+)\)", Path(c.__file__).read_text()))
    assert literal <= {"2", "1.9", "1.5"}
    assert (p.R_LARGE, p.R_SMALL, p.EDGE) == (8.0, 3.0, 0.8)


# --- own parts ---------------------------------------------------------------
def test_nothing_overlaps(car):
    bad = {(a, b): round(v, 2) for a, b in itertools.combinations(car, 2) if (v := overlap(car[a], car[b])) > 0.05}
    assert not bad


def test_body_is_one_line():
    for st in p.BODY_STATIONS:
        assert c.body_half_width(st[0]) == pytest.approx(st[1])
    assert max(c.body_half_width(x) for x in range(-80, 81)) < 45
    for x in (-70, -20, 40, 65):
        t = c.tub().intersect(box(x, x + .1, -60, 60, 5, 6)).val().BoundingBox().ymax
        s = c.shell().intersect(box(x, x + .1, -60, 60, p.SHELL_BASE_Z, p.SHELL_BASE_Z + .1)).val().BoundingBox().ymax
        assert t == pytest.approx(s, abs=0.15)


# --- keep-out volumes of the contract ----------------------------------------
def test_arm_bays_are_empty(ax):
    bay = both(box(-21.99, 21.99, 15.01, 80, -20, 19.4))
    # Only the hoop lugs may be further out than the deck edge, and only above z = 45
    over = both(box(-21.99, 21.99, p.DECK_EDGE_Y + .01, 80, 19.4, 45))
    assert not clash(ax, bay.union(over), skip=("bumper",))


def test_rack_tunnel_is_empty(ax):
    wx, wz = p.RACK_WINDOW_X, p.RACK_WINDOW_Z
    assert not clash(ax, box(wx[0] + .01, wx[1] - .01, -60, 60, wz[0] + .01, wz[1] - .01), skip=("bumper",))


def test_horn_space_is_empty(ax):
    a = np.radians(np.linspace(135, 225, 13))
    x, y = p.SERVO_AXIS
    pts = [(x, y)] + [(x + 15.99 * float(np.cos(t)), y + 15.99 * float(np.sin(t))) for t in a]
    zone = c._xy(pts, 6.31, 17.99).union(cyl_z(x, y, 6.24, 6.31, 17.99))
    assert not clash(ax, zone)


def test_front_tires_have_room():
    for n, _, s in c.chassis(False):
        b = s.val().BoundingBox()
        if b.xmax > 78 or b.xmin < -78:
            for k in (1, -1):
                far = s.intersect(box(*sorted((k * 78, k * 300)), -100, 100, -100, 100))
                if far.solids().size():
                    fb = far.val().BoundingBox()
                    assert max(fb.ymax, -fb.ymin) <= 47, n


# --- captive pivots ----------------------------------------------------------
@pytest.mark.parametrize("deg", [-9.5, 0, 12, 20.5])
def test_journals_turn_and_are_captive(ax, deg):
    for (y, z) in (p.LOWER_INNER, p.UPPER_INNER):
        j = cyl_x(y, z, p.JOURNAL_D / 2, -p.JOURNAL_X[1], p.JOURNAL_X[1])
        flat = box(-30, 30, y - 5, y + 5, z - p.JOURNAL_FLAT / 2, z + p.JOURNAL_FLAT / 2).rotate((0, y, z), (1, y, z), deg)
        j = both(j.intersect(flat))
        assert not clash(ax, j)
        # One millimetre in any direction must hit something: deck and skid really close the slots
        for dy, dz in ((0, 1), (0, -1), (1, 0), (-1, 0)):
            assert clash(ax, both(j.intersect(box(-40, 40, 0, 60, -60, 60)).translate((0, dy, dz)))), (y, dy, dz)


@pytest.mark.parametrize("inner,outer,lo,hi", [(p.LOWER_INNER, p.LOWER_OUTER, -7.2, 14.1), (p.UPPER_INNER, p.UPPER_OUTER, -8.3, 16.6)])
def test_arm_plates_swing_clear(ax, inner, outer, lo, hi):
    """Plate ARM_T thick on the pivot line, rounded to PIVOT_BAR_R at the pivot, 0.5 mm margin past the pivot."""
    y, z = inner
    a0 = float(np.degrees(np.arctan2(outer[1] - z, outer[0] - y)))
    for d in (lo, 0, hi):
        plate = box(-p.ARM_BASE_HALF_X, p.ARM_BASE_HALF_X, y, y + 45, z - p.ARM_T / 2, z + p.ARM_T / 2)
        plate = plate.union(box(-21.7, 21.7, y + 5, y + 45, z - p.ARM_T / 2 - .5, z + p.ARM_T / 2 + .5))
        plate = plate.union(cyl_x(y, z, p.PIVOT_BAR_R - .01, -21.7, 21.7))
        # The real upper arm has a window for the shock; hoops are never inside the plate anyway
        assert not clash(ax, both(plate.rotate((0, y, z), (1, y, z), a0 + d)))


# --- shock -------------------------------------------------------------------
def shock_dummies():
    """(shock length, envelope below the tube mouth, tube) over the travel, +Y side."""
    (y0, z0), (yl, zl), (yu, zu) = p.LOWER_INNER, p.SHOCK_LOWER, p.SHOCK_UPPER
    for d in (-7.2, 0, 5.1, 14.1):
        a = np.radians(d)
        ly = y0 + (yl - y0) * np.cos(a) - (zl - z0) * np.sin(a)
        lz = z0 + (yl - y0) * np.sin(a) + (zl - z0) * np.cos(a)
        yield d, float(ly), float(lz), float(np.degrees(np.arctan2(ly - yu, zu - lz)))


def test_shock_reference_lengths():
    want = {-7.2: p.SHOCK_LEN_DROOP, 0: p.SHOCK_LEN_STATIC, 14.1: p.SHOCK_LEN_BUMP}
    for d, y, z, _ in shock_dummies():
        if d in want:
            assert np.hypot(p.SHOCK_UPPER[0] - y, p.SHOCK_UPPER[1] - z) == pytest.approx(want[d], abs=.3)


def test_shock_sweep_clears_deck(ax):
    yu, zu = p.SHOCK_UPPER
    m = p.GAP_MOVING - .02
    mouth = p.SHOCK_LEN_DROOP - p.SHOCK_TUBE_MOUTH          # from the upper eye
    ex, ey = p.SHOCK_ENVELOPE
    for d, y, z, tilt in shock_dummies():
        spring = box(-ex / 2 - m, ex / 2 + m, -ey / 2 - m, ey / 2 + m, -70, -mouth + m)
        tube = cyl_z(0, 0, p.SHOCK_TUBE_OD / 2 + m, -mouth, -9.0)
        eye = cyl_x(0, 0, p.SHOCK_EYE_D / 2, -p.SHOCK_EYE_W / 2, p.SHOCK_EYE_W / 2)
        for name, s in (("spring", spring), ("tube", tube), ("eye", eye)):
            s = s.rotate((0, 0, 0), (1, 0, 0), tilt).translate((0, yu, zu))
            assert not clash(ax, both(s)), (name, d)


def test_shock_screw_fits_and_engages(ax):
    deck = ax["shock_deck"]
    y, z = p.SHOCK_UPPER
    seat = -p.SHOCK_LUG_GAP / 2 - p.SHOCK_LUG_T
    for s in (1, -1):
        # Pilot minus slack, so only real threads would touch
        screw = cyl_x(s * y, z, p.M3_PILOT / 2 - .01, seat, seat + 20).union(cyl_x(s * y, z, p.M3_HEAD_D / 2, seat - p.M3_HEAD_H, seat))
        assert overlap(deck, screw) < .05
        key = cyl_x(s * y, z, 1.6, -90, seat)
        assert overlap(deck, key) < .05
        thread = cyl_x(s * y, z, 1.5, p.SHOCK_LUG_GAP / 2, seat + 20).cut(cyl_x(s * y, z, p.M3_PILOT / 2, 0, 20))
        assert overlap(deck, thread) == pytest.approx(thread.val().Volume(), rel=.02)
        assert seat + 20 - p.SHOCK_LUG_GAP / 2 >= p.M3_MIN_ENGAGE


# --- vertical M3x12 screws: (part under the head, part with the thread, x, y, head seat, direction) ---
SCREWS = [("shock_deck", "axle_module", sx * 25, sy * 15.5, c.DECK_Z1 - c.HEAD_SINK, -1) for sx in (1, -1) for sy in (1, -1)]
SCREWS += [("skid_plate", "axle_module", s * 25, 0, p.MODULE_BOTTOM_Z - p.SKID_T + c.HEAD_SINK, 1) for s in (1, -1)]
SCREWS += [("servo_lid", "shock_deck", c.LID_X, s * c.LID_SCREW_Y, c.LID_SEAT_Z, -1) for s in (1, -1)]
SCREWS += [("axle_module", "tub", c.LOCK_X, 0, p.MODULE_BOTTOM_Z + c.HEAD_SINK, 1)]


@pytest.mark.parametrize("head,thread,x,y,seat,d", SCREWS)
def test_m3x12_reaches_and_engages(ax, head, thread, x, y, seat, d):
    parts = dict(ax, tub=c.tub().translate((-p.WHEELBASE / 2, 0, 0)))
    if head == "shock_deck":
        del parts["servo_lid"]          # goes on last and hides two of these screws, see assembly.py
    z0, z1 = sorted((seat, seat + d * 12))
    shank = cyl_z(x, y, p.M3_PILOT / 2 - .01, z0, z1)
    h0, h1 = sorted((seat, seat - d * 40))
    assert not clash(parts, shank.union(cyl_z(x, y, p.M3_HEAD_D / 2, h0, h1))), "no path for screw or key"
    ring = cyl_z(x, y, 1.5, z0, z1).cut(cyl_z(x, y, p.M3_PILOT / 2, z0, z1))
    engaged = overlap(parts[thread], ring) / (ring.val().Volume() / 12)
    assert engaged >= p.M3_MIN_ENGAGE
    assert overlap(parts[head], ring) < .05
    assert overlap(parts[head], cyl_z(x, y, p.M3_HEAD_D / 2, *sorted((seat, seat + d * .3)))) > 2      # head has a seat


# --- servo -------------------------------------------------------------------
def servo_dummy():
    x0, x1 = p.SERVO_BODY_X
    _, w, h = p.SERVO_BODY
    m, e = (x0 + x1) / 2, p.SERVO_EAR_SPAN / 2
    s = box(x0, x1, -w / 2, w / 2, p.SERVO_CASE_Z, p.SERVO_CASE_Z + h)
    s = s.union(box(m - e, m + e, -w / 2, w / 2, p.SERVO_EAR_Z, p.SERVO_EAR_Z + p.SERVO_EAR_T))
    ax_, ay = p.SERVO_AXIS
    za, zb = p.HORN_ADAPTER_Z
    s = s.union(cyl_z(ax_, ay, p.HORN_HUB_D / 2, za, p.SERVO_CASE_Z))
    s = s.union(cyl_z(ax_ - p.HORN_R, ay, p.HORN_ARM_W / 2, za, zb))
    s = s.union(box(ax_ - p.HORN_R, ax_, -p.HORN_ARM_W / 2, p.HORN_ARM_W / 2, za, zb))
    return s.union(cyl_z(ax_ - p.HORN_R, ay, p.HORN_PEG_D / 2, 3.6, za))


def test_servo_is_seated_and_clamped(ax):
    s = servo_dummy()
    assert not clash(ax, s)
    assert clash(ax, s.translate((0, 0, -.2))).keys() == {"shock_deck"}
    assert "servo_lid" in clash(ax, s.translate((0, 0, .2)))


def test_servo_lifts_straight_out_with_deck_fitted(ax):
    s, rest = servo_dummy(), {k: v for k, v in ax.items() if k != "servo_lid"}
    for dz in range(0, 64, 4):
        assert not clash(rest, s.translate((0, 0, dz))), dz
        assert not clash(rest, ax["servo_lid"].translate((0, 0, dz))), dz


def test_horn_swings_clear(ax):
    x, y = p.SERVO_AXIS
    s = servo_dummy().intersect(box(-60, 60, -60, 60, 0, p.HORN_ADAPTER_Z[1]))
    for deg in (-44, -22, 22, 44):
        assert not clash(ax, s.rotate((x, y, 0), (x, y, 1), deg)), deg


def test_rear_lid_clamps_the_toe_lock(ax):
    rear = {n: c.PRINTED[n]() for n in c.axle_parts("rear")}
    lid, lock = rear["toe_lid"], sus.toe_lock()
    assert not {n for n, s in rear.items() if n != "toe_lid" and overlap(s, lid) > .05}
    assert overlap(lid, lock) < .05 < overlap(lid, lock.translate((0, 0, .2)))
    for s in (1, -1):
        screw = cyl_z(c.LID_X, s * c.LID_SCREW_Y, p.M3_HEAD_D / 2, c.LID_SEAT_Z, 60)
        assert overlap(screw, lid) < .05
        assert overlap(screw.translate((0, 0, -.3)), lid) > 2


# --- assembly and service ----------------------------------------------------
def test_tub_drops_onto_modules(car):
    mods = {n: car[n] for n in ("front_axle_module", "rear_axle_module")}
    for dz in (.05, 5, 15, 30, 45):
        assert not clash(mods, car["tub"].translate((0, 0, dz))), dz
    # Landing load: the dovetail tops meet the closed groove. Pulling apart: the dovetails hold.
    assert overlap(car["tub"].translate((0, 0, -.3)), mods["front_axle_module"]) > 5
    assert overlap(mods["front_axle_module"].translate((.6, 0, 0)), car["tub"]) > 1


def test_battery_lifts_straight_out(car):
    keep = {n: s for n, s in car.items() if n not in ("battery", "battery_strap", "shell")}
    x, y, z = p.BATTERY
    m = p.BATTERY_CLEAR
    path = box(-x / 2 - m, x / 2 + m, -y / 2 - m, y / 2 + m, c.FLOOR_Z + 3, 120)
    base = box(-x / 2 - m, x / 2 + m, -y / 2 - m, y / 2 + m, c.FLOOR_Z + .01, c.FLOOR_Z + 3)
    assert not clash(keep, path)
    assert not clash(keep, base)


def test_battery_ends_have_room_for_wires(car):
    """4 mm at both ends even with an 82 mm holder, and solder tabs over the cells lift out with the pack."""
    x0 = p.BATTERY[0] / 2 + p.BATTERY_CLEAR
    top = c.FLOOR_Z + p.BATTERY[2]
    rest = {n: s for n, s in car.items() if not n.startswith("battery")}
    for k in (1, -1):
        for y in p.BATTERY_CELL_Y:
            zone = box(*sorted((k * x0, k * (x0 + p.BATTERY_WIRE - .01))), y - 7.5, y + 7.5, c.FLOOR_Z + 3, top)
            assert not clash(rest, zone.intersect(c._plan(p.TUB_WALL, 70, -30, 60))), (k, y)
            tab = box(*sorted((k * x0, k * (x0 + 2))), y - 3.5, y + 3.5, c.FLOOR_Z + 3, 60)
            assert not clash({n: s for n, s in rest.items() if n != "shell"}, tab), (k, y)
    # The stops between the cells still locate the holder.
    for k in (1, -1):
        assert overlap(car["battery"].translate((k * 1.5, 0, 0)), car["tub"]) > 1


def test_shell_comes_off(car):
    """Press the fingers, tilt about the front tongues, slide back, lift."""
    rest = {n: s for n, s in car.items() if n != "shell"}
    # Pressed fingers: leave the hooks out of the moving shape
    y = c.FINGER_Y1
    hook = box(-5, 5, y + .001, y + 5, c.HOOK_Z - 1, p.SHELL_BASE_Z - 1)
    s = car["shell"].cut(c._finger_frame(hook, 1)).cut(c._finger_frame(hook, -1))
    path = [(1, 0, 0), (2, 0, 0), (4, 0, 0), (6, 0, 0), (6, 0, .3), (9, -1.5, .4), (9, -3, .4)]
    path += [(9, -3, dz) for dz in (5, 15, 30, 60)]
    for deg, dx, dz in path:
        assert not clash(rest, s.rotate((79, 0, 15), (79, 1, 15), deg).translate((dx, 0, dz))), (deg, dx, dz)


def test_shell_is_latched(car):
    assert overlap(car["shell"].translate((0, 0, .8)), car["tub"]) > 1          # hooks and tongues catch
    strain = 1.5 * c.FINGER_T * c.FINGER_HOOK / c.FINGER_L ** 2
    assert strain < .015


def test_sleds_lift_out(car):
    for n, over in (("signal_sled", ("esp32", "driver_1", "driver_2")), ("power_sled", ("bms", "buck_1", "buck_2", "capacitor", "fuse"))):
        tub = {"tub": car["tub"], "battery": car["battery"]}
        lifted = car[n].translate((0, 0, 8))
        for dz in (0, 15, 30, 45):
            assert not clash(tub, lifted.translate((0, 0, dz))), (n, dz)
        assert all(k in car for k in over)


def test_bumper_slides_on_from_below(ax):
    for dz in (0, -5, -12, -24):
        assert overlap(ax["bumper"].translate((0, 0, dz)), ax["axle_module"]) < .05
    assert overlap(ax["bumper"].translate((0, 0, -1)), ax["skid_plate"]) > 1
    assert overlap(ax["bumper"].translate((1, 0, 0)), ax["axle_module"]) > 1


def test_wire_ways_are_open(car):
    for k in (1, -1):
        assert not clash({n: car[n] for n in ("tub", "front_axle_module", "rear_axle_module")},
                         box(*sorted((k * 73, k * 88)), -5.5, 5.5, -4, 10))
    for s in (1, -1):
        assert overlap(car["front_axle_module"], cyl_x(s * 19, 1, 3, 96, 104)) < .05


def test_cooling_openings():
    """Tail opening left free by the shell and the chassis behind it."""
    tail = c.shell().intersect(box(-79.9, -79.8, -60, 60, p.SHELL_BASE_Z, 80)).val().Volume() / .1
    b = c._body(0, -80.0, 80.0, p.SHELL_BASE_Z).intersect(box(-79.9, -79.8, -60, 60, 0, 80)).val().Volume() / .1
    assert b - tail >= 400
