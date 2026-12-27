"""The whole car: every real part, every screw and the envelopes of the bought parts, across travel and steering."""
import itertools
import math
from collections import Counter

import pytest

from rc_cad import car, chassis, corner, params as p, suspension as sus

TOUCH = 0.05            # mm3: contact, not interference
BUMP, DROOP, LOCK = p.TRAVEL_BUMP, -p.TRAVEL_DROOP, p.RACK_TRAVEL

# front bump, rack, rear bump. rack = -LOCK turns the inner wheel 25 deg.
POSES = {
    "rest": (0, 0, 0), "steer_left": (0, -LOCK, 0), "steer_right": (0, LOCK, 0),
    "bump": (BUMP, 0, BUMP), "bump_left": (BUMP, -LOCK, BUMP), "bump_right": (BUMP, LOCK, BUMP),
    "droop": (DROOP, 0, DROOP), "droop_left": (DROOP, -LOCK, DROOP), "droop_right": (DROOP, LOCK, DROOP),
    "nose_down": (BUMP, -LOCK, DROOP), "tail_down": (DROOP, LOCK, BUMP),
}


def bounds(shape):
    b = shape.val().BoundingBox()
    return b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax


def box_gap(a, b):
    return math.hypot(*(max(a[i] - b[i + 3], b[i] - a[i + 3], 0) for i in range(3)))


def clashes(items):
    boxes = [bounds(s) for _, _, s in items]
    out = {}
    for i, j in itertools.combinations(range(len(items)), 2):
        if box_gap(boxes[i], boxes[j]) > 0:
            continue
        v = sum(s.Volume() for s in items[i][2].intersect(items[j][2]).solids().vals())
        if v > TOUCH:
            out[items[i][0], items[j][0]] = round(v, 2)
    return out


@pytest.fixture(scope="module")
def rest():
    return car.build(detail=False)


# --- Interference -----------------------------------------------------------------

@pytest.mark.parametrize("pose", POSES)
def test_nothing_overlaps(pose):
    front, rack, rear = POSES[pose]
    assert clashes(car.build(front, rack, rear, detail=False)) == {}


@pytest.mark.parametrize("rack", [-p.RACK_OVERTRAVEL, p.RACK_OVERTRAVEL])
def test_the_steering_stop_is_the_only_contact_at_overtravel(rack):
    """The rack can go a little past the stop angle; then the outer upright meets its hub and nothing else."""
    outer = "left" if rack > 0 else "right"
    assert set(clashes(car.build(0, rack, detail=False))) <= {(f"front/{outer}/upright", f"front/{outer}/c_hub")}


def test_the_check_can_fail(rest):
    """Guard against a vacuous check: sink the deck by 1 mm and it must report the module."""
    moved = [(n, c, s.translate((0, 0, -1)) if n == "front/shock_deck" else s) for n, c, s in rest]
    assert ("front/axle_module", "front/shock_deck") in clashes(moved)


# --- Moving gaps to the chassis and body ---------------------------------------------

MOVING = ("c_hub", "lower_arm", "upper_arm", "tie_rod", "shock_rod", "shock_spring", "shock_tube", "upright")
PIVOTS = {("lower_arm", "axle_module"), ("lower_arm", "skid_plate"), ("upper_arm", "axle_module"),
          ("upper_arm", "shock_deck"), ("shock_tube", "shock_deck")}
WHEEL_GAP, PART_GAP = 3.0, p.GAP_MOVING
# End face of the lower journal behind the bumper. The arm can only slide 0.3 mm along its axis before it meets the ribs.
SPECIAL_GAP = {("lower_arm", "bumper"): p.JOURNAL_CLEAR + .25}


def kind(name):
    """Part name without its place; left and right arms count as one."""
    return car.base(name).removesuffix("_mirrored")


def body_gaps(front, rack, rear):
    """(moving part, body part) -> smallest gap below 8 mm. The wheel counts at every spin angle."""
    fixed = [(n, chassis.PRINTED[n]()) for n in ("tub", "shell")]
    fixed += [(f"{e}/{n}", chassis.to_axle(chassis.PRINTED[n](), e)) for e in ("front", "rear")
              for n in chassis.axle_parts(e)]
    moving = [(n, s) for n, _, s in car.build(front, rack, rear, detail=False) if kind(n) in MOVING]
    sweep = corner.wheel_sweep()
    for end, bump, r in (("front", front, rack), ("rear", rear, 0.0)):
        for side in (1, -1):
            w = sus.place_corner(sweep, sus.solve_pose(bump, side * r), side)
            moving.append((f"{end}/{side}/wheel", chassis.to_axle(w, end)))
    fb = [bounds(s) for _, s in fixed]
    out = {}
    for n, s in moving:
        b = bounds(s)
        for (m, t), bt in zip(fixed, fb):
            if (kind(n), car.base(m)) not in PIVOTS and box_gap(b, bt) < 8:
                out[n, m] = s.val().distance(t.val())
    return out


@pytest.mark.parametrize("pose", POSES)
def test_moving_parts_keep_clear_of_the_body(pose):
    def need(a, b):
        return WHEEL_GAP if a.endswith("wheel") else SPECIAL_GAP.get((kind(a), car.base(b)), PART_GAP)
    bad = {k: round(d, 2) for k, d in body_gaps(*POSES[pose]).items() if d < need(*k)}
    assert not bad


def test_ground_clearance():
    low = min(bounds(chassis.PRINTED[n]())[2] for n in chassis.PRINTED if n not in ("shell", "battery_strap"))
    assert low - p.GROUND_Z == pytest.approx(p.TIRE_OD / 2 - 22.4, abs=.1)
    assert low - p.GROUND_Z - BUMP > 3           # still off the ground when the springs go solid


# --- Completeness -----------------------------------------------------------------------

def test_quantities_match_the_assembly(rest):
    seen = Counter(car.base(n) for n, _, _ in rest)
    assert {n: seen[n] for n in car.PRINTED if n not in car.FIXTURES} == {
        n: q for n, q in car.QTY.items() if n not in car.FIXTURES}


def test_seventy_screws(rest):
    count = Counter(car.base(n).split("_")[1] for n, _, _ in rest if "screw" in n)
    assert count == {"M3x12": 46, "M3x20": 8, "M3x30": 8, "M2x8": 8}


def test_mass_stays_within_the_estimate_in_the_spec():
    """An estimate from volumes, not a weighing, see spec section 12.

    The limit was 1300 g with 80 mm tires. The user chose 100 mm crawler tires, knowing that they cost pulling power;
    they weigh about 90 g more per car, and the bumpers grew by 8 g to stay ahead of them. 1400 g is the most allowed.
    """
    printed = sum(row[3] for row in car.mass_table())
    assert printed + car.screw_mass() + sum(car.BOUGHT_G.values()) < 1400


def test_the_detailed_view_stays_inside_the_checked_envelopes(rest):
    env = {n: bounds(s) for n, _, s in rest}
    for n, _, s in car.build():
        k = {"cells": "battery", "battery_holder": "battery"}.get(n, "esp32" if n.startswith("esp32") else None)
        if k:
            b, e = bounds(s), env[k]
            assert all(b[i] >= e[i] - .01 and b[i + 3] <= e[i + 3] + .01 for i in range(3)), n


def test_overall_size(rest):
    b = [bounds(s) for _, _, s in rest]
    size = [max(x[i + 3] for x in b) - min(x[i] for x in b) for i in range(3)]
    # With the small fallback tire the bumpers, not the wheels, are the ends of the car
    assert p.BUMPER_X[1] >= p.TIRE_OD / 2 + 4      # the bumper, not the wheels, meets a flat wall first
    want = [p.WHEELBASE + 2 * max(p.TIRE_OD / 2, p.BUMPER_X[1]), p.TRACK + 2 * p.TIRE_Y[1], p.TIRE_OD / 2 + max(s[3] for s in p.BODY_STATIONS)]
    assert size == pytest.approx(want, abs=1.5)


@pytest.mark.parametrize("name", car.PRINTED)
def test_every_part_fits_the_printer_with_its_brim(name):
    b = car.PRINT_POSE[name](car.PRINTED[name]()).val().BoundingBox()
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT and b.zlen <= p.MAX_PRINT and abs(b.zmin) < 1e-3
