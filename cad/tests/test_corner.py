"""Wheel corner: parts are valid, fit together, turn, steer and can be printed."""
import itertools
import math
import os
import subprocess
import sys

import numpy as np
import pytest
from rc_cad import corner, params as p


@pytest.fixture(scope="module")
def parts():
    return corner.parts()


def overlap(a, b):
    return sum(s.Volume() for s in a.intersect(b).solids().vals())


@pytest.mark.parametrize("name", corner.PRINTED)
def test_printed_part_is_one_valid_solid(parts, name):
    assert parts[name].solids().size() == 1
    assert parts[name].val().isValid()


@pytest.mark.parametrize("name", corner.PRINTED)
def test_print_pose_fits_the_bed(parts, name):
    b = corner.PRINT_POSE[name](parts[name]).val().BoundingBox()
    assert b.zmin == pytest.approx(0, abs=1e-3)
    assert max(b.xlen, b.ylen) + 2 * p.BRIM <= p.MAX_PRINT
    assert b.zlen <= p.MAX_PRINT


def test_print_data_is_complete():
    for table in (corner.PRINT_POSE, corner.MATERIAL, corner.QTY):
        assert set(table) == set(corner.PRINTED)


def test_no_interference_at_rest(parts):
    bad = {}
    for a, b in itertools.combinations(parts, 2):
        v = overlap(parts[a], parts[b])
        if v > 0.05:
            bad[a, b] = round(v, 2)
    assert not bad


@pytest.mark.parametrize("deg", [-p.MAX_STEER, -12, 12, p.MAX_STEER])
def test_steering_clears_fork(parts, deg):
    bad = {n: v for n in corner.STEERED
           if (v := overlap(corner.steer(parts[n], deg), parts["bench_fork"])) > 0.05}
    assert not bad


def test_wheel_spins_clear_of_upright(parts):
    # Coupler turns with the shaft, so it is only checked against the static parts.
    for deg in (0, 15, 30, 45, 60, 75):
        for n in ("rim", "drive_plate", "coupler"):
            turned = corner.turn(parts[n], deg)
            for static in ("upright", "motor_cap", "bushing"):
                assert overlap(turned, parts[static]) < 0.05, (n, static, deg)


def test_wheel_sweep_contains_the_wheel(parts):
    sweep = corner.wheel_sweep()
    for n in ("rim", "drive_plate", "rim_ring", "tire"):
        outside = parts[n].cut(sweep)
        # The spigot and coupler pocket sit inside the housing, out of reach of other parts.
        assert all(s.Volume() < .05 or s.BoundingBox().zmax <= p.LIP_ID / 2 + 1.5 for s in outside.solids().vals()), n


def test_ball_bearing_is_a_drop_in_swap(parts):
    b = corner.bearing()
    for n in ("upright", "motor_cap", "rim", "drive_plate"):
        assert overlap(b, parts[n]) < 0.05


def test_upright_fits_both_sides(parts):
    u = parts["upright"]
    flipped = u.mirror("XY")
    assert overlap(u, flipped) == pytest.approx(u.val().Volume(), rel=1e-3)


def test_shaft_engagement_in_coupler():
    tip = p.BRG_Y1 + p.SHAFT_L
    assert min(tip, p.COUPLER_Y[1]) - p.COUPLER_Y[0] >= 7.5


def test_shaft_carries_torque_only(parts):
    """The wheel never touches the shaft, but the coupler lugs do drive it."""
    assert parts["drive_plate"].val().distance(parts["motor"].val()) >= 0.25
    for shift in ((0.35, 0, 0), (0, 0, 0.35), (-0.35, 0, 0)):
        assert overlap(parts["coupler"].translate(shift), parts["drive_plate"]) < 0.01
    assert overlap(corner.turn(parts["coupler"], 10), parts["drive_plate"]) > 0.5


def test_motor_cap_floats_over_the_motor(parts):
    assert overlap(parts["motor"].translate((0, 0.9 * p.CAP_FLOAT, 0)), parts["motor_cap"]) < 0.01


def test_screw_heads_clear_the_wheel(parts):
    y = p.BRG_Y1 + p.CAP_T
    for s in (1, -1):
        head = corner.cyl(3.8, y, y + 1.6, z=s * p.CAP_SCREW_Z)
        for deg in range(0, 90, 15):
            for n in ("drive_plate", "coupler"):
                assert overlap(corner.turn(parts[n], deg), head) < 0.01


def test_plate_screws_engage_and_stay_inside_the_housing(parts):
    seat = p.HOUSING_Y1 + p.PLATE_T
    tip = seat - 12
    assert p.HOUSING_Y1 - max(tip, p.BRG_Y0 - p.LIP_T) >= p.M3_MIN_ENGAGE
    assert tip > p.BRG_Y0 - p.LIP_T
    screw = corner.cyl(p.M3_PILOT - .1, tip, seat, x=p.PLATE_SCREW_R).union(
        corner.cyl(p.M3_HEAD_D, seat, seat + p.M3_HEAD_H, x=p.PLATE_SCREW_R))
    for a in corner.SCREW_DEG:
        for n in ("rim", "drive_plate", "rim_ring"):
            assert overlap(corner.turn(screw, a), parts[n]) < 0.01, n


# --- Tire and accent ring ---------------------------------------------------------

def depth(shape, y, deg):
    """Material met by a ray from the rim outwards."""
    ray = corner.turn(corner.vcyl(.1, 0, y, p.RIM_OD / 2 + .01, p.TIRE_OD / 2 + 2), deg)
    return overlap(ray, shape) / (math.pi * .05 ** 2)


def test_ring_snaps_on_and_locks_the_tire(parts):
    ring, tire, rim = (parts[n] for n in ("rim_ring", "tire", "rim"))
    assert overlap(ring.translate((0, .8, 0)), tire) > 1            # barbs hold in the bead
    for part in (tire, rim):                                        # the legs are keys between both
        assert overlap(corner.turn(ring, 2), part) > 1
    assert overlap(tire.translate((0, 1, 0)), ring) > 1             # and the ring holds the bead on the rim


def test_tire_has_its_size_and_deep_lugs(parts):
    v, _ = parts["tire"].val().tessellate(.05, .2)
    assert 2 * max(math.hypot(q.x, q.z) for q in v) == pytest.approx(p.TIRE_OD, abs=.3)
    assert (min(q.y for q in v), max(q.y for q in v)) == pytest.approx(p.TIRE_Y, abs=.05)
    carcass = parts["tire"].cut(corner.cyl(2 * p.TIRE_OD, -99, 99).cut(corner.cyl(2 * corner._tr(44.02), -99, 99)))
    assert corner._tr(50) - corner._tr(44) >= .4 * (p.TIRE_OD - p.RIM_OD) / 2            # 6 mm at 100 mm
    assert carcass.val().Volume() < parts["tire"].val().Volume() * .75


def test_tire_carcass_is_closed_and_keeps_its_wall(parts):
    """Between the lugs nothing is thinner than TIRE_WALL, and only the key hole goes through."""
    mid = sum(p.TIRE_Y) / 2
    angles = [i * corner.PITCH / 6 for i in range(6 * p.TIRE_LUGS)]
    for y in (mid - 11, mid - 5, mid, mid + 5):
        for a in angles:
            if min(a, 360 - a) < 4 and y < mid - 5:
                continue        # the key hole
            assert depth(parts["tire"], y, a) >= p.TIRE_WALL - .03, (y, a)


def test_scrub_radius():
    """Steering load grows with it: see test_saver_holds_normal_steering_but_not_the_servo."""
    assert p.SCRUB == pytest.approx(sum(p.TIRE_Y) / 2 - p.PIVOT_Y)
    assert p.SCRUB <= 11.01


@pytest.mark.parametrize("name, allowed", [("tire", 90), ("rim_ring", 1)])
def test_prints_without_support(parts, name, allowed):
    """Area of faces flatter than 45 deg that look down at the bed. The tire has 0.9 mm tongues, 14 short ledges."""
    v, t = corner.PRINT_POSE[name](parts[name]).val().tessellate(.02, .1)
    v = np.array([q.toTuple() for q in v])
    a, b, c = (v[[k[i] for k in t]] for i in range(3))
    n = np.cross(b - a, c - a)
    area = np.linalg.norm(n, axis=1)
    ok = area > 1e-9
    down, z = n[ok, 2] / area[ok], ((a + b + c) / 3)[ok, 2]
    assert (area[ok] / 2)[(down < -.75) & (z > .05)].sum() < allowed
    assert (area[ok] / 2)[(down < -.99) & (z < .02)].sum() > 350      # flat first layer


@pytest.mark.skipif("RC_TIRE" in os.environ, reason="already running with another tire")
def test_the_smaller_fallback_tire_passes_too():
    """RC_TIRE=88x40, for weak motors: the same wheel tests in a fresh process."""
    r = subprocess.run([sys.executable, "-m", "pytest", "-q", "-x", __file__], env=os.environ | {"RC_TIRE": "88x40"},
                       cwd=os.path.dirname(os.path.dirname(__file__)), capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-2000:]


def test_rim_wall(parts):
    for y in (-14, -10, -5.5, -3, 0, 3, 5.5, 9):
        ray = corner.turn(corner.vcyl(.1, 0, y, 30, 45), 15)
        assert overlap(ray, parts["rim"]) / (3.1416 * .05 ** 2) >= p.RIM_WALL - .02, y


def test_kingpin_key_hole_lines_up_through_rim_and_tire(parts):
    key = corner.vcyl(2.5, 0, p.PIVOT_Y, p.HUB_FORK_Z[1] + p.M3_HEAD_H, 60)
    assert overlap(key, parts["rim"]) == overlap(key, parts["tire"]) == 0
