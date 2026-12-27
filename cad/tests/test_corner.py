"""Geometry checks: parts are valid, fit together, and clear while steering."""
import itertools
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
    for deg in (0, 15, 30, 45, 60, 75):
        for n in ("rim", "drive_plate"):
            turned = parts[n].rotate((0, 0, 0), (0, 1, 0), deg)
            assert overlap(turned, parts["upright"]) < 0.05
            assert overlap(turned, parts["motor_cap"]) < 0.05


def test_ball_bearing_is_a_drop_in_swap(parts):
    b = corner.bearing()
    for n in ("upright", "motor_cap", "rim", "drive_plate"):
        assert overlap(b, parts[n]) < 0.05


def test_upright_fits_both_sides(parts):
    u = parts["upright"]
    flipped = u.mirror("XY")
    assert overlap(u, flipped) == pytest.approx(u.val().Volume(), rel=1e-3)


def test_shaft_engagement():
    tip = p.BRG_Y1 + p.SHAFT_L
    assert min(tip, p.BOSS_Y1) - p.HOUSING_Y1 >= 6
