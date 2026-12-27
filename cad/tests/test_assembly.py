"""Walks through the assembly order: every part must reach its place and every screw must take its key at that moment."""
import re
from pathlib import Path

import pytest

from rc_cad import assembly as asm, car, corner, params as p, suspension as sus

TOUCH = .05
SPEC = Path(__file__).resolve().parents[2] / "docs" / "design" / "spec.md"


def bounds(s):
    b = s.val().BoundingBox()
    return b.xmin, b.ymin, b.zmin, b.xmax, b.ymax, b.zmax


def hits(shape, fitted, skip=()):
    """name -> overlap volume with the parts already in place."""
    a, out = bounds(shape), {}
    for n, (s, b) in fitted.items():
        if n in skip or any(a[i] > b[i + 3] or b[i] > a[i + 3] for i in range(3)):
            continue
        v = sum(q.Volume() for q in shape.intersect(s).solids().vals())
        if v > TOUCH:
            out[n] = round(v, 2)
    return out


def walk(steps, items):
    """Problems met on the way, and the names in the order they were fitted."""
    units, problems, order = {}, [], []
    for st in steps:
        fitted = units.setdefault(st.unit, {})
        names = [m for n in st.parts for m in (units.pop(n) if n in units else [n])]
        moving = {n: items[n] for n in names}
        if isinstance(st.path, list):
            partner, bend = st.snap or (None, 0)
            for i, pose in enumerate(st.path):
                skip = (partner,) if st.snap and asm.REACH[i] <= bend else ()
                for n, s in moving.items():
                    if bad := hits(pose(s), fitted, skip):
                        problems.append(f"{st.title}: {n} on its way, position {i}: {bad}")
        fitted |= {n: (s, bounds(s)) for n, s in moving.items()}
        for n in st.screws:
            entry, key = asm.screw_tools(n, items[n])
            for what, s in (("screw", entry), ("key", key)):
                if bad := hits(s, fitted):
                    problems.append(f"{st.title}: no path for the {what} of {n}: {bad}")
        fitted |= {n: (items[n], bounds(items[n])) for n in st.screws}
        order += [*(n for n in st.parts if n in items), *st.screws]
    return problems, order, units


@pytest.fixture(scope="module", params=["front", "rear"])
def axle(request):
    return request.param, asm.axle_steps(request.param), asm.axle_items(request.param)


def test_axle_goes_together_in_this_order(axle):
    _, steps, items = axle
    problems, order, units = walk(steps, items)
    assert not problems
    assert set(units) == {"axle"}, "a unit was built but never fitted"
    assert sorted(order) == sorted(n for n in items if n != "screw_M3x12_lock")      # nothing missing, nothing twice


def test_body_goes_together_in_this_order():
    items = asm.body_items()
    problems, order, units = walk(asm.body_steps(), items)
    assert not problems
    assert set(units) == {"axle"}
    assert sorted(order) == sorted(items)


def _moved(steps, title, before):
    """The same steps with one group moved in front of another."""
    group = [s for s in steps if s.title == title]
    rest = [s for s in steps if s.title != title]
    i = next(i for i, s in enumerate(rest) if s.title == before)
    return rest[:i] + group + rest[i:]


@pytest.mark.parametrize("title, before, blocked", [
    ("Upper arms and deck", "Inner tie-rod screws", "tie_inner"),
    ("Lower arms and skid", "Bumper", "bumper"),
])
def test_the_walk_finds_the_known_wrong_orders(title, before, blocked):
    problems, _, _ = walk(_moved(asm.axle_steps("front"), title, before), asm.axle_items("front"))
    assert any(blocked in x for x in problems)


def test_kingpins_cannot_go_in_after_the_wheel():
    items = asm.axle_items("front")
    fitted = {n: (items[n], bounds(items[n])) for n in ("left/rim", "left/tire")}
    entry, _ = asm.screw_tools("screw_M3x12_", items["left/screw_M3x12_kingpin0"])
    assert hits(entry, fitted)


# --- Service on the finished axle -----------------------------------------------------

@pytest.mark.parametrize("rack", [0, p.RACK_TRAVEL, -p.RACK_TRAVEL])
def test_kingpins_can_be_tightened_with_the_wheel_on(rack):
    """Through the key hole in rim and tire; turn the wheel by half a turn for the lower one."""
    parts = {n: s for n, _, s in sus.axle("front", 0.0, rack) if n.startswith("left/")}
    pose = sus.solve_pose(0.0, rack)
    for i, turn in ((0, 0), (1, 180)):
        for n in ("rim", "tire"):
            parts[f"left/{n}"] = sus.place_corner(corner.turn(corner.PRINTED[n](), turn), pose)
        screw = dict(car.screws(0.0, rack))[f"left/screw_M3x12_kingpin{i}"]
        _, key = asm.screw_tools("screw_M3x12_", screw)
        assert not hits(key, {n: (s, bounds(s)) for n, s in parts.items()}), i


@pytest.mark.parametrize("kind", ["front", "rear"])
@pytest.mark.parametrize("bump", [-p.TRAVEL_DROOP, 0])
def test_inner_tie_rod_screws_can_be_tightened_with_the_deck_on(kind, bump):
    """Steer until the screw lies under the slot in the upper arm. At the rear, lift the toe lock out first."""
    slid = {n: s for n, _, s in sus.axle("front", bump, asm.SERVICE_RACK)}
    fitted = {n: s for n, s in slid.items() if n not in sus.STEERING}
    if kind == "front":
        fitted |= {n: slid[n] for n in sus.STEERING}
    else:
        fitted["toe_bar"] = sus.toe_bar().translate((0, asm.SERVICE_RACK, 0))
    fitted |= {n: s for n, s in asm.axle_items(kind).items() if n in ("axle_module", "shock_deck", "servo_lid", "toe_lid", "bumper")}
    screw = dict(car.screws(bump, asm.SERVICE_RACK))["left/screw_M3x12_tie_inner"]
    _, key = asm.screw_tools("screw_M3x12_", screw)
    assert not hits(key, {n: (s, bounds(s)) for n, s in fitted.items()})


# Screws covered by another part on the finished car, and what has to come off first. Everything else must take a key.
COVERED = {"screw_M2x8_cap0": "drive_plate", "screw_M2x8_cap1": "drive_plate",
           "screw_M3x12_kingpin0": "key hole", "screw_M3x12_kingpin1": "key hole", "screw_M3x12_tie_inner": "key slot",
           "screw_M3x12_tie_outer": "wheel", "front/screw_M3x12_deck0": "servo_lid", "front/screw_M3x12_deck1": "servo_lid"}


def test_other_screws_take_a_key_on_the_finished_car():
    items = asm.body_items()
    fitted = {n: (s, bounds(s)) for n, s in items.items() if n != "shell"}
    bad = {}
    for n, s in items.items():
        if "screw" in n and car.base(n) not in COVERED and n not in COVERED:
            _, key = asm.screw_tools(n, s)
            if h := hits(key, fitted):
                bad[n] = h
    assert not bad


# --- Documentation ----------------------------------------------------------------------

def test_the_spec_lists_the_same_order():
    text = SPEC.read_text().split("## 13.")[1].split("\n## ")[0]
    listed = re.findall(r"^\d+\. \*\*(.+?)[.:]?\*\*", text, re.M)
    want = []
    for s in asm.axle_steps("front") + asm.body_steps():
        if s.title not in want:
            want.append(s.title)
    assert listed == want
