# CAD

```sh
cd cad
uv sync
uv run pytest                               # up to 40 minutes; split it over several processes if you can
uv run python -m rc_cad.export              # STL and STEP into build/, renders into docs/img/
uv run python -m rc_cad.export --files      # only STL, STEP and the mass table
uv run python -m rc_cad.export --images car_hero shock
```

**Nothing here has been printed yet.** Measure the parts marked `MEASURE` in [`params.py`](rc_cad/params.py) first.

![Car without its shell](../docs/img/car_open.png)

| File | Contents |
|---|---|
| [`params.py`](rc_cad/params.py) | All shared dimensions |
| [`corner.py`](rc_cad/corner.py) | Wheel, tire, motor holder, bushing, coupler |
| [`suspension.py`](rc_cad/suspension.py) | Hub, wishbones, TPU shock, steering, coupons, linkage solver |
| [`chassis.py`](rc_cad/chassis.py) | Axle modules, shock decks, tub, shell, bumpers, sleds |
| [`car.py`](rc_cad/car.py) | Whole car, screws, exploded view, mass estimate |
| [`assembly.py`](rc_cad/assembly.py) | Assembly order as data, with the path of every part and key |
| [`springs.py`](rc_cad/springs.py) | Stiffness estimate for the servo saver |
| [`export.py`](rc_cad/export.py) | Files and renders |

The tests check that every part is one valid solid and fits the printer, and that nothing overlaps on the whole car,
screws included, across travel and steering. They also walk through the [assembly order](../docs/design/spec.md#13-assembly-order).
They do not check strength or print quality, apart from a few hand formulas.

## Printing

STL files are already in print orientation. Quantities, materials and supports are in the
[spec](../docs/design/spec.md#4-printed-parts).

1. **Print the five coupons first.** They set these parameters:

| Coupon | Parameter |
|---|---|
| `coupon_screw` | `M3_PILOT`, `PIVOT_PILOT` |
| `coupon_bushing` | `BUSH_RUN_CLEAR` |
| `coupon_pivot` | `JOURNAL_CLEAR`, `M3_PIVOT` |
| `coupon_spring` | `SPRING_T`: load it with 300 g and use the [table in the spec](../docs/design/spec.md#7-tpu-shock) |
| `coupon_saver` | `SAVER_T`: load it with 1 kg and use the [table in the spec](../docs/design/spec.md#8-steering) |

2. **Then one complete wheel corner** on `bench_fork`, and the
   [one-corner drive test](../docs/design/spec.md#14-test-prints-first). It is a go/no-go gate: print nothing large before it passes.
3. Then one axle, and only then the tub and shell.

`SPRING_T` changes both `shock_spring` and `shock_tube`: export and print them together. `SAVER_T` changes `saver_spring`,
`rack` and `peg_carrier`.

**Smaller tire:** `RC_TIRE=88x40 uv run python -m rc_cad.export --files` builds the 88 mm fallback. Only the tire
differs; it fits the same rim. This overwrites `build/`, so export again without it afterwards.

**Measure the SG90 first:** overall height from the case to the spline tip (29-31 mm fits) and the horn (`HORN` in `suspension.py`).

## Wheel corner

![Wheel corner section](../docs/img/corner_section.png)

The wheel runs on a printed bushing (light grey) around the motor holder. A floating coupler (blue) passes torque, so the motor shaft
does not carry the car's weight.

**Assembly:** slide the motor into the upright and fit it to the hub or `bench_fork` with both kingpins. **The kingpins cannot go in
once the wheel is on.** Stretch the tire over the rim and press in the orange ring, then place the bushing in the rim from outside. Fit the rim and bushing over the upright, then screw on the motor cap. Push the coupler onto the D-shaft, and screw the drive plate to the rim.

**Check:** the wheel must spin freely once the cap is tight. If it drags, increase `BUSH_RUN_CLEAR`. Grease the bushing.
A 6704-2RS ball bearing (20x27x4) fits in its place without other changes; the cap and shoulder (22 mm) must touch only its inner race.

![Front left corner](../docs/img/corner.png)

**Shock assembly:** pass the rod through the spring, push it into the tube at 90 degrees, close it by about 3 mm and turn.
It turns only one way.
