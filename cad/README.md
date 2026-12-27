# CAD

```sh
cd cad
uv sync
uv run pytest                    # validity, interference and steering clearance
uv run python -m rc_cad.export   # STL and STEP into build/, renders into docs/img/
```

Dimensions are in [`rc_cad/params.py`](rc_cad/params.py). **Measure the parts marked `MEASURE` before printing.**

![Wheel corner section](../docs/img/corner_section.png)

## Wheel corner (PoC)

The wheel runs on a printed bushing around the motor holder, so the motor shaft transmits torque without
carrying the car's weight. The upright is symmetric and fits both left and right sides.

| Print | Material | Notes |
|---|---|---|
| `upright`, `motor_cap`, `drive_plate` | PETG | |
| `bushing` | PETG, or nylon if available | Grease the outer surface; replace when worn |
| `rim` | PETG | Outboard face down, supports under the centre |
| `tire` | TPU | |
| `bench_fork` | PETG | Test fixture in place of the wishbones |

Bought parts: N20 motor, 2x M2 screws with heads no taller than 1.6 mm,
4x M2.5 screws, 2x M3 screws for the steering pivots.

Optional upgrade: a 6704-2RS ball bearing (20x27x4) replaces the bushing with no other changes.

**Assembly:** place the bushing in the rim from outside. Slide the motor into the upright. Fit the rim and
bushing over the upright, then screw on the motor cap. Fit the drive plate onto the D-shaft and screw it to
the rim.

**Check:** the wheel must spin freely once the cap is tight. If it drags, increase `BUSH_RUN_CLEAR`. With a ball
bearing, the cap and shoulder (22 mm) must touch only its inner race.
