# RC car

A 3D-printed 4WD off-road buggy with a motor inside each wheel, TPU shock absorbers, servo steering and a software
differential. Only motors, electronics, battery, wiring and screws are bought.

**Status:** the whole car is modelled and checked in CAD, and the ESP32-S3 firmware (with a programmable 4WD differential) plus host test harness compile and pass offline tests. **Nothing has been printed or bench-tested on hardware yet.**

![Car](docs/img/car_hero.png)

| | |
|---|---|
| Size | 360 x 256 x 120 mm, 100 mm crawler tires |
| Mass | about 1.4 kg (estimate; target 1.2 kg) |
| Speed | at most 1.57 m/s |
| Printer | 180 x 180 x 180 mm; every part fits 170 mm with its brim |
| Screws | 70, nearly all M3 |

![Low front view](docs/img/car_low.png)

![Exploded view](docs/img/car_exploded.png)

| Folder | Contents |
|---|---|
| [`cad/`](cad/) | Parametric CadQuery models and geometry tests |
| [`cad/build/`](cad/build/) | STL print files and STEP models. Print the `coupon_*` test pieces first |
| [`viewer/`](viewer/) | Interactive 3D viewer: open `viewer/index.html`. After CAD changes, run `uv run python -m rc_cad.web` in `cad/` |
| [`firmware/`](firmware/) | ESP32-S3 PlatformIO firmware for the car and handheld controller, plus shared C++17 `rc_control` library |
| [`harness/`](harness/) | Native C++17 unit tests and offline differential simulator (`rc_diff_sim`) |
| [`docs/plan.md`](docs/plan.md) | Decisions, electronics, pin map, milestones |
| [`docs/design/spec.md`](docs/design/spec.md) | Mechanical design: joints, suspension, loads, assembly, risks |
