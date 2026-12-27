# Plan

## Decisions

| Area | Choice | State |
|---|---|---|
| Drive | 4WD, one N20 motor inside each wheel | Decided |
| Differential | Software, one tunable parameter `k` | Decided |
| Steering | Front SG90 servo with a TPU servo saver | Decided |
| Battery | 4x 18650 Li-ion (NCR18650B), 4S | Decided |
| MCU | ESP32-S3, 44-pin dev board | Decided |
| Motor drivers | 2x DRV8833 | Decided |
| Construction | Every mechanical part 3D printed; only motors, electronics, battery, wiring and screws bought | Decided |
| Printer | Bambu Lab A1 mini, 180x180x180 mm; parts limited to 170 mm | Decided |
| Style | Exposed-chassis off-road buggy | Decided |
| Motor version | N20, 6 V, 300 rpm, no encoder | Decided |
| Suspension | Double wishbone with printed TPU shocks | Modelled |
| Wheels | 100 x 44 mm crawler tires (88 x 40 mm fallback), 250 mm wheelbase, 210 mm track | Modelled |
| Radio | Bluetooth LE HID gamepad (GuliKit KK2 Pro; ESP-NOW optional) | Decided |
| Tools | CadQuery, PlatformIO (ESP32-S3) + CMake host harness | Decided |

The full design, with loads, joints and risks, is in [`design/spec.md`](design/spec.md).

## Power

```
4S pack - BMS - fuse - switch -+- 6 V buck - 2x DRV8833 - 4 motors
                               +- 5 V buck - ESP32-S3, servo
```

- The pack reaches 16.8 V and the DRV8833 is limited to 10.8 V: never connect the pack to VM.
- 470-1000 uF, 16 V or higher, on the 6 V rail near the drivers.
- Battery sensing: 100k/22k divider, 100 nF to ground. Warn at 13.2 V, stop at 12.4 V.
- Do not connect USB while the 5 V buck is powered until the board's backfeed protection is checked.

## Car pin map

| Function | GPIO |
|---|---|
| Front left motor | 4, 5 |
| Rear left motor | 6, 7 |
| Front right motor | 15, 16 |
| Rear right motor | 17, 18 |
| I2C SDA, SCL (optional IMU) | 8, 9 |
| Battery voltage (ADC1) | 10 |
| Steering servo (MCPWM) | 11 |
| STBY for both drivers, 10k pulldown | 12 |

Motors use all 8 LEDC channels, so the servo runs from MCPWM. Avoid 0, 3, 45, 46 (boot), 19, 20 (USB),
35-37 (octal PSRAM) and 48 (LED).

## Control

`target_i = v0 + k * (v_i - v0)`, where `v_i` is the geometric wheel speed for the steering angle.

- `k = 0`: all wheels equal, like a locked axle. `k = 1`: geometric. `k > 1`: outer wheels overdriven.
- If any target exceeds the limit, scale all four together.
- Stop the motors after about 250 ms without a valid packet.
- No encoders in v1, so wheel speed is estimated.

## Milestones

The whole car is modelled and passes its CAD tests. Nothing has been printed yet.

1. **Coupons:** screw, bushing, pivot, spring and saver. Set the clearances, `SPRING_T` and `SAVER_T` from them.
2. **Wheel corner:** print one, then check fit, free rotation, steering and load. **Go/no-go:** the
   [one-corner drive test](design/spec.md#14-test-prints-first) must pass before modules, decks, tub and shell are printed.
3. **Bench electronics:** one motor on one driver; measure current and stall.
4. **Front axle:** module, deck, wishbones, shocks, servo and rack.
5. **Rolling chassis:** rear axle, tub, battery and electronics. Weigh it.
6. **Driving:** radio, failsafe, mixing and differential tuning.
7. **Body:** shell.

## To measure

- Motor: stall current (body size follows the published N20 drawing)
- Battery holder: series or parallel, outer dimensions (at most 82 x 80 mm fits), position and length of the tabs (4 mm free at each end)
- Printer: hole tolerance on the A1 mini, TPU print test
- SG90: overall height with spline (29-31 mm fits), body, ear and horn dimensions, since clones vary
- ESP32 board, DRV8833, BMS, bucks, fuse holder and switch: the bays have little spare room
