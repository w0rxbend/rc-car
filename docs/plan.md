# Plan

## Decisions

| Area | Choice | State |
|---|---|---|
| Drive | 4WD, one N20 motor inside each wheel | Decided |
| Differential | Software, one tunable parameter `k` | Decided |
| Steering | Front servo | Decided |
| Battery | 4x 18650 Li-ion (NCR18650B), 4S | Decided |
| MCU | ESP32-S3, 44-pin dev board | Decided |
| Motor drivers | 2x DRV8833 | Decided |
| Construction | Every mechanical part 3D printed; only motors, electronics, battery, wiring and screws bought | Decided |
| Style | Exposed-chassis off-road buggy | Decided |
| Motor version | 6 V, 300 rpm | Assumed |
| Suspension | Double wishbone with printed shocks and springs | Assumed |
| Wheels | 80 mm outside diameter | Assumed |
| Radio | ESP-NOW with an ESP32 handheld controller | Assumed |
| Tools | CadQuery, ESP-IDF | Assumed |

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

1. **Wheel corner:** print one, then check fit, free rotation, steering and load.
2. **Bench electronics:** one motor on one driver; measure current and stall.
3. **Front axle:** wishbones, shocks, servo and tie rods.
4. **Rolling chassis:** rear axle, tub, battery and electronics.
5. **Driving:** radio, failsafe, mixing and differential tuning.
6. **Body:** panels and cage.

## To measure

- Motor: label, body, gearbox, shaft length and D-flat, terminal resistance
- Battery holder: series or parallel, outer dimensions
- Printer: bed size, hole tolerance, TPU support
- Servo: model and dimensions
