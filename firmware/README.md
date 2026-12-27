# Firmware

ESP32-S3 firmware for the **car** (controlled directly over **Bluetooth Low Energy** by a **GuliKit KingKong 2 Pro / KK2 Pro** or any standard BLE HID gamepad, with optional ESP-NOW support), built with PlatformIO (Arduino-ESP32 + ESP-IDF peripheral & Bluedroid `esp_hidh` drivers) on top of a shared plain C++17 control library (`lib/rc_control`).

## Architecture

| Path | Role |
|---|---|
| [`lib/rc_control/`](lib/rc_control/) | Pure C++17 kinematics, programmable 4WD differential engine, USB/BLE HID Report Map (`0x2A4B`) parser & gamepad mapper, motor conditioning, steering servo mapping, safety watchdog/battery monitor, and CRC-protected ESP-NOW codec |
| [`src/car/`](src/car/) | ESP32-S3 car app: Bluedroid BLE HID Host (`ble_gamepad.cpp`), 2x DRV8833 over all 8 LEDC channels (20 kHz, 10-bit), SG90 servo on MCPWM0A, GPIO 12 `STBY` gating, ADC1 battery monitor, NVS profile storage, and USB Serial CLI |
| [`src/controller/`](src/controller/) | Optional starter ESP32-S3 handheld controller app (used with `pio run -e car_espnow`) |

## Pairing a GuliKit KK2 Pro over Bluetooth LE

The ESP32-S3 supports **Bluetooth 5.0 LE only** (no Classic Bluetooth), so use one of the KK2 Pro's BLE modes:

1. **Select BLE mode on the KK2 Pro**: switch to **iOS / macOS mode** (emulates `"Xbox Wireless Controller"` over BLE HOGP) or **Windows X-Input BLE mode** (do not use Switch mode, which is Classic Bluetooth).
2. **Enter pairing mode**: hold the top-edge **Pairing button** for ~2 seconds until the mode LEDs scroll.
3. **Power on the car**: the ESP32-S3 scans automatically for BLE HID gamepads (Service `0x1812` / Gamepad appearance `0x03C4` / Xbox & GuliKit names), completes Just Works SMP bonding, parses the controller's HID Report Map (`0x2A4B`), and configures a 7.5–15 ms interval with a 500 ms supervision timeout.
4. **Optional MAC lock**: once connected, run `bt bind` then `save` over USB Serial so the car only reconnects to your KK2 Pro. If you switch KK2 Pro modes and pairing stalls, run `bt clear_bonds` over Serial.

### KK2 Pro Controls (default `triggers` layout)

| Control | Function |
|---|---|
| **Left Stick X** | Steering (left = `+1`, right = `-1`, clamped to ±40.5° servo travel) |
| **RT / LT** | Analog forward / reverse throttle (`throttle = RT - LT`; switchable to `dual_stick` or `single_stick` via `gamepad style`) |
| **Start / Menu** | Toggle **Arm / Disarm** (safety interlock: only arms when throttle is released) |
| **B** | Instant **E-Stop / Disarm** (drops DRV8833 `STBY` LOW immediately) |
| **LB / RB** | Cycle the 8 programmable differential profiles (`0..7`) live |
| **D-Pad Up / Down** | Nudge active profile differential strength `k` by `±0.10` live |
| **D-Pad Right / Left** | Nudge active profile front/rear bias by `±0.05` live |
| **Hold X** | Temporary **Locked 4WD Spool** (`k = 0`) while held |
| **Hold A** | Momentary **Pivot-in-Place** enable while held (in `Pivot` mode) |
| **Y** | Cycle speed ceiling: `100% → 75% → 50%` (preserves differential ratios) |

## Pin map (Car — ESP32-S3)

Matches [`docs/plan.md`](../docs/plan.md):

| Function | GPIO | Peripheral |
|---|---|---|
| Front left motor (IN1, IN2) | 4, 5 | LEDC ch 0, 1 |
| Rear left motor (IN1, IN2) | 6, 7 | LEDC ch 2, 3 |
| Front right motor (IN1, IN2) | 15, 16 | LEDC ch 4, 5 |
| Rear right motor (IN1, IN2) | 17, 18 | LEDC ch 6, 7 |
| I2C SDA, SCL (optional IMU) | 8, 9 | I2C0 |
| Battery voltage (100k/22k divider) | 10 | ADC1_CH9 |
| Steering SG90 servo | 11 | MCPWM Unit 0, Op 0A (50 Hz) |
| DRV8833 STBY (`nSLEEP`, 10k pulldown) | 12 | GPIO Output (LOW at boot & failsafe) |

## Programmable differential

All four wheels are driven independently by `rc_control::compute_differential()` with unified saturation scaling (so ratios stay exact even at full throttle + full lock) and per-wheel DRV8833 decay control (`slow`, `fast`, `coast` Hi-Z, `brake` shorted windings).

### Modes (`DiffMode`)

| Mode | Behavior during turns |
|---|---|
| `ackermann` | Zero-slip 4WD geometric ratios projected onto the actual 73% Ackermann linkage (`25.1°` inner / `20.6°` outer), blended with `target_i = v0 + k * (v_i - v0)` and speed-dependent `k_low_speed -> k_high_speed` |
| `locked` | Mechanical spool emulation (all wheels equal; respects `front_rear_bias`) |
| `open_coast` | Geometric differential that commands DRV8833 `CoastHiZ` (freewheel) on the inner rear (and optionally inner front) wheel above a configurable steering threshold |
| `overdrive_turn` | Crawler front/outer overdrive plus inner-rear dig/drag proportional to steering angle |
| `pivot_assist` | Smoothly blends inner wheels into counter-rotation above `pivot_steer_threshold` (plus opt-in zero-throttle spin-in-place) |
| `custom_curve` | Fully programmable **9-point piecewise-linear lookup table** (`|steer| = 0.000, 0.125, ..., 1.000`) for each wheel role (`inner_front`, `outer_front`, `inner_rear`, `outer_rear`), mirrored automatically for left/right turns; negative values counter-rotate, `0.0` coasts or actively brakes (`zero_cmd_brake`) |

### Default NVS profile slots (`0..7`)

0. **Geometric** — `ackermann`, `k = 1.0`
1. **Locked** — `locked`, hill-hold brake at zero
2. **Agile** — `ackermann`, `k = 1.65 -> 1.10`, `+8%` front bias
3. **CrawlerDig** — `overdrive_turn`, front overdrive + inner-rear dig, locked in reverse
4. **Pivot** — `pivot_assist`, inner wheel counter-rotation at full lock
5. **OpenCoast** — `open_coast`, freewheels inner rear wheel above 40% steer
6. **User1** — `custom_curve`, seeded with progressive crawler dig curve
7. **User2** — `custom_curve`, seeded with neutral geometric curve

All 8 profiles, custom curves, gamepad preferences, motor trims/inversions, slew rate, servo center/trim, and battery divider calibration persist in **NVS flash** with CRC16 validation (`save` / `reset_defaults`).

## Build & flash

```sh
cd firmware

# Default car firmware (BLE HID gamepad — GuliKit KK2 Pro)
pio run -e car

# Optional ESP-NOW car + custom handheld controller firmware
pio run -e car_espnow
pio run -e controller

# Flash car (do not connect USB while the 5 V buck is powered until backfeed protection is verified)
pio run -e car -t upload
pio device monitor -b 115200
```

## USB Serial CLI quick examples

```text
status
bt status
bt dump
bt bind
gamepad style triggers
profiles
profile 6
curve show
curve set ir 1.00 0.85 0.65 0.40 0.15 0.00 -0.15 -0.30 -0.45
preview 0.7
save
```

### Safety notes

- **Startup & failsafe:** GPIO 12 (`STBY`) starts LOW. In BLE mode the car always starts **disarmed** on connect, requires zero throttle to arm via **Start**, disarms instantly on **B**, and immediately drops `STBY` LOW on BLE disconnect (500 ms supervision timeout).
- **Battery protection:** 4S Li-ion pack warns at **13.2 V** (caps drive at 50% while preserving differential ratios) and latches motor cutoff at **12.4 V** (clears above 13.0 V).
- **USB bench power:** when ADC reads `< 3.0 V` (`USB_BENCH`), motors stay blocked until explicitly enabled with `bench_usb 1`, and CLI `bench <throttle> <steer> [ms]` is bounded to 5000 ms max.
