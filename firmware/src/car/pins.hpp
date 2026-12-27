#pragma once

#include <cstdint>

namespace rc_car::pins {

// Exact ESP32-S3 car pin map from docs/plan.md.
// Avoids boot pins (0, 3, 45, 46), USB (19, 20), octal PSRAM (35-37) and LED (48).

// DRV8833 #1 (left side) - LEDC channels 0..3
constexpr int kMotorFlIn1 = 4;
constexpr int kMotorFlIn2 = 5;
constexpr int kMotorRlIn1 = 6;
constexpr int kMotorRlIn2 = 7;

// DRV8833 #2 (right side) - LEDC channels 4..7
constexpr int kMotorFrIn1 = 15;
constexpr int kMotorFrIn2 = 16;
constexpr int kMotorRrIn1 = 17;
constexpr int kMotorRrIn2 = 18;

// Optional I2C IMU bus
constexpr int kI2cSda = 8;
constexpr int kI2cScl = 9;

// Battery voltage divider (100k / 22k, 100 nF to GND) -> ADC1_CHANNEL_9 on ESP32-S3
constexpr int kBatteryAdcGpio = 10;

// Steering SG90 servo -> MCPWM Unit 0, Generator 0A (all 8 LEDC channels used by motors)
constexpr int kSteeringServoGpio = 11;

// Shared STBY (nSLEEP) for both DRV8833 boards (external 10k pulldown)
constexpr int kDriversStbyGpio = 12;

} // namespace rc_car::pins
