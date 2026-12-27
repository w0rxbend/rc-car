#pragma once

#include <cstdint>

namespace rc_car {

// Drives the front SG90 steering servo on GPIO 11 via ESP32-S3 MCPWM (50 Hz),
// leaving all 8 LEDC channels dedicated to the four wheel motors.
class SteeringServo {
public:
  bool begin(uint16_t initial_pulse_us = 1500);
  void set_pulse_us(uint16_t pulse_us);
  uint16_t last_pulse_us() const { return last_pulse_us_; }

private:
  bool initialized_ = false;
  uint16_t last_pulse_us_ = 1500;
};

} // namespace rc_car
