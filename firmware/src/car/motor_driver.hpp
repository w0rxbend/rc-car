#pragma once

#include "rc_control/motor_conditioning.hpp"

namespace rc_car {

// Drives all 4 N20 wheel motors through 2x DRV8833 using all 8 ESP32-S3 LEDC channels
// at 20 kHz, 10-bit resolution, with hardware STBY (nSLEEP) gating on GPIO 12.
class MotorDriver {
public:
  // Initializes STBY LOW (drivers asleep) and configures all 8 LEDC channels to 0% duty.
  bool begin();

  // Enables or disables both DRV8833 drivers via STBY (nSLEEP).
  // Disabling immediately zeros all outputs and pulls STBY LOW.
  void set_enabled(bool enabled);
  bool is_enabled() const { return enabled_; }

  // Immediately sets all 4 channels to coast and disables STBY.
  void emergency_stop();

  // Applies conditioned signed duties [-1, +1] and per-wheel decay modes (FL, FR, RL, RR).
  void apply(const rc_control::ConditionedWheelOutput& cmd);

private:
  void set_wheel_channel(int wheel_idx, float signed_duty, rc_control::WheelDecay decay);
  void set_pin_duty(int ledc_ch, uint32_t duty);

  bool initialized_ = false;
  bool enabled_ = false;
};

} // namespace rc_car
