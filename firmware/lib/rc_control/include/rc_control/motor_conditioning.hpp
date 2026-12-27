#pragma once

#include <cstdint>

#include "rc_control/differential.hpp"

namespace rc_control {

struct MotorCalibration {
  // Per-wheel gain trim [0.5 .. 1.25] to compensate N20 motor RPM spread.
  float wheel_gain[kWheelCount] = {1.0f, 1.0f, 1.0f, 1.0f};
  // Direction inversion per wheel (left vs right motors face opposite directions in CAD).
  // Default: right-side motors inverted relative to left-side motors, tunable in NVS/CLI.
  bool wheel_invert[kWheelCount] = {false, true, false, true};
  // Minimum non-zero PWM duty to overcome PETG bushing + N20 gearbox stiction [0.0 .. 0.45].
  float min_effective_duty = 0.14f;
  // Input commands below this threshold are treated as zero.
  float zero_deadband = 0.02f;
  // Maximum duty change per second (normalized units/s, e.g. 4.0 = 0->100% in 250 ms).
  // Protects the 3D-printed PETG coupler and 6 V buck from simultaneous stall spikes.
  // Set to 0.0 to disable slew limiting.
  float slew_rate_per_sec = 5.0f;
};

struct ConditionedWheelOutput {
  float duty[kWheelCount] = {0.0f, 0.0f, 0.0f, 0.0f}; // Signed [-1, +1] ready for H-bridge
  WheelDecay decay[kWheelCount] = {
      WheelDecay::CoastHiZ, WheelDecay::CoastHiZ, WheelDecay::CoastHiZ, WheelDecay::CoastHiZ};
};

class MotorConditioner {
public:
  void reset();
  ConditionedWheelOutput update(const DiffOutput& diff,
                                const MotorCalibration& cal,
                                float dt_sec);

private:
  float prev_cmd_[kWheelCount] = {0.0f, 0.0f, 0.0f, 0.0f};
};

} // namespace rc_control
