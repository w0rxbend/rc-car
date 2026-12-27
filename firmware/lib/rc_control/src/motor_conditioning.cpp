#include "rc_control/motor_conditioning.hpp"

#include <cmath>

namespace rc_control {

void MotorConditioner::reset() {
  for (int i = 0; i < kWheelCount; ++i) {
    prev_cmd_[i] = 0.0f;
  }
}

ConditionedWheelOutput MotorConditioner::update(const DiffOutput& diff,
                                                const MotorCalibration& cal,
                                                float dt_sec) {
  ConditionedWheelOutput out{};
  const float min_duty = clampf(cal.min_effective_duty, 0.0f, 0.45f);
  const float deadband = clampf(cal.zero_deadband, 0.0f, 0.25f);
  const float max_delta = (cal.slew_rate_per_sec > 0.0f && dt_sec > 0.0f)
                              ? (cal.slew_rate_per_sec * dt_sec)
                              : 10.0f;

  for (int i = 0; i < kWheelCount; ++i) {
    const float gain = clampf(cal.wheel_gain[i], 0.5f, 1.25f);
    float target = clampf(diff.wheel_cmd[i] * gain, -1.0f, 1.0f);

    if (diff.decay[i] == WheelDecay::CoastHiZ || diff.decay[i] == WheelDecay::BrakeShort) {
      target = 0.0f;
    }

    // Slew-rate limit in logical wheel space (before polarity inversion).
    const float delta = target - prev_cmd_[i];
    if (delta > max_delta) {
      prev_cmd_[i] += max_delta;
    } else if (delta < -max_delta) {
      prev_cmd_[i] -= max_delta;
    } else {
      prev_cmd_[i] = target;
    }

    const float cmd = prev_cmd_[i];
    const float mag = std::fabs(cmd);

    if (mag < deadband) {
      out.duty[i] = 0.0f;
      if (diff.decay[i] == WheelDecay::BrakeShort) {
        out.decay[i] = WheelDecay::BrakeShort;
      } else {
        out.decay[i] = WheelDecay::CoastHiZ;
      }
      continue;
    }

    // Remap [deadband .. 1.0] -> [min_duty .. 1.0] to overcome N20 + PETG bushing stiction.
    const float norm = clampf((mag - deadband) / (1.0f - deadband), 0.0f, 1.0f);
    const float duty_mag = min_duty + norm * (1.0f - min_duty);
    float signed_duty = (cmd >= 0.0f) ? duty_mag : -duty_mag;
    if (cal.wheel_invert[i]) {
      signed_duty = -signed_duty;
    }

    out.duty[i] = clampf(signed_duty, -1.0f, 1.0f);
    out.decay[i] = (diff.decay[i] == WheelDecay::DriveFastDecay)
                       ? WheelDecay::DriveFastDecay
                       : WheelDecay::DriveSlowDecay;
  }

  return out;
}

} // namespace rc_control
