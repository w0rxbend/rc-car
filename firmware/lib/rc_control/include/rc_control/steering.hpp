#pragma once

#include <cstdint>

#include "rc_control/geometry.hpp"

namespace rc_control {

// SG90 steering servo mapping with hard endpoint protection for the 3D-printed rack.
// Mechanical travel: +-7.8 mm rack -> +-40.54 deg horn (HORN_R = 12 mm).
struct ServoCalibration {
  uint16_t center_us = 1500;       // Center pulse width (us)
  uint16_t min_us = 900;           // Absolute safe lower limit (us)
  uint16_t max_us = 2100;          // Absolute safe upper limit (us)
  float us_per_deg = 11.111f;      // ~1000 us / 90 deg for standard SG90
  float max_angle_deg = 40.5f;     // Mechanical travel limit from docs/design/spec.md
  float trim_deg = 0.0f;           // Center trim offset in degrees [-10 .. +10]
  bool invert = false;             // Flip if horn mounts reversed
};

struct SteeringCommand {
  float servo_deg = 0.0f;
  uint16_t pulse_us = 1500;
  float rack_mm = 0.0f;
};

// Maps normalized steering [-1, +1] (+ left, - right) through rack/horn kinematics
// (servo_angle = asin(rack / HORN_R)) to a clamped microsecond pulse for MCPWM.
SteeringCommand compute_steering_command(float steer_norm,
                                         const ServoCalibration& cal = ServoCalibration{},
                                         const VehicleGeometry& geom = VehicleGeometry{});

} // namespace rc_control
