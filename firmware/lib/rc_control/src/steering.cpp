#include "rc_control/steering.hpp"

#include <cmath>

namespace rc_control {

SteeringCommand compute_steering_command(float steer_norm,
                                         const ServoCalibration& cal,
                                         const VehicleGeometry& geom) {
  SteeringCommand out{};
  const float s = clampf(steer_norm, -1.0f, 1.0f);

  // CAD linkage (cad/rc_cad/suspension.py):
  //   rack = -7.8 mm steers left (+steer_norm), servo_angle = -asin(rack / HORN_R) = +40.54 deg.
  const float rack_mm = -s * geom.rack_travel_mm;
  const float ratio = (geom.horn_radius_mm > 1e-3f)
                          ? clampf(-rack_mm / geom.horn_radius_mm, -0.99f, 0.99f)
                          : 0.0f;
  float angle_deg = rad_to_deg(std::asin(ratio));

  const float max_deg = clampf(cal.max_angle_deg, 5.0f, 60.0f);
  angle_deg = clampf(angle_deg, -max_deg, max_deg);

  const float trim = clampf(cal.trim_deg, -10.0f, 10.0f);
  float servo_deg = (cal.invert ? -angle_deg : angle_deg) + trim;
  // Never exceed mechanical hard-stop envelope even with trim applied.
  servo_deg = clampf(servo_deg, -max_deg, max_deg);

  const float us_per_deg = clampf(cal.us_per_deg, 5.0f, 20.0f);
  const float raw_us = static_cast<float>(cal.center_us) + servo_deg * us_per_deg;
  const float clamped_us = clampf(raw_us,
                                  static_cast<float>(cal.min_us),
                                  static_cast<float>(cal.max_us));

  out.rack_mm = rack_mm;
  out.servo_deg = servo_deg;
  out.pulse_us = static_cast<uint16_t>(std::lround(clamped_us));
  return out;
}

} // namespace rc_control
