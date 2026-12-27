#include "rc_control/geometry.hpp"

#include <cmath>

namespace rc_control {

namespace {
constexpr float kPi = 3.14159265358979323846f;
}

float clampf(float v, float lo, float hi) {
  if (!std::isfinite(v)) {
    return 0.0f;
  }
  if (v < lo) {
    return lo;
  }
  if (v > hi) {
    return hi;
  }
  return v;
}

float deg_to_rad(float deg) {
  return deg * (kPi / 180.0f);
}

float rad_to_deg(float rad) {
  return rad * (180.0f / kPi);
}

float VehicleGeometry::max_speed_mps() const {
  const float circumference_m = (tire_od_mm * 0.001f) * kPi;
  return (motor_no_load_rpm / 60.0f) * circumference_m;
}

FrontWheelAngles compute_front_wheel_angles(float steer_norm, const VehicleGeometry& geom) {
  FrontWheelAngles out{};
  const float s = clampf(steer_norm, -1.0f, 1.0f);
  const float u = std::fabs(s);
  if (u < 1e-6f) {
    return out;
  }

  // Smooth C1-continuous fit to the CAD rack-and-tie-rod linkage:
  //   0 deg at steer = 0,
  //   25.1 deg inner / 20.6 deg outer at |steer| = 1 (~73% Ackermann).
  const float mid_deg = 0.5f * (geom.max_inner_wheel_deg + geom.max_outer_wheel_deg);
  const float asym_deg = 0.5f * (geom.max_inner_wheel_deg - geom.max_outer_wheel_deg);
  const float inner_deg = u * mid_deg + u * u * asym_deg;
  const float outer_deg = u * mid_deg - u * u * asym_deg;

  const float sign = (s >= 0.0f) ? 1.0f : -1.0f;
  if (s >= 0.0f) {
    // Turning left (+Y): FL is inner, FR is outer.
    out.fl_deg = inner_deg;
    out.fr_deg = outer_deg;
  } else {
    // Turning right (-Y): FR is inner, FL is outer.
    out.fl_deg = -outer_deg;
    out.fr_deg = -inner_deg;
  }

  out.fl_rad = deg_to_rad(out.fl_deg);
  out.fr_rad = deg_to_rad(out.fr_deg);

  // Equivalent bicycle curvature via mean cotangent:
  // cot(delta_c) = 0.5 * (cot(delta_in) + cot(delta_out))
  const float tan_in = std::tan(deg_to_rad(inner_deg));
  const float tan_out = std::tan(deg_to_rad(outer_deg));
  const float denom = tan_in + tan_out;
  if (denom > 1e-6f && geom.wheelbase_mm > 1e-3f) {
    const float tan_eff = (2.0f * tan_in * tan_out) / denom;
    out.center_rad = sign * std::atan(tan_eff);
    out.curvature_inv_mm = sign * tan_eff / geom.wheelbase_mm;
  }

  return out;
}

void compute_geometric_wheel_ratios(float steer_norm,
                                    const VehicleGeometry& geom,
                                    float out_ratios[kWheelCount],
                                    FrontWheelAngles* out_angles) {
  const FrontWheelAngles angles = compute_front_wheel_angles(steer_norm, geom);
  if (out_angles != nullptr) {
    *out_angles = angles;
  }

  const float k = angles.curvature_inv_mm;
  const float L = geom.wheelbase_mm;
  const float ht = geom.half_track_mm();

  // Reference speed at the geometric center of the car (x = L/2, y = 0)
  // measured from the rear axle midpoint.
  const float center_term = k * (L * 0.5f);
  const float ref = std::sqrt(1.0f + center_term * center_term);
  const float inv_ref = (ref > 1e-6f) ? (1.0f / ref) : 1.0f;

  // Rigid-body planar velocity at wheel (x_i, y_i) relative to rear axle center,
  // projected onto each wheel's rolling heading (cos(delta_i), sin(delta_i)):
  //   v_i / v_rear = (1 - k * y_i) * cos(delta_i) + (k * x_i) * sin(delta_i)
  const float fl_proj = (1.0f - k * ht) * std::cos(angles.fl_rad) + (k * L) * std::sin(angles.fl_rad);
  const float fr_proj = (1.0f + k * ht) * std::cos(angles.fr_rad) + (k * L) * std::sin(angles.fr_rad);
  const float rl_proj = (1.0f - k * ht);
  const float rr_proj = (1.0f + k * ht);

  out_ratios[static_cast<int>(Wheel::FL)] = fl_proj * inv_ref;
  out_ratios[static_cast<int>(Wheel::FR)] = fr_proj * inv_ref;
  out_ratios[static_cast<int>(Wheel::RL)] = rl_proj * inv_ref;
  out_ratios[static_cast<int>(Wheel::RR)] = rr_proj * inv_ref;
}

} // namespace rc_control
