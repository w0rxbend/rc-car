#pragma once

#include <cstdint>

namespace rc_control {

enum class Wheel : uint8_t {
  FL = 0,
  FR = 1,
  RL = 2,
  RR = 3,
};

constexpr int kWheelCount = 4;

// Mechanical ground truth matching cad/rc_cad/params.py and docs/design/spec.md.
// Car frame: +X forward, +Y left, +Z up.
// Steering sign: +1.0 = full left turn (+yaw), -1.0 = full right turn (-yaw).
struct VehicleGeometry {
  float wheelbase_mm = 250.0f;       // WHEELBASE
  float track_mm = 210.0f;           // TRACK
  float tire_od_mm = 100.0f;         // TIRE_OD (88.0f fallback)
  float motor_no_load_rpm = 300.0f;  // N20 6 V 300 rpm
  float rack_travel_mm = 7.8f;       // RACK_TRAVEL
  float horn_radius_mm = 12.0f;      // HORN_R
  float max_inner_wheel_deg = 25.1f; // Front inner wheel at full rack travel
  float max_outer_wheel_deg = 20.6f; // Front outer wheel at full rack travel
  float max_servo_deg = 40.54f;      // asin(7.8 / 12.0) deg

  float half_track_mm() const { return track_mm * 0.5f; }
  float max_speed_mps() const;
};

struct FrontWheelAngles {
  float fl_rad = 0.0f;
  float fr_rad = 0.0f;
  float fl_deg = 0.0f;
  float fr_deg = 0.0f;
  float center_rad = 0.0f;
  float curvature_inv_mm = 0.0f; // Signed 1/R in mm^-1 (+ left, - right)
};

// Maps normalized steering command [-1, +1] (+ left, - right) to the actual
// front-axle linkage angles (73% Ackermann: 25.1 deg inner, 20.6 deg outer)
// and equivalent bicycle curvature.
FrontWheelAngles compute_front_wheel_angles(float steer_norm, const VehicleGeometry& geom);

// Computes zero-slip geometric rolling speed ratios v_i / v_center for all four
// wheels (FL, FR, RL, RR) using rigid-body kinematics projected onto each wheel's
// actual steered heading. Singularity-free through steer == 0.
void compute_geometric_wheel_ratios(float steer_norm,
                                    const VehicleGeometry& geom,
                                    float out_ratios[kWheelCount],
                                    FrontWheelAngles* out_angles = nullptr);

float clampf(float v, float lo, float hi);
float deg_to_rad(float deg);
float rad_to_deg(float rad);

} // namespace rc_control
