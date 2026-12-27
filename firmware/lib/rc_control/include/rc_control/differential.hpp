#pragma once

#include <cstddef>
#include <cstdint>

#include "rc_control/geometry.hpp"

namespace rc_control {

constexpr std::size_t kDiffCurvePoints = 9; // |steer| = 0.000, 0.125, ..., 1.000
constexpr std::size_t kDiffProfileSlots = 8;

enum class DiffMode : uint8_t {
  Ackermann = 0,     // Geometric 4WD with tunable k (and speed-dependent k_low -> k_high)
  Locked = 1,        // Spool: all wheels equal (still honors front_rear_bias)
  OpenCoast = 2,     // Geometric/k + freewheels (Hi-Z) inner wheel(s) above turn threshold
  OverdriveTurn = 3, // Crawler front/outer overdrive + inner-rear dig/drag on turns
  PivotAssist = 4,   // Blends into counter-rotating inner wheels at high steering lock
  CustomCurve = 5,   // Fully programmable 9-point turning curves per wheel role
};

enum class WheelDecay : uint8_t {
  DriveSlowDecay = 0, // Active PWM (slow decay / brake): linear speed & hill-hold
  DriveFastDecay = 1, // Coast PWM (fast decay): lower drag
  CoastHiZ = 2,       // Both driver inputs LOW (freewheel)
  BrakeShort = 3,     // Both driver inputs HIGH (electromagnetic brake / crawler dig hold)
};

enum class ReverseDiffMode : uint8_t {
  Geometric = 0,       // Mirror kinematic differential when reversing
  LockedInReverse = 1, // Equalize all wheels when throttle < 0
};

enum class CurveRole : uint8_t {
  InnerFront = 0,
  OuterFront = 1,
  InnerRear = 2,
  OuterRear = 3,
};

// Piecewise-linear wheel multiplier curves indexed by |steer| in [0.0, 1.0]
// across kDiffCurvePoints equally spaced knots (step 0.125).
// Values are signed multipliers relative to throttle v0:
//   > 0.0 : drive in throttle direction
//   = 0.0 : stop (CoastHiZ or BrakeShort depending on zero_cmd_brake)
//   < 0.0 : counter-rotate wheel (crawler dig / tight pivot)
struct WheelCurveTable {
  float inner_front[kDiffCurvePoints];
  float outer_front[kDiffCurvePoints];
  float inner_rear[kDiffCurvePoints];
  float outer_rear[kDiffCurvePoints];

  float* role_data(CurveRole role);
  const float* role_data(CurveRole role) const;
};

struct DiffConfig {
  DiffMode mode = DiffMode::Ackermann;

  // Differential strength k from docs/plan.md: target_i = v0 + k * (v_geo_i - v0).
  // k_low_speed applies at |throttle| = 0, interpolating to k_high_speed at |throttle| = 1.
  // Set k_low_speed == k_high_speed for a constant k.
  float k_low_speed = 1.0f;
  float k_high_speed = 1.0f;

  // Front/rear axle split in [-1.0, +1.0]:
  //   0.0 = 50/50 4WD, +0.2 = front overdrive, -0.2 = rear bias, +1 = FWD, -1 = RWD.
  float front_rear_bias = 0.0f;

  // OverdriveTurn mode parameters:
  float overdrive_gain = 0.25f; // Extra front/outer boost at full lock [0..1]
  float inner_dig_gain = 0.85f; // Inner-rear reduction at full lock [0..2] (1=stop, >1=reverse)

  // OpenCoast mode parameters:
  float open_coast_steer_threshold = 0.45f; // |steer| threshold to coast inner wheel
  bool open_coast_front_too = false;        // False: coast inner rear; True: coast both inner wheels

  // PivotAssist mode parameters:
  float pivot_steer_threshold = 0.70f; // |steer| where inner counter-rotation blends in
  float pivot_strength = 1.0f;         // 0..2: 1.0 reaches -1x inner speed at full lock
  bool pivot_in_place = false;         // Opt-in zero-throttle tank spin at high steer
  float pivot_in_place_speed = 0.45f;  // Max speed when spinning in place

  // Motor driver decay & reverse policy:
  WheelDecay default_decay = WheelDecay::DriveSlowDecay;
  bool zero_cmd_brake = false; // If true, near-zero wheel target uses BrakeShort (dig/hill-hold)
  ReverseDiffMode reverse_mode = ReverseDiffMode::Geometric;

  // Unified saturation ceiling across all four wheels (scaled together to preserve ratios).
  float max_wheel_cmd = 1.0f;

  // Active when mode == DiffMode::CustomCurve.
  WheelCurveTable custom_curves = make_geometric_curve_table(VehicleGeometry{});

  static WheelCurveTable make_geometric_curve_table(const VehicleGeometry& geom, float k = 1.0f);
  static WheelCurveTable make_flat_curve_table(float value = 1.0f);
};

struct DiffOutput {
  float wheel_cmd[kWheelCount] = {0.0f, 0.0f, 0.0f, 0.0f};
  WheelDecay decay[kWheelCount] = {
      WheelDecay::CoastHiZ, WheelDecay::CoastHiZ, WheelDecay::CoastHiZ, WheelDecay::CoastHiZ};
  float fl_angle_deg = 0.0f;
  float fr_angle_deg = 0.0f;
  float effective_k = 0.0f;
  float scale_factor = 1.0f;
  bool saturated = false;
};

// Built-in named profiles for slots 0..7.
// 0: Geometric (k=1.0), 1: Locked (spool), 2: Agile (speed-dependent vectoring),
// 3: CrawlerDig (front overdrive + inner-rear dig), 4: Pivot (pivot assist),
// 5: OpenCoast (freewheel inner rear), 6: User1 (custom curve), 7: User2 (custom curve).
DiffConfig make_preset_profile(uint8_t slot, const VehicleGeometry& geom = VehicleGeometry{});
const char* preset_profile_name(uint8_t slot);
const char* diff_mode_name(DiffMode mode);
const char* wheel_decay_name(WheelDecay decay);

// Clamps all fields of DiffConfig to safe, finite operating bounds.
DiffConfig sanitize_diff_config(const DiffConfig& cfg);

// Evaluates a 9-point curve at normalized |steer| in [0, 1] via piecewise-linear interpolation.
float sample_wheel_curve(const float knots[kDiffCurvePoints], float abs_steer);

// Computes all four wheel commands and decay modes for one control tick.
// Optional k_override_value (if use_k_override == true) overrides k_low/k_high live
// (for example from a potentiometer on the handheld controller).
DiffOutput compute_differential(float throttle_norm,
                                float steer_norm,
                                const DiffConfig& config,
                                const VehicleGeometry& geom = VehicleGeometry{},
                                bool use_k_override = false,
                                float k_override_value = 1.0f);

} // namespace rc_control
