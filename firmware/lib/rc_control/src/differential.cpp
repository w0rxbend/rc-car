#include "rc_control/differential.hpp"

#include <cmath>

namespace rc_control {

namespace {

float sanitize_float(float v, float fallback, float lo, float hi) {
  if (!std::isfinite(v)) {
    return fallback;
  }
  return clampf(v, lo, hi);
}

} // namespace

float* WheelCurveTable::role_data(CurveRole role) {
  switch (role) {
    case CurveRole::InnerFront:
      return inner_front;
    case CurveRole::OuterFront:
      return outer_front;
    case CurveRole::InnerRear:
      return inner_rear;
    case CurveRole::OuterRear:
      return outer_rear;
  }
  return inner_rear;
}

const float* WheelCurveTable::role_data(CurveRole role) const {
  switch (role) {
    case CurveRole::InnerFront:
      return inner_front;
    case CurveRole::OuterFront:
      return outer_front;
    case CurveRole::InnerRear:
      return inner_rear;
    case CurveRole::OuterRear:
      return outer_rear;
  }
  return inner_rear;
}

WheelCurveTable DiffConfig::make_geometric_curve_table(const VehicleGeometry& geom, float k) {
  WheelCurveTable table{};
  const float k_clamped = clampf(k, -1.0f, 4.0f);
  for (std::size_t i = 0; i < kDiffCurvePoints; ++i) {
    const float u = static_cast<float>(i) / static_cast<float>(kDiffCurvePoints - 1);
    float ratios[kWheelCount];
    // Left turn (+u): FL = inner_front, FR = outer_front, RL = inner_rear, RR = outer_rear.
    compute_geometric_wheel_ratios(u, geom, ratios, nullptr);
    table.inner_front[i] = clampf(1.0f + k_clamped * (ratios[0] - 1.0f), -2.0f, 2.0f);
    table.outer_front[i] = clampf(1.0f + k_clamped * (ratios[1] - 1.0f), -2.0f, 2.0f);
    table.inner_rear[i] = clampf(1.0f + k_clamped * (ratios[2] - 1.0f), -2.0f, 2.0f);
    table.outer_rear[i] = clampf(1.0f + k_clamped * (ratios[3] - 1.0f), -2.0f, 2.0f);
  }
  return table;
}

WheelCurveTable DiffConfig::make_flat_curve_table(float value) {
  WheelCurveTable table{};
  const float v = clampf(value, -2.0f, 2.0f);
  for (std::size_t i = 0; i < kDiffCurvePoints; ++i) {
    table.inner_front[i] = v;
    table.outer_front[i] = v;
    table.inner_rear[i] = v;
    table.outer_rear[i] = v;
  }
  return table;
}

DiffConfig sanitize_diff_config(const DiffConfig& in) {
  DiffConfig c = in;
  if (static_cast<uint8_t>(c.mode) > static_cast<uint8_t>(DiffMode::CustomCurve)) {
    c.mode = DiffMode::Ackermann;
  }
  if (static_cast<uint8_t>(c.default_decay) > static_cast<uint8_t>(WheelDecay::BrakeShort)) {
    c.default_decay = WheelDecay::DriveSlowDecay;
  }
  if (static_cast<uint8_t>(c.reverse_mode) > static_cast<uint8_t>(ReverseDiffMode::LockedInReverse)) {
    c.reverse_mode = ReverseDiffMode::Geometric;
  }
  c.k_low_speed = sanitize_float(c.k_low_speed, 1.0f, -1.0f, 4.0f);
  c.k_high_speed = sanitize_float(c.k_high_speed, 1.0f, -1.0f, 4.0f);
  c.front_rear_bias = sanitize_float(c.front_rear_bias, 0.0f, -1.0f, 1.0f);
  c.overdrive_gain = sanitize_float(c.overdrive_gain, 0.25f, 0.0f, 1.0f);
  c.inner_dig_gain = sanitize_float(c.inner_dig_gain, 0.85f, 0.0f, 2.0f);
  c.open_coast_steer_threshold = sanitize_float(c.open_coast_steer_threshold, 0.45f, 0.05f, 1.0f);
  c.pivot_steer_threshold = sanitize_float(c.pivot_steer_threshold, 0.70f, 0.20f, 0.98f);
  c.pivot_strength = sanitize_float(c.pivot_strength, 1.0f, 0.0f, 2.0f);
  c.pivot_in_place_speed = sanitize_float(c.pivot_in_place_speed, 0.45f, 0.0f, 1.0f);
  c.max_wheel_cmd = sanitize_float(c.max_wheel_cmd, 1.0f, 0.10f, 1.0f);

  for (std::size_t i = 0; i < kDiffCurvePoints; ++i) {
    c.custom_curves.inner_front[i] = sanitize_float(c.custom_curves.inner_front[i], 1.0f, -2.0f, 2.0f);
    c.custom_curves.outer_front[i] = sanitize_float(c.custom_curves.outer_front[i], 1.0f, -2.0f, 2.0f);
    c.custom_curves.inner_rear[i] = sanitize_float(c.custom_curves.inner_rear[i], 1.0f, -2.0f, 2.0f);
    c.custom_curves.outer_rear[i] = sanitize_float(c.custom_curves.outer_rear[i], 1.0f, -2.0f, 2.0f);
  }
  return c;
}

float sample_wheel_curve(const float knots[kDiffCurvePoints], float abs_steer) {
  const float u = clampf(abs_steer, 0.0f, 1.0f);
  const float scaled = u * static_cast<float>(kDiffCurvePoints - 1);
  const std::size_t idx = static_cast<std::size_t>(scaled);
  if (idx >= kDiffCurvePoints - 1) {
    return clampf(knots[kDiffCurvePoints - 1], -2.0f, 2.0f);
  }
  const float frac = scaled - static_cast<float>(idx);
  const float y0 = clampf(knots[idx], -2.0f, 2.0f);
  const float y1 = clampf(knots[idx + 1], -2.0f, 2.0f);
  return y0 + frac * (y1 - y0);
}

DiffConfig make_preset_profile(uint8_t slot, const VehicleGeometry& geom) {
  DiffConfig cfg{};
  cfg.custom_curves = DiffConfig::make_geometric_curve_table(geom, 1.0f);

  switch (slot) {
    case 0: // Geometric: exact Ackermann 4WD differential (k = 1.0)
      cfg.mode = DiffMode::Ackermann;
      cfg.k_low_speed = 1.0f;
      cfg.k_high_speed = 1.0f;
      break;

    case 1: // Locked: crawler spool (k = 0.0, all wheels equal, hill-hold brake on zero)
      cfg.mode = DiffMode::Locked;
      cfg.k_low_speed = 0.0f;
      cfg.k_high_speed = 0.0f;
      cfg.zero_cmd_brake = true;
      break;

    case 2: // Agile: speed-dependent torque vectoring + slight front pull
      cfg.mode = DiffMode::Ackermann;
      cfg.k_low_speed = 1.65f;
      cfg.k_high_speed = 1.10f;
      cfg.front_rear_bias = 0.08f;
      break;

    case 3: // CrawlerDig: front overdrive + inner-rear dig/brake on tight turns
      cfg.mode = DiffMode::OverdriveTurn;
      cfg.k_low_speed = 1.25f;
      cfg.k_high_speed = 1.00f;
      cfg.front_rear_bias = 0.12f;
      cfg.overdrive_gain = 0.30f;
      cfg.inner_dig_gain = 0.95f;
      cfg.zero_cmd_brake = true;
      cfg.reverse_mode = ReverseDiffMode::LockedInReverse;
      break;

    case 4: // Pivot: counter-rotates inner wheels at high steering lock
      cfg.mode = DiffMode::PivotAssist;
      cfg.k_low_speed = 1.35f;
      cfg.k_high_speed = 1.00f;
      cfg.pivot_steer_threshold = 0.65f;
      cfg.pivot_strength = 1.15f;
      cfg.pivot_in_place = false;
      cfg.pivot_in_place_speed = 0.45f;
      cfg.reverse_mode = ReverseDiffMode::LockedInReverse;
      break;

    case 5: // OpenCoast: freewheels inner rear wheel on turns to eliminate scrub
      cfg.mode = DiffMode::OpenCoast;
      cfg.k_low_speed = 1.0f;
      cfg.k_high_speed = 1.0f;
      cfg.open_coast_steer_threshold = 0.40f;
      cfg.open_coast_front_too = false;
      cfg.default_decay = WheelDecay::DriveFastDecay;
      break;

    case 6: // User1: CustomCurve initialized with progressive crawler dig curve
      cfg.mode = DiffMode::CustomCurve;
      cfg.custom_curves = DiffConfig::make_geometric_curve_table(geom, 1.3f);
      // Taper inner rear to zero at full lock as a concrete programmable example.
      cfg.custom_curves.inner_rear[6] = 0.45f;
      cfg.custom_curves.inner_rear[7] = 0.20f;
      cfg.custom_curves.inner_rear[8] = 0.00f;
      cfg.zero_cmd_brake = true;
      break;

    case 7: // User2: CustomCurve initialized with neutral 1:1 geometric table
    default:
      cfg.mode = DiffMode::CustomCurve;
      cfg.custom_curves = DiffConfig::make_geometric_curve_table(geom, 1.0f);
      break;
  }

  return sanitize_diff_config(cfg);
}

const char* preset_profile_name(uint8_t slot) {
  switch (slot) {
    case 0: return "Geometric";
    case 1: return "Locked";
    case 2: return "Agile";
    case 3: return "CrawlerDig";
    case 4: return "Pivot";
    case 5: return "OpenCoast";
    case 6: return "User1";
    case 7: return "User2";
    default: return "Unknown";
  }
}

const char* diff_mode_name(DiffMode mode) {
  switch (mode) {
    case DiffMode::Ackermann: return "ackermann";
    case DiffMode::Locked: return "locked";
    case DiffMode::OpenCoast: return "open_coast";
    case DiffMode::OverdriveTurn: return "overdrive_turn";
    case DiffMode::PivotAssist: return "pivot_assist";
    case DiffMode::CustomCurve: return "custom_curve";
  }
  return "unknown";
}

const char* wheel_decay_name(WheelDecay decay) {
  switch (decay) {
    case WheelDecay::DriveSlowDecay: return "slow";
    case WheelDecay::DriveFastDecay: return "fast";
    case WheelDecay::CoastHiZ: return "coast";
    case WheelDecay::BrakeShort: return "brake";
  }
  return "unknown";
}

DiffOutput compute_differential(float throttle_norm,
                                float steer_norm,
                                const DiffConfig& raw_config,
                                const VehicleGeometry& geom,
                                bool use_k_override,
                                float k_override_value) {
  const DiffConfig cfg = sanitize_diff_config(raw_config);
  const float throttle = clampf(throttle_norm, -1.0f, 1.0f);
  const float steer = clampf(steer_norm, -1.0f, 1.0f);
  const float abs_t = std::fabs(throttle);
  const float abs_s = std::fabs(steer);

  DiffOutput out{};
  FrontWheelAngles angles{};
  float geo_ratios[kWheelCount];
  compute_geometric_wheel_ratios(steer, geom, geo_ratios, &angles);
  out.fl_angle_deg = angles.fl_deg;
  out.fr_angle_deg = angles.fr_deg;

  // Effective differential strength k: speed-dependent interpolation or live override.
  float k_eff = cfg.k_low_speed + abs_t * (cfg.k_high_speed - cfg.k_low_speed);
  if (use_k_override) {
    k_eff = clampf(k_override_value, -1.0f, 4.0f);
  }
  if (cfg.mode == DiffMode::Locked) {
    k_eff = 0.0f;
  }
  out.effective_k = k_eff;

  // Wheel indices for inner/outer side of the active turn.
  const bool left_turn = (steer >= 0.0f);
  const int idx_if = left_turn ? static_cast<int>(Wheel::FL) : static_cast<int>(Wheel::FR);
  const int idx_of = left_turn ? static_cast<int>(Wheel::FR) : static_cast<int>(Wheel::FL);
  const int idx_ir = left_turn ? static_cast<int>(Wheel::RL) : static_cast<int>(Wheel::RR);
  const int idx_or = left_turn ? static_cast<int>(Wheel::RR) : static_cast<int>(Wheel::RL);

  bool force_coast[kWheelCount] = {false, false, false, false};
  float target[kWheelCount] = {0.0f, 0.0f, 0.0f, 0.0f};

  // Optional LockedInReverse safety policy when backing up.
  const bool lock_reverse = (throttle < -1e-4f && cfg.reverse_mode == ReverseDiffMode::LockedInReverse);

  if (lock_reverse) {
    for (int i = 0; i < kWheelCount; ++i) {
      target[i] = throttle;
    }
  } else {
    switch (cfg.mode) {
      case DiffMode::Locked: {
        for (int i = 0; i < kWheelCount; ++i) {
          target[i] = throttle;
        }
        break;
      }

      case DiffMode::Ackermann: {
        for (int i = 0; i < kWheelCount; ++i) {
          const float v_geo = throttle * geo_ratios[i];
          target[i] = throttle + k_eff * (v_geo - throttle);
        }
        break;
      }

      case DiffMode::OpenCoast: {
        for (int i = 0; i < kWheelCount; ++i) {
          const float v_geo = throttle * geo_ratios[i];
          target[i] = throttle + k_eff * (v_geo - throttle);
        }
        if (abs_t > 1e-4f && abs_s >= cfg.open_coast_steer_threshold) {
          target[idx_ir] = 0.0f;
          force_coast[idx_ir] = true;
          if (cfg.open_coast_front_too) {
            target[idx_if] = 0.0f;
            force_coast[idx_if] = true;
          }
        }
        break;
      }

      case DiffMode::OverdriveTurn: {
        // Start from geometric Ackermann with k_eff, then shape for crawler turn-in:
        // outer front pulls harder, inner rear slows / stops / counter-rotates (dig).
        for (int i = 0; i < kWheelCount; ++i) {
          const float v_geo = throttle * geo_ratios[i];
          target[i] = throttle + k_eff * (v_geo - throttle);
        }
        if (abs_s > 1e-4f && abs_t > 1e-4f) {
          target[idx_of] *= (1.0f + cfg.overdrive_gain * abs_s);
          target[idx_if] *= (1.0f + 0.5f * cfg.overdrive_gain * abs_s);
          target[idx_or] *= (1.0f + 0.25f * cfg.overdrive_gain * abs_s);
          target[idx_ir] *= (1.0f - cfg.inner_dig_gain * abs_s);
        }
        break;
      }

      case DiffMode::PivotAssist: {
        if (abs_t < 0.05f && cfg.pivot_in_place && abs_s > cfg.pivot_steer_threshold) {
          // Pure zero-throttle spin-in-place: left turn (+steer) drives left wheels backward,
          // right wheels forward to generate +Z CCW yaw.
          const float denom = 1.0f - cfg.pivot_steer_threshold;
          const float blend = (denom > 1e-4f) ? clampf((abs_s - cfg.pivot_steer_threshold) / denom, 0.0f, 1.0f) : 1.0f;
          const float spin = blend * cfg.pivot_in_place_speed;
          target[idx_if] = -spin;
          target[idx_ir] = -spin;
          target[idx_of] = +spin;
          target[idx_or] = +spin;
        } else {
          for (int i = 0; i < kWheelCount; ++i) {
            const float v_geo = throttle * geo_ratios[i];
            target[i] = throttle + k_eff * (v_geo - throttle);
          }
          if (abs_t >= 0.05f && abs_s > cfg.pivot_steer_threshold) {
            const float denom = 1.0f - cfg.pivot_steer_threshold;
            const float blend = (denom > 1e-4f) ? clampf((abs_s - cfg.pivot_steer_threshold) / denom, 0.0f, 1.0f) : 1.0f;
            // Smoothly transition inner wheels from geometric speed toward counter-rotation.
            const float desired_inner = -throttle * cfg.pivot_strength;
            target[idx_ir] = target[idx_ir] + blend * (desired_inner - target[idx_ir]);
            target[idx_if] = target[idx_if] + (0.65f * blend) * (desired_inner - target[idx_if]);
            target[idx_of] *= (1.0f + 0.20f * blend);
            target[idx_or] *= (1.0f + 0.20f * blend);
          }
        }
        break;
      }

      case DiffMode::CustomCurve: {
        float m_if = sample_wheel_curve(cfg.custom_curves.inner_front, abs_s);
        float m_of = sample_wheel_curve(cfg.custom_curves.outer_front, abs_s);
        float m_ir = sample_wheel_curve(cfg.custom_curves.inner_rear, abs_s);
        float m_or = sample_wheel_curve(cfg.custom_curves.outer_rear, abs_s);

        // Enforce left/right symmetry exactly at zero steering so the car tracks straight
        // even if knot 0 was edited asymmetrically.
        if (abs_s < 1e-5f) {
          const float m_front = 0.5f * (m_if + m_of);
          const float m_rear = 0.5f * (m_ir + m_or);
          m_if = m_of = m_front;
          m_ir = m_or = m_rear;
        }

        target[idx_if] = throttle * m_if;
        target[idx_of] = throttle * m_of;
        target[idx_ir] = throttle * m_ir;
        target[idx_or] = throttle * m_or;
        break;
      }
    }
  }

  // Apply front/rear axle torque split (skip during zero-throttle spin-in-place).
  const bool spinning_in_place =
      (cfg.mode == DiffMode::PivotAssist && !lock_reverse && abs_t < 0.05f && cfg.pivot_in_place &&
       abs_s > cfg.pivot_steer_threshold);
  if (!spinning_in_place && std::fabs(cfg.front_rear_bias) > 1e-5f) {
    const float front_scale = 1.0f + cfg.front_rear_bias;
    const float rear_scale = 1.0f - cfg.front_rear_bias;
    target[static_cast<int>(Wheel::FL)] *= front_scale;
    target[static_cast<int>(Wheel::FR)] *= front_scale;
    target[static_cast<int>(Wheel::RL)] *= rear_scale;
    target[static_cast<int>(Wheel::RR)] *= rear_scale;
  }

  // Unified saturation scaling (docs/plan.md): if any target exceeds max_wheel_cmd,
  // scale all four wheels together to preserve the exact differential ratio.
  float max_abs = 0.0f;
  for (int i = 0; i < kWheelCount; ++i) {
    const float a = std::fabs(target[i]);
    if (a > max_abs) {
      max_abs = a;
    }
  }

  float scale = 1.0f;
  if (max_abs > cfg.max_wheel_cmd && max_abs > 1e-6f) {
    scale = cfg.max_wheel_cmd / max_abs;
    out.saturated = true;
    for (int i = 0; i < kWheelCount; ++i) {
      target[i] *= scale;
    }
  }
  out.scale_factor = scale;

  // Finalize output commands and per-wheel decay mode.
  for (int i = 0; i < kWheelCount; ++i) {
    if (force_coast[i]) {
      out.wheel_cmd[i] = 0.0f;
      out.decay[i] = WheelDecay::CoastHiZ;
    } else if (std::fabs(target[i]) < 1e-4f) {
      out.wheel_cmd[i] = 0.0f;
      out.decay[i] = cfg.zero_cmd_brake ? WheelDecay::BrakeShort : WheelDecay::CoastHiZ;
    } else {
      out.wheel_cmd[i] = clampf(target[i], -1.0f, 1.0f);
      out.decay[i] = cfg.default_decay;
    }
  }

  return out;
}

} // namespace rc_control
