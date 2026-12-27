#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "rc_control/controller_input.hpp"
#include "rc_control/differential.hpp"
#include "rc_control/geometry.hpp"
#include "rc_control/hid_gamepad.hpp"
#include "rc_control/motor_conditioning.hpp"
#include "rc_control/protocol.hpp"
#include "rc_control/safety.hpp"
#include "rc_control/steering.hpp"

namespace {

int g_tests_run = 0;
int g_tests_failed = 0;

void fail_msg(const char* test_name, int line, const char* expr) {
  std::fprintf(stderr, "FAIL [%s:%d]: %s\n", test_name, line, expr);
  ++g_tests_failed;
}

#define CHECK(expr)                               \
  do {                                            \
    if (!(expr)) {                                \
      fail_msg(__func__, __LINE__, #expr);        \
      return;                                     \
    }                                             \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
  do {                                                                           \
    const double _va = static_cast<double>(a);                                   \
    const double _vb = static_cast<double>(b);                                   \
    if (std::fabs(_va - _vb) > static_cast<double>(tol)) {                       \
      std::fprintf(stderr, "FAIL [%s:%d]: |%s (%.6f) - %s (%.6f)| > %.6f\n",     \
                   __func__, __LINE__, #a, _va, #b, _vb, static_cast<double>(tol)); \
      ++g_tests_failed;                                                          \
      return;                                                                    \
    }                                                                            \
  } while (0)

void run_test(const char* name, void (*fn)()) {
  const int before = g_tests_failed;
  ++g_tests_run;
  fn();
  if (g_tests_failed == before) {
    std::printf("PASS %s\n", name);
  }
}

void test_geometry_matches_cad() {
  rc_control::VehicleGeometry g{};
  CHECK_NEAR(g.wheelbase_mm, 250.0f, 1e-4f);
  CHECK_NEAR(g.track_mm, 210.0f, 1e-4f);
  CHECK_NEAR(g.max_speed_mps(), 1.5708f, 1e-3f);

  // Full left lock: inner FL = 25.1 deg, outer FR = 20.6 deg.
  const auto left = rc_control::compute_front_wheel_angles(1.0f, g);
  CHECK_NEAR(left.fl_deg, 25.1f, 1e-3f);
  CHECK_NEAR(left.fr_deg, 20.6f, 1e-3f);
  CHECK(left.curvature_inv_mm > 0.0f);

  // Full right lock: exact mirror.
  const auto right = rc_control::compute_front_wheel_angles(-1.0f, g);
  CHECK_NEAR(right.fl_deg, -20.6f, 1e-3f);
  CHECK_NEAR(right.fr_deg, -25.1f, 1e-3f);
  CHECK_NEAR(right.curvature_inv_mm, -left.curvature_inv_mm, 1e-6f);

  // Straight ahead: singularity-free, all ratios == 1.0.
  float r0[4] = {};
  rc_control::compute_geometric_wheel_ratios(0.0f, g, r0);
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(r0[i], 1.0f, 1e-6f);
  }

  // Left turn: RL (inner rear) < FL (inner front) < 1.0 < RR (outer rear) < FR (outer front).
  float rl[4] = {};
  rc_control::compute_geometric_wheel_ratios(1.0f, g, rl);
  CHECK(rl[2] < rl[0]);
  CHECK(rl[0] < 1.0f);
  CHECK(1.0f < rl[3]);
  CHECK(rl[3] < rl[1]);

  // Right turn mirrors left turn exactly.
  float rr[4] = {};
  rc_control::compute_geometric_wheel_ratios(-1.0f, g, rr);
  CHECK_NEAR(rr[0], rl[1], 1e-5f);
  CHECK_NEAR(rr[1], rl[0], 1e-5f);
  CHECK_NEAR(rr[2], rl[3], 1e-5f);
  CHECK_NEAR(rr[3], rl[2], 1e-5f);
}

void test_diff_ackermann_k_and_unified_scaling() {
  rc_control::VehicleGeometry g{};
  rc_control::DiffConfig cfg = rc_control::make_preset_profile(0, g);

  // k = 0 behaves like a locked spool.
  cfg.k_low_speed = 0.0f;
  cfg.k_high_speed = 0.0f;
  const auto locked = rc_control::compute_differential(0.6f, 1.0f, cfg, g);
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(locked.wheel_cmd[i], 0.6f, 1e-5f);
  }

  // k = 1 geometric at moderate throttle (unsaturated).
  cfg.k_low_speed = 1.0f;
  cfg.k_high_speed = 1.0f;
  const auto geo = rc_control::compute_differential(0.5f, 1.0f, cfg, g);
  CHECK(!geo.saturated);
  CHECK_NEAR(geo.scale_factor, 1.0f, 1e-5f);
  CHECK(geo.wheel_cmd[2] < geo.wheel_cmd[0]);
  CHECK(geo.wheel_cmd[0] < geo.wheel_cmd[3]);
  CHECK(geo.wheel_cmd[3] < geo.wheel_cmd[1]);

  // Unified scaling at full throttle preserves exact wheel ratios.
  const auto full = rc_control::compute_differential(1.0f, 1.0f, cfg, g);
  CHECK(full.saturated);
  CHECK(full.scale_factor < 1.0f);
  CHECK_NEAR(full.wheel_cmd[1], 1.0f, 1e-5f); // Outer front hits ceiling 1.0
  CHECK_NEAR(full.wheel_cmd[2] / full.wheel_cmd[1],
             geo.wheel_cmd[2] / geo.wheel_cmd[1], 1e-4f);
  CHECK_NEAR(full.wheel_cmd[0] / full.wheel_cmd[1],
             geo.wheel_cmd[0] / geo.wheel_cmd[1], 1e-4f);
  CHECK_NEAR(full.wheel_cmd[3] / full.wheel_cmd[1],
             geo.wheel_cmd[3] / geo.wheel_cmd[1], 1e-4f);

  // k > 1 overdrives outer wheels and slows inner wheels even more than k = 1.
  cfg.k_low_speed = 2.0f;
  cfg.k_high_speed = 2.0f;
  const auto over = rc_control::compute_differential(0.5f, 1.0f, cfg, g);
  CHECK(over.wheel_cmd[1] > geo.wheel_cmd[1]);
  CHECK(over.wheel_cmd[2] < geo.wheel_cmd[2]);
}

void test_diff_speed_dependent_k_and_bias() {
  rc_control::DiffConfig cfg{};
  cfg.mode = rc_control::DiffMode::Ackermann;
  cfg.k_low_speed = 2.0f;
  cfg.k_high_speed = 1.0f;

  const auto slow = rc_control::compute_differential(0.2f, 1.0f, cfg);
  const auto fast = rc_control::compute_differential(0.8f, 1.0f, cfg);
  CHECK_NEAR(slow.effective_k, 1.8f, 1e-4f);
  CHECK_NEAR(fast.effective_k, 1.2f, 1e-4f);

  // Live k override supersedes k_low/k_high schedule.
  const auto over = rc_control::compute_differential(0.5f, 1.0f, cfg, rc_control::VehicleGeometry{}, true, 0.5f);
  CHECK_NEAR(over.effective_k, 0.5f, 1e-4f);

  // Front/rear torque bias straight ahead.
  cfg.front_rear_bias = 0.25f;
  const auto fwd_bias = rc_control::compute_differential(0.5f, 0.0f, cfg);
  CHECK_NEAR(fwd_bias.wheel_cmd[0], 0.625f, 1e-4f);
  CHECK_NEAR(fwd_bias.wheel_cmd[1], 0.625f, 1e-4f);
  CHECK_NEAR(fwd_bias.wheel_cmd[2], 0.375f, 1e-4f);
  CHECK_NEAR(fwd_bias.wheel_cmd[3], 0.375f, 1e-4f);
}

void test_diff_open_coast_mode() {
  rc_control::DiffConfig cfg = rc_control::make_preset_profile(5); // OpenCoast
  cfg.open_coast_steer_threshold = 0.40f;
  cfg.open_coast_front_too = false;

  // Below threshold: all four wheels driven.
  const auto gentle = rc_control::compute_differential(0.6f, 0.25f, cfg);
  CHECK(gentle.decay[2] != rc_control::WheelDecay::CoastHiZ);

  // Above threshold left turn: RL freewheels (CoastHiZ) with 0 command.
  const auto sharp_left = rc_control::compute_differential(0.6f, 0.80f, cfg);
  CHECK_NEAR(sharp_left.wheel_cmd[2], 0.0f, 1e-5f);
  CHECK(sharp_left.decay[2] == rc_control::WheelDecay::CoastHiZ);
  CHECK(sharp_left.wheel_cmd[0] > 0.0f);
  CHECK(sharp_left.wheel_cmd[1] > 0.0f);
  CHECK(sharp_left.wheel_cmd[3] > 0.0f);

  // Right turn with front_too enabled: both FR and RR coast.
  cfg.open_coast_front_too = true;
  const auto sharp_right = rc_control::compute_differential(0.6f, -0.80f, cfg);
  CHECK(sharp_right.decay[1] == rc_control::WheelDecay::CoastHiZ);
  CHECK(sharp_right.decay[3] == rc_control::WheelDecay::CoastHiZ);
  CHECK(sharp_right.wheel_cmd[0] > 0.0f);
  CHECK(sharp_right.wheel_cmd[2] > 0.0f);
}

void test_diff_overdrive_dig_and_pivot() {
  // CrawlerDig: at full left lock with inner_dig_gain = 1.0, RL hits 0 and actively brakes.
  rc_control::DiffConfig dig = rc_control::make_preset_profile(3);
  dig.inner_dig_gain = 1.0f;
  dig.zero_cmd_brake = true;
  const auto d_out = rc_control::compute_differential(0.5f, 1.0f, dig);
  CHECK_NEAR(d_out.wheel_cmd[2], 0.0f, 1e-4f);
  CHECK(d_out.decay[2] == rc_control::WheelDecay::BrakeShort);
  CHECK(d_out.wheel_cmd[1] > d_out.wheel_cmd[0]);

  // LockedInReverse policy on CrawlerDig keeps reverse wheels equal.
  dig.front_rear_bias = 0.0f;
  const auto rev = rc_control::compute_differential(-0.5f, 1.0f, dig);
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(rev.wheel_cmd[i], -0.5f, 1e-4f);
  }

  // PivotAssist while driving: at full left lock, inner wheels counter-rotate (< 0).
  rc_control::DiffConfig piv = rc_control::make_preset_profile(4);
  const auto p_drive = rc_control::compute_differential(0.5f, 1.0f, piv);
  CHECK(p_drive.wheel_cmd[2] < 0.0f); // RL counter-rotates
  CHECK(p_drive.wheel_cmd[1] > 0.0f); // FR drives forward
  CHECK(p_drive.wheel_cmd[3] > 0.0f); // RR drives forward

  // Spin-in-place disabled by default -> zero throttle yields zero output.
  const auto p_stopped = rc_control::compute_differential(0.0f, 1.0f, piv);
  for (int i = 0; i < 4; ++i) {
    CHECK_NEAR(p_stopped.wheel_cmd[i], 0.0f, 1e-5f);
  }

  // Spin-in-place enabled: left turn spins left wheels backward, right wheels forward.
  piv.pivot_in_place = true;
  const auto p_spin = rc_control::compute_differential(0.0f, 1.0f, piv);
  CHECK_NEAR(p_spin.wheel_cmd[0], -piv.pivot_in_place_speed, 1e-4f);
  CHECK_NEAR(p_spin.wheel_cmd[2], -piv.pivot_in_place_speed, 1e-4f);
  CHECK_NEAR(p_spin.wheel_cmd[1], +piv.pivot_in_place_speed, 1e-4f);
  CHECK_NEAR(p_spin.wheel_cmd[3], +piv.pivot_in_place_speed, 1e-4f);
}

void test_diff_custom_programmable_curves() {
  rc_control::DiffConfig cfg{};
  cfg.mode = rc_control::DiffMode::CustomCurve;
  cfg.zero_cmd_brake = true;

  // Program an explicit custom turn behavior:
  // inner_rear goes from +1.0 down to -0.50 (reverses on sharp turn),
  // outer_front ramps up to +1.40, inner_front stays at +0.80, outer_rear stays at +1.10.
  const float k_if[9] = {1.00f, 0.98f, 0.95f, 0.92f, 0.90f, 0.88f, 0.85f, 0.82f, 0.80f};
  const float k_of[9] = {1.00f, 1.05f, 1.10f, 1.15f, 1.20f, 1.25f, 1.30f, 1.35f, 1.40f};
  const float k_ir[9] = {1.00f, 0.80f, 0.60f, 0.30f, 0.00f, -0.10f, -0.25f, -0.40f, -0.50f};
  const float k_or[9] = {1.00f, 1.01f, 1.02f, 1.04f, 1.05f, 1.06f, 1.08f, 1.09f, 1.10f};
  std::memcpy(cfg.custom_curves.inner_front, k_if, sizeof(k_if));
  std::memcpy(cfg.custom_curves.outer_front, k_of, sizeof(k_of));
  std::memcpy(cfg.custom_curves.inner_rear, k_ir, sizeof(k_ir));
  std::memcpy(cfg.custom_curves.outer_rear, k_or, sizeof(k_or));

  // Mid-turn left (steer = +0.5 -> knot index 4): RL == 0.0 with BrakeShort!
  const auto mid_l = rc_control::compute_differential(0.5f, 0.5f, cfg);
  CHECK_NEAR(mid_l.wheel_cmd[0], 0.45f, 1e-4f);  // 0.5 * 0.90
  CHECK_NEAR(mid_l.wheel_cmd[1], 0.60f, 1e-4f);  // 0.5 * 1.20
  CHECK_NEAR(mid_l.wheel_cmd[2], 0.00f, 1e-4f);  // 0.5 * 0.00
  CHECK(mid_l.decay[2] == rc_control::WheelDecay::BrakeShort);
  CHECK_NEAR(mid_l.wheel_cmd[3], 0.525f, 1e-4f); // 0.5 * 1.05

  // Full right turn (steer = -1.0 -> knot 8, mirrored): RR counter-rotates at -0.25.
  const auto full_r = rc_control::compute_differential(0.5f, -1.0f, cfg);
  CHECK_NEAR(full_r.wheel_cmd[0], 0.70f, 1e-4f);  // FL is outer front (0.5 * 1.40)
  CHECK_NEAR(full_r.wheel_cmd[1], 0.40f, 1e-4f);  // FR is inner front (0.5 * 0.80)
  CHECK_NEAR(full_r.wheel_cmd[2], 0.55f, 1e-4f);  // RL is outer rear  (0.5 * 1.10)
  CHECK_NEAR(full_r.wheel_cmd[3], -0.25f, 1e-4f); // RR is inner rear  (0.5 * -0.50)

  // Piecewise linear interpolation halfway between knots 0 (1.00) and 1 (0.80) -> 0.90.
  const auto interp = rc_control::compute_differential(0.5f, 0.0625f, cfg);
  CHECK_NEAR(interp.wheel_cmd[2], 0.45f, 1e-4f);
}

void test_motor_conditioning_and_slew() {
  rc_control::MotorConditioner cond;
  rc_control::MotorCalibration cal{};
  cal.min_effective_duty = 0.20f;
  cal.zero_deadband = 0.05f;
  cal.slew_rate_per_sec = 4.0f; // 0.04 per 10 ms tick
  cal.wheel_invert[0] = false;
  cal.wheel_invert[1] = true;
  cal.wheel_invert[2] = false;
  cal.wheel_invert[3] = true;

  rc_control::DiffOutput d{};
  for (int i = 0; i < 4; ++i) {
    d.wheel_cmd[i] = 1.0f;
    d.decay[i] = rc_control::WheelDecay::DriveSlowDecay;
  }

  // After 10 ms tick, logical command is slew-limited to 0.04 (< deadband 0.05 -> 0).
  const auto t1 = cond.update(d, cal, 0.01f);
  CHECK_NEAR(t1.duty[0], 0.0f, 1e-5f);

  // After 2nd tick (0.08 > deadband), stiction compensation jumps to >= min_effective_duty
  // and right-side wheels are inverted.
  const auto t2 = cond.update(d, cal, 0.01f);
  CHECK(t2.duty[0] >= 0.20f);
  CHECK_NEAR(t2.duty[1], -t2.duty[0], 1e-5f);
  CHECK_NEAR(t2.duty[3], -t2.duty[2], 1e-5f);
}

void test_steering_servo_clamping() {
  rc_control::ServoCalibration cal{};
  rc_control::VehicleGeometry geom{};

  const auto center = rc_control::compute_steering_command(0.0f, cal, geom);
  CHECK_NEAR(center.rack_mm, 0.0f, 1e-4f);
  CHECK_NEAR(center.servo_deg, 0.0f, 1e-4f);
  CHECK(center.pulse_us == 1500);

  const auto full_l = rc_control::compute_steering_command(1.0f, cal, geom);
  CHECK_NEAR(full_l.rack_mm, -7.8f, 1e-3f);
  CHECK_NEAR(full_l.servo_deg, 40.5f, 0.1f);
  CHECK(full_l.pulse_us >= 1940 && full_l.pulse_us <= 1960);

  // Trim must never push servo past max_angle_deg mechanical hard stop.
  cal.trim_deg = 8.0f;
  const auto trimmed = rc_control::compute_steering_command(1.0f, cal, geom);
  CHECK_NEAR(trimmed.servo_deg, cal.max_angle_deg, 1e-4f);
}

void test_failsafe_wraparound_and_battery() {
  rc_control::FailsafeWatchdog wd(250);
  CHECK(wd.is_timed_out(0)); // Never received packet -> timed out.

  // Test 32-bit millis() wraparound from 0xFFFFFF9Cu across 0.
  const uint32_t t0 = 0xFFFFFF9Cu; // 100 ms before rollover
  wd.feed(t0);
  CHECK(!wd.is_timed_out(t0 + 100u)); // Exactly at rollover (0)
  CHECK(!wd.is_timed_out(t0 + 249u)); // 149 ms past rollover
  CHECK(wd.is_timed_out(t0 + 250u));  // 150 ms past rollover -> timed out!

  // Battery monitor: USB bench, Normal, Warning, Cutoff with hysteresis.
  rc_control::BatteryConfig bc{};
  bc.ema_alpha = 1.0f; // Instantaneous for state-machine testing
  rc_control::BatteryMonitor bm(bc);

  CHECK(bm.update(0.1f) == rc_control::BatteryState::UsbBench);
  CHECK(!bm.motors_allowed(false));
  CHECK(bm.motors_allowed(true));

  CHECK(bm.update(15.2f) == rc_control::BatteryState::Normal);
  CHECK_NEAR(bm.drive_limit_scale(false), 1.0f, 1e-4f);

  CHECK(bm.update(13.1f) == rc_control::BatteryState::Warning);
  CHECK_NEAR(bm.drive_limit_scale(false), 0.5f, 1e-4f);

  CHECK(bm.update(12.3f) == rc_control::BatteryState::Cutoff);
  CHECK(!bm.motors_allowed(true));

  // Voltage rebound to 12.8 V stays latched in Cutoff (needs >= 13.0 V).
  CHECK(bm.update(12.8f) == rc_control::BatteryState::Cutoff);
  CHECK(bm.update(13.1f) == rc_control::BatteryState::Warning);
  CHECK(bm.update(13.6f) == rc_control::BatteryState::Normal);
}

void test_protocol_roundtrip_and_crc_rejection() {
  uint8_t buf[rc_control::kMaxPacketBytes];

  // Drive packet roundtrip.
  rc_control::DriveCommandPacket d_in{};
  d_in.seq = 42;
  d_in.throttle = 0.75f;
  d_in.steer = -0.50f;
  d_in.live_k = 1.65f;
  d_in.flags = rc_control::DriveFlags::kArmed | rc_control::DriveFlags::kUseLiveK;
  d_in.profile_slot = 3;

  const std::size_t d_len = rc_control::encode_drive_packet(d_in, buf, sizeof(buf));
  CHECK(d_len > 0);
  rc_control::DriveCommandPacket d_out{};
  CHECK(rc_control::decode_drive_packet(buf, d_len, d_out));
  CHECK(d_out.seq == 42);
  CHECK_NEAR(d_out.throttle, 0.75f, 1e-3f);
  CHECK_NEAR(d_out.steer, -0.50f, 1e-3f);
  CHECK_NEAR(d_out.live_k, 1.65f, 2e-3f);
  CHECK(d_out.flags == d_in.flags);
  CHECK(d_out.profile_slot == 3);

  // Flip one bit -> CRC must reject.
  buf[7] ^= 0x01u;
  CHECK(!rc_control::decode_drive_packet(buf, d_len, d_out));

  // DiffConfig packet roundtrip.
  rc_control::DiffConfigPacket c_in{};
  c_in.seq = 7;
  c_in.profile_slot = 4;
  c_in.activate_slot = true;
  c_in.save_to_nvs = true;
  c_in.config = rc_control::make_preset_profile(4);
  c_in.config.front_rear_bias = -0.15f;
  const std::size_t c_len = rc_control::encode_diff_config_packet(c_in, buf, sizeof(buf));
  CHECK(c_len > 0);
  rc_control::DiffConfigPacket c_out{};
  CHECK(rc_control::decode_diff_config_packet(buf, c_len, c_out));
  CHECK(c_out.profile_slot == 4);
  CHECK(c_out.activate_slot && c_out.save_to_nvs);
  CHECK(c_out.config.mode == rc_control::DiffMode::PivotAssist);
  CHECK_NEAR(c_out.config.front_rear_bias, -0.15f, 2e-3f);

  // DiffCurve packet roundtrip.
  rc_control::DiffCurvePacket cv_in{};
  cv_in.seq = 99;
  cv_in.profile_slot = 6;
  cv_in.role = rc_control::CurveRole::InnerRear;
  cv_in.set_mode_custom = true;
  cv_in.save_to_nvs = true;
  for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
    cv_in.knots[i] = 1.0f - 0.25f * static_cast<float>(i);
  }
  const std::size_t cv_len = rc_control::encode_diff_curve_packet(cv_in, buf, sizeof(buf));
  CHECK(cv_len > 0);
  rc_control::DiffCurvePacket cv_out{};
  CHECK(rc_control::decode_diff_curve_packet(buf, cv_len, cv_out));
  CHECK(cv_out.profile_slot == 6);
  CHECK(cv_out.role == rc_control::CurveRole::InnerRear);
  for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
    CHECK_NEAR(cv_out.knots[i], cv_in.knots[i], 2e-3f);
  }

  // Telemetry packet roundtrip.
  rc_control::TelemetryPacket t_in{};
  t_in.seq = 1234;
  t_in.battery_mv = 14820;
  t_in.battery_state = rc_control::BatteryState::Normal;
  t_in.active_profile = 2;
  t_in.active_mode = rc_control::DiffMode::Ackermann;
  t_in.failsafe_active = false;
  t_in.armed = true;
  t_in.wheel_cmd[0] = 0.61f;
  t_in.wheel_cmd[1] = 0.89f;
  t_in.wheel_cmd[2] = 0.52f;
  t_in.wheel_cmd[3] = 0.82f;
  t_in.steer_deg = 22.8f;
  t_in.effective_k = 1.45f;
  t_in.rx_age_ms = 18;

  const std::size_t t_len = rc_control::encode_telemetry_packet(t_in, buf, sizeof(buf));
  CHECK(t_len > 0);
  rc_control::TelemetryPacket t_out{};
  CHECK(rc_control::decode_telemetry_packet(buf, t_len, t_out));
  CHECK(t_out.battery_mv == 14820);
  CHECK(t_out.active_profile == 2);
  CHECK(t_out.armed && !t_out.failsafe_active);
  CHECK_NEAR(t_out.wheel_cmd[1], 0.89f, 1e-3f);
  CHECK_NEAR(t_out.effective_k, 1.45f, 2e-2f);
}

void test_controller_input_shaping() {
  rc_control::AxisConfig cfg{};
  CHECK_NEAR(rc_control::normalize_axis(2048, cfg), 0.0f, 1e-5f);
  CHECK_NEAR(rc_control::normalize_axis(2100, cfg), 0.0f, 1e-5f); // inside deadband
  CHECK_NEAR(rc_control::normalize_axis(4095, cfg), 1.0f, 1e-4f);
  CHECK_NEAR(rc_control::normalize_axis(0, cfg), -1.0f, 1e-4f);

  // Expo softens mid-stick response relative to linear.
  const float mid = rc_control::normalize_axis(3072, cfg);
  CHECK(mid > 0.0f && mid < 0.5f);
}

void test_hid_xbox_kk2pro_descriptor_and_report() {
  // Real-world Xbox Wireless Controller / KK2 Pro (iOS & X-Input BLE) HID Report Map (Report ID 0x01):
  //   LX/LY (u16 0..65535), RX/RY as Z/Rz (u16 0..65535), LT/RT as Simulation Brake/Accel (u10 + 6 pad),
  //   Hat Switch (u4 1..8 + 4 pad), 15 Buttons (u1 + 1 pad), Consumer AC Back (u1 + 7 pad).
  static const uint8_t kXboxReportMap[] = {
      0x05, 0x01,       // Usage Page (Generic Desktop)
      0x09, 0x05,       // Usage (Gamepad)
      0xA1, 0x01,       // Collection (Application)
      0x85, 0x01,       //   Report ID (1)
      0x09, 0x01,       //   Usage (Pointer)
      0xA1, 0x00,       //   Collection (Physical)
      0x09, 0x30,       //     Usage (X)
      0x09, 0x31,       //     Usage (Y)
      0x15, 0x00,       //     Logical Min (0)
      0x26, 0xFF, 0xFF, //     Logical Max (65535, unsigned quirk!)
      0x75, 0x10,       //     Report Size (16)
      0x95, 0x02,       //     Report Count (2)
      0x81, 0x02,       //     Input (Data, Var, Abs)
      0xC0,             //   End Collection
      0x09, 0x01,       //   Usage (Pointer)
      0xA1, 0x00,       //   Collection (Physical)
      0x09, 0x32,       //     Usage (Z)  -> RX
      0x09, 0x35,       //     Usage (Rz) -> RY
      0x15, 0x00,       //     Logical Min (0)
      0x26, 0xFF, 0xFF, //     Logical Max (65535)
      0x75, 0x10,       //     Report Size (16)
      0x95, 0x02,       //     Report Count (2)
      0x81, 0x02,       //     Input (Data, Var, Abs)
      0xC0,             //   End Collection
      0x05, 0x02,       //   Usage Page (Simulation Controls)
      0x09, 0xC5,       //   Usage (Brake) -> LT
      0x15, 0x00,       //   Logical Min (0)
      0x26, 0xFF, 0x03, //   Logical Max (1023)
      0x75, 0x0A,       //   Report Size (10)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0x75, 0x06,       //   Report Size (6)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x03,       //   Input (Const)
      0x09, 0xC4,       //   Usage (Accelerator) -> RT
      0x15, 0x00,       //   Logical Min (0)
      0x26, 0xFF, 0x03, //   Logical Max (1023)
      0x75, 0x0A,       //   Report Size (10)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0x75, 0x06,       //   Report Size (6)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x03,       //   Input (Const)
      0x05, 0x01,       //   Usage Page (Generic Desktop)
      0x09, 0x39,       //   Usage (Hat Switch)
      0x15, 0x01,       //   Logical Min (1)
      0x25, 0x08,       //   Logical Max (8)
      0x75, 0x04,       //   Report Size (4)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x42,       //   Input (Data, Var, Abs, Null)
      0x75, 0x04,       //   Report Size (4)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x03,       //   Input (Const)
      0x05, 0x09,       //   Usage Page (Button)
      0x19, 0x01,       //   Usage Min (1)
      0x29, 0x0F,       //   Usage Max (15)
      0x15, 0x00,       //   Logical Min (0)
      0x25, 0x01,       //   Logical Max (1)
      0x75, 0x01,       //   Report Size (1)
      0x95, 0x0F,       //   Report Count (15)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0x75, 0x01,       //   Report Size (1)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x03,       //   Input (Const)
      0x05, 0x0C,       //   Usage Page (Consumer)
      0x0A, 0x24, 0x02, //   Usage (AC Back)
      0x75, 0x01,       //   Report Size (1)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x02,       //   Input (Data, Var, Abs)
      0x75, 0x07,       //   Report Size (7)
      0x95, 0x01,       //   Report Count (1)
      0x81, 0x03,       //   Input (Const)
      0xC0              // End Collection
  };

  rc_control::HidGamepadParser parser;
  CHECK(parser.parse_report_map(kXboxReportMap, sizeof(kXboxReportMap)));
  CHECK(parser.summary().parsed);
  CHECK(parser.summary().primary_report_id == 1);
  CHECK(parser.summary().lx.logical_max == 65535);
  CHECK(parser.summary().lt.present && parser.summary().rt.present);
  CHECK(parser.summary().button_count == 15);
  CHECK(parser.summary().back_consumer.present);

  // Construct 16-byte input payload (after Report ID 0x01):
  //   LX=0 (full left), LY=0 (full up), RX=32768 (center), RY=65535 (full down),
  //   LT=512 (~50%), RT=1023 (100%), Hat=3 (East/Right),
  //   Buttons: A(bit0) + RB(bit7) + Start(bit11) = 0x0881, Consumer AC Back=1.
  const uint8_t payload[16] = {
      0x00, 0x00, // LX = 0
      0x00, 0x00, // LY = 0 (+1.0 up)
      0x00, 0x80, // RX = 32768
      0xFF, 0xFF, // RY = 65535 (-1.0 down)
      0x00, 0x02, // LT = 512
      0xFF, 0x03, // RT = 1023
      0x03,       // Hat = 3 (Right)
      0x81, 0x08, // A + RB + Start
      0x01        // AC Back
  };

  rc_control::GamepadState st{};
  CHECK(parser.decode_input_report(1, payload, sizeof(payload), st));
  CHECK(st.valid);
  CHECK_NEAR(st.lx, -1.0f, 1e-3f);
  CHECK_NEAR(st.ly, +1.0f, 1e-3f);
  CHECK_NEAR(st.rx, 0.0f, 1e-3f);
  CHECK_NEAR(st.ry, -1.0f, 1e-3f);
  CHECK_NEAR(st.lt, 0.50f, 2e-3f);
  CHECK_NEAR(st.rt, 1.00f, 1e-3f);
  CHECK(st.dpad_right && !st.dpad_left && !st.dpad_up && !st.dpad_down);
  CHECK(st.btn_a && st.btn_rb && st.btn_start && st.btn_back);
  CHECK(!st.btn_b && !st.btn_x && !st.btn_y && !st.btn_lb);

  // Fallback Xbox decoder must produce identical values without a parsed map.
  rc_control::GamepadState fb{};
  CHECK(rc_control::HidGamepadParser::decode_xbox_ble_fallback(payload, sizeof(payload), fb));
  CHECK_NEAR(fb.lx, st.lx, 1e-4f);
  CHECK_NEAR(fb.rt, st.rt, 1e-4f);
  CHECK(fb.btn_a == st.btn_a && fb.btn_start == st.btn_start && fb.btn_back == st.btn_back);
}

void test_hid_generic_8bit_gamepad_descriptor() {
  // Generic Android/D-Input BLE descriptor: 8-bit unsigned sticks X,Y,Z,Rz (0..255),
  // 0..7 Hat (8=null), 10 dense buttons + 6 pad.
  static const uint8_t kGenericMap[] = {
      0x05, 0x01, 0x09, 0x05, 0xA1, 0x01,
      0x09, 0x30, 0x09, 0x31, 0x09, 0x32, 0x09, 0x35,
      0x15, 0x00, 0x26, 0xFF, 0x00, 0x75, 0x08, 0x95, 0x04, 0x81, 0x02,
      0x09, 0x39, 0x15, 0x00, 0x25, 0x07, 0x75, 0x04, 0x95, 0x01, 0x81, 0x42,
      0x75, 0x04, 0x95, 0x01, 0x81, 0x03,
      0x05, 0x09, 0x19, 0x01, 0x29, 0x0A, 0x15, 0x00, 0x25, 0x01, 0x75, 0x01, 0x95, 0x0A, 0x81, 0x02,
      0x75, 0x06, 0x95, 0x01, 0x81, 0x03,
      0xC0
  };
  rc_control::HidGamepadParser parser;
  CHECK(parser.parse_report_map(kGenericMap, sizeof(kGenericMap)));
  CHECK(!parser.summary().has_report_ids);
  CHECK(parser.summary().button_count == 10);

  // X=255 (+1 right), Y=0 (+1 up), Z=128 (0), Rz=255 (-1 down), Hat=0 (North/Up),
  // Dense buttons: X(bit2) + Start(bit7) = 0x0084.
  const uint8_t data[7] = {255, 0, 128, 255, 0x00, 0x84, 0x00};
  rc_control::GamepadState st{};
  CHECK(parser.decode_input_report(0, data, sizeof(data), st));
  CHECK_NEAR(st.lx, +1.0f, 1e-2f);
  CHECK_NEAR(st.ly, +1.0f, 1e-2f);
  CHECK_NEAR(st.ry, -1.0f, 1e-2f);
  CHECK(st.dpad_up && !st.dpad_down);
  CHECK(st.btn_x && st.btn_start && !st.btn_a);
}

void test_gamepad_mapper_arming_and_diff_controls() {
  rc_control::GamepadMapper mapper;
  rc_control::GamepadMapperConfig cfg{};
  cfg.drive_style = rc_control::GamepadDriveStyle::Triggers;

  rc_control::GamepadState pad{};
  pad.valid = true;

  // Starts disarmed; throttle ignored while disarmed.
  pad.rt = 0.8f;
  auto act = mapper.update(pad, cfg);
  CHECK(!act.armed);
  CHECK_NEAR(act.throttle, 0.0f, 1e-5f);

  // Arming interlock: pressing Start while RT is held MUST NOT arm!
  pad.btn_start = true;
  act = mapper.update(pad, cfg);
  CHECK(!act.armed);

  // Release Start and RT, then press Start -> arms cleanly!
  pad.btn_start = false;
  pad.rt = 0.0f;
  mapper.update(pad, cfg);
  pad.btn_start = true;
  act = mapper.update(pad, cfg);
  CHECK(act.armed);
  pad.btn_start = false;

  // Left stick full left (lx = -1.0) -> +1.0 steer; RT = 1.0 -> +1.0 throttle.
  pad.lx = -1.0f;
  pad.rt = 1.0f;
  pad.btn_x = true; // temporary diff lock
  pad.btn_a = true; // pivot enable
  pad.btn_rb = true;
  pad.dpad_up = true;
  pad.dpad_right = true;
  pad.btn_y = true; // speed step 100% -> 75%
  act = mapper.update(pad, cfg);
  CHECK(act.armed);
  CHECK_NEAR(act.steer, +1.0f, 1e-4f);
  CHECK_NEAR(act.throttle, +1.0f, 1e-4f);
  CHECK(act.temp_diff_lock && act.pivot_enable);
  CHECK(act.profile_delta == +1);
  CHECK_NEAR(act.k_delta, +0.10f, 1e-5f);
  CHECK_NEAR(act.bias_delta, +0.05f, 1e-5f);
  CHECK_NEAR(act.speed_limit, 0.75f, 1e-4f);

  // Holding RB/D-Pad/Y on the next tick must NOT re-trigger edge events.
  act = mapper.update(pad, cfg);
  CHECK(act.profile_delta == 0);
  CHECK_NEAR(act.k_delta, 0.0f, 1e-5f);
  CHECK_NEAR(act.bias_delta, 0.0f, 1e-5f);
  CHECK_NEAR(act.speed_limit, 0.75f, 1e-4f);

  // Pressing B immediately disarms (E-stop).
  pad.btn_b = true;
  act = mapper.update(pad, cfg);
  CHECK(!act.armed && act.estop_triggered);
  CHECK_NEAR(act.throttle, 0.0f, 1e-5f);
}

} // namespace

int main() {
  run_test("geometry_matches_cad", test_geometry_matches_cad);
  run_test("diff_ackermann_k_and_unified_scaling", test_diff_ackermann_k_and_unified_scaling);
  run_test("diff_speed_dependent_k_and_bias", test_diff_speed_dependent_k_and_bias);
  run_test("diff_open_coast_mode", test_diff_open_coast_mode);
  run_test("diff_overdrive_dig_and_pivot", test_diff_overdrive_dig_and_pivot);
  run_test("diff_custom_programmable_curves", test_diff_custom_programmable_curves);
  run_test("motor_conditioning_and_slew", test_motor_conditioning_and_slew);
  run_test("steering_servo_clamping", test_steering_servo_clamping);
  run_test("failsafe_wraparound_and_battery", test_failsafe_wraparound_and_battery);
  run_test("protocol_roundtrip_and_crc_rejection", test_protocol_roundtrip_and_crc_rejection);
  run_test("controller_input_shaping", test_controller_input_shaping);
  run_test("hid_xbox_kk2pro_descriptor_and_report", test_hid_xbox_kk2pro_descriptor_and_report);
  run_test("hid_generic_8bit_gamepad_descriptor", test_hid_generic_8bit_gamepad_descriptor);
  run_test("gamepad_mapper_arming_and_diff_controls", test_gamepad_mapper_arming_and_diff_controls);

  std::printf("\nSummary: %d tests run, %d failed\n", g_tests_run, g_tests_failed);
  return (g_tests_failed == 0) ? 0 : 1;
}
