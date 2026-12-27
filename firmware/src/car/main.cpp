#include <Arduino.h>

#include "battery_sensor.hpp"
#include "config_store.hpp"
#include "motor_driver.hpp"
#include "rc_control/differential.hpp"
#include "rc_control/motor_conditioning.hpp"
#include "rc_control/safety.hpp"
#include "rc_control/steering.hpp"
#include "serial_cli.hpp"
#include "steering_servo.hpp"

#if defined(RC_RADIO_BLE)
#include "ble_gamepad.hpp"
#include "rc_control/hid_gamepad.hpp"
#else
#include "radio_link.hpp"
#include "rc_control/protocol.hpp"
#endif

namespace {

constexpr uint32_t kControlPeriodMs = 10; // 100 Hz control loop
constexpr uint32_t kBatteryPeriodMs = 50; // 20 Hz battery sampling
#if !defined(RC_RADIO_BLE)
constexpr uint32_t kTelemetryPeriodMs = 100; // 10 Hz ESP-NOW telemetry TX
#endif

rc_car::ConfigStore g_store;
rc_car::CarConfig g_cfg;
rc_car::MotorDriver g_motors;
rc_car::SteeringServo g_servo;
rc_car::BatterySensor g_batt_sensor;
rc_car::SerialCli g_cli;

rc_control::BatteryMonitor g_batt_monitor;
rc_control::MotorConditioner g_conditioner;

rc_control::DiffOutput g_last_diff{};
rc_car::BenchCommand g_bench{};

uint32_t g_last_control_ms = 0;
uint32_t g_last_battery_ms = 0;

#if defined(RC_RADIO_BLE)
rc_car::BleGamepadLink g_ble;
rc_control::GamepadMapper g_gamepad_mapper;
rc_control::GamepadState g_last_pad{};
uint32_t g_last_ble_rx_ms = 0;
bool g_prev_ble_connected = false;
float g_speed_limit = 1.0f;
#else
rc_car::RadioLink g_radio;
rc_control::FailsafeWatchdog g_failsafe(rc_control::kDefaultFailsafeTimeoutMs);
rc_control::DriveCommandPacket g_last_drive{};
uint32_t g_last_telemetry_ms = 0;
uint16_t g_telemetry_seq = 0;
#endif

#if !defined(RC_RADIO_BLE)
void handle_live_config_packets() {
  rc_control::DiffConfigPacket cfg_pkt{};
  if (g_radio.pop_diff_config(cfg_pkt)) {
    const uint8_t slot = static_cast<uint8_t>(cfg_pkt.profile_slot % rc_control::kDiffProfileSlots);
    const auto existing_curves = g_cfg.profiles[slot].custom_curves;
    g_cfg.profiles[slot] = rc_control::sanitize_diff_config(cfg_pkt.config);
    g_cfg.profiles[slot].custom_curves = existing_curves;
    if (cfg_pkt.activate_slot) {
      g_cfg.active_profile = slot;
    }
    if (cfg_pkt.save_to_nvs) {
      g_store.save(g_cfg);
    }
  }

  rc_control::DiffCurvePacket curve_pkt{};
  if (g_radio.pop_diff_curve(curve_pkt)) {
    const uint8_t slot = static_cast<uint8_t>(curve_pkt.profile_slot % rc_control::kDiffProfileSlots);
    float* dst = g_cfg.profiles[slot].custom_curves.role_data(curve_pkt.role);
    for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
      dst[i] = curve_pkt.knots[i];
    }
    if (curve_pkt.set_mode_custom) {
      g_cfg.profiles[slot].mode = rc_control::DiffMode::CustomCurve;
    }
    g_cfg.profiles[slot] = rc_control::sanitize_diff_config(g_cfg.profiles[slot]);
    if (curve_pkt.activate_slot) {
      g_cfg.active_profile = slot;
    }
    if (curve_pkt.save_to_nvs) {
      g_store.save(g_cfg);
    }
  }
}

void send_telemetry(uint32_t now_ms) {
  rc_control::TelemetryPacket pkt{};
  pkt.seq = ++g_telemetry_seq;
  pkt.battery_mv = g_batt_monitor.filtered_mv();
  pkt.battery_state = g_batt_monitor.state();
  pkt.active_profile = g_cfg.active_profile;
  pkt.active_mode = g_cfg.profiles[g_cfg.active_profile].mode;
  pkt.failsafe_active = g_failsafe.is_timed_out(now_ms) && !g_bench.active;
  pkt.armed = g_motors.is_enabled();
  for (int i = 0; i < rc_control::kWheelCount; ++i) {
    pkt.wheel_cmd[i] = g_last_diff.wheel_cmd[i];
  }
  pkt.steer_deg = 0.5f * (g_last_diff.fl_angle_deg + g_last_diff.fr_angle_deg);
  pkt.effective_k = g_last_diff.effective_k;
  const uint32_t age = g_failsafe.age_ms(now_ms);
  pkt.rx_age_ms = (age > 65535u) ? 65535u : static_cast<uint16_t>(age);
  g_radio.send_telemetry(pkt);
}
#endif

void step_control_loop(uint32_t now_ms, float dt_sec) {
  // Expire bounded bench drive test using wrap-safe unsigned subtraction.
  if (g_bench.active && static_cast<uint32_t>(now_ms - g_bench.start_ms) >= g_bench.duration_ms) {
    g_bench.active = false;
  }

  const bool batt_ok = g_batt_monitor.motors_allowed(g_cfg.allow_usb_bench_drive);

  float cmd_throttle = 0.0f;
  float cmd_steer = 0.0f;
  bool steer_active = false;
  bool drive_armed = false;
  bool use_live_k = false;
  float live_k = 1.0f;
  bool force_lock = false;
  bool force_pivot_in_place = false;
  float speed_cap = 1.0f;

#if defined(RC_RADIO_BLE)
  const bool ble_conn = g_ble.is_connected();
  if (ble_conn != g_prev_ble_connected) {
    g_prev_ble_connected = ble_conn;
    if (ble_conn) {
      g_gamepad_mapper.reset(); // Always start disarmed on connect
      const auto st = g_ble.status();
      Serial.printf("\n[BLE] Connected: '%s' (press Start to arm, B to e-stop)\n> ",
                    st.device_name[0] ? st.device_name : "BLE Gamepad");
    } else {
      g_gamepad_mapper.disarm();
      g_last_pad = rc_control::GamepadState{};
      Serial.print("\n[BLE] Disconnected -> FAILSAFE (motors stopped)\n> ");
    }
  }

  if (ble_conn) {
    rc_control::GamepadState pad{};
    if (g_ble.read_state(pad, g_last_ble_rx_ms)) {
      g_last_pad = pad;
      const auto act = g_gamepad_mapper.update(pad, g_cfg.gamepad_cfg);
      g_speed_limit = act.speed_limit;

      // Live differential profile & tuning controls directly from the KK2 Pro gamepad.
      if (act.profile_delta != 0) {
        const int next = (static_cast<int>(g_cfg.active_profile) + act.profile_delta +
                          static_cast<int>(rc_control::kDiffProfileSlots)) %
                         static_cast<int>(rc_control::kDiffProfileSlots);
        g_cfg.active_profile = static_cast<uint8_t>(next);
        Serial.printf("\n[DIFF] Profile [%u] %s (%s)\n> ",
                      g_cfg.active_profile,
                      rc_control::preset_profile_name(g_cfg.active_profile),
                      rc_control::diff_mode_name(g_cfg.profiles[g_cfg.active_profile].mode));
      }
      if (act.k_delta != 0.0f) {
        auto& d = g_cfg.profiles[g_cfg.active_profile];
        d.k_low_speed += act.k_delta;
        d.k_high_speed += act.k_delta;
        d = rc_control::sanitize_diff_config(d);
        Serial.printf("\n[DIFF] k=%.2f->%.2f\n> ", d.k_low_speed, d.k_high_speed);
      }
      if (act.bias_delta != 0.0f) {
        auto& d = g_cfg.profiles[g_cfg.active_profile];
        d.front_rear_bias += act.bias_delta;
        d = rc_control::sanitize_diff_config(d);
        Serial.printf("\n[DIFF] F/R bias=%+.2f\n> ", d.front_rear_bias);
      }
      if (act.estop_triggered) {
        g_bench.active = false;
      }

      if (act.armed) {
        g_bench.active = false;
      }

      if (!g_bench.active) {
        steer_active = true; // Allow steering check while connected even before arming motors
        cmd_steer = act.steer;
        drive_armed = act.armed;
        cmd_throttle = act.throttle;
        force_lock = act.temp_diff_lock;
        force_pivot_in_place = act.pivot_enable;
        speed_cap = act.speed_limit;
      }
    }
  }
#else
  rc_control::DriveCommandPacket rx_drive{};
  uint32_t rx_ms = 0;
  if (g_radio.pop_drive(rx_drive, rx_ms)) {
    g_last_drive = rx_drive;
    g_failsafe.feed(rx_ms);
    if ((rx_drive.flags & rc_control::DriveFlags::kSelectProfile) != 0u) {
      g_cfg.active_profile = static_cast<uint8_t>(rx_drive.profile_slot % rc_control::kDiffProfileSlots);
    }
    if ((rx_drive.flags & rc_control::DriveFlags::kArmed) != 0u) {
      g_bench.active = false;
    }
  }

  const bool radio_timed_out = g_failsafe.is_timed_out(now_ms);
  const bool estop = (!g_bench.active) && ((g_last_drive.flags & rc_control::DriveFlags::kEstop) != 0u);
  const bool radio_armed = (!radio_timed_out) && (!estop) &&
                           ((g_last_drive.flags & rc_control::DriveFlags::kArmed) != 0u);
  if (!g_bench.active && radio_armed) {
    steer_active = true;
    drive_armed = true;
    cmd_throttle = g_last_drive.throttle;
    cmd_steer = g_last_drive.steer;
    use_live_k = (g_last_drive.flags & rc_control::DriveFlags::kUseLiveK) != 0u;
    live_k = g_last_drive.live_k;
    force_pivot_in_place = (g_last_drive.flags & rc_control::DriveFlags::kPivotEnable) != 0u;
  }
#endif

  if (g_bench.active) {
    steer_active = true;
    drive_armed = true;
    cmd_throttle = g_bench.throttle;
    cmd_steer = g_bench.steer;
  }

  const auto steer_cmd = rc_control::compute_steering_command(
      steer_active ? cmd_steer : 0.0f,
      g_cfg.servo_cal,
      g_cfg.geometry);
  g_servo.set_pulse_us(steer_cmd.pulse_us);

  if (!(batt_ok && drive_armed)) {
    g_motors.emergency_stop();
    g_conditioner.reset();
    g_last_diff = rc_control::DiffOutput{};
    return;
  }

  rc_control::DiffConfig eff_diff = g_cfg.profiles[g_cfg.active_profile];
  if (force_lock) {
    eff_diff.mode = rc_control::DiffMode::Locked;
  }
  if (force_pivot_in_place) {
    eff_diff.pivot_in_place = true;
  }

  const float batt_scale = g_batt_monitor.drive_limit_scale(g_cfg.allow_usb_bench_drive);
  const float eff_ceiling = (batt_scale < speed_cap) ? batt_scale : speed_cap;
  if (eff_ceiling < eff_diff.max_wheel_cmd) {
    eff_diff.max_wheel_cmd = eff_ceiling;
  }

  g_last_diff = rc_control::compute_differential(
      cmd_throttle, cmd_steer, eff_diff, g_cfg.geometry, use_live_k, live_k);

  const auto conditioned = g_conditioner.update(g_last_diff, g_cfg.motor_cal, dt_sec);
  g_motors.set_enabled(true);
  g_motors.apply(conditioned);
}

} // namespace

void setup() {
  // 1. Safe hardware boot FIRST: keep both DRV8833 drivers asleep (STBY=LOW).
  g_motors.begin();

  Serial.begin(115200);
  delay(100);

  // 2. Load NVS configuration (falls back to factory presets if blank/corrupt).
  g_store.begin();
  g_store.load(g_cfg);

  // 3. Center steering servo and initialize battery ADC + active radio link.
  const auto center = rc_control::compute_steering_command(0.0f, g_cfg.servo_cal, g_cfg.geometry);
  g_servo.begin(center.pulse_us);
  g_batt_sensor.begin(g_cfg.battery_divider_scale);
  g_batt_monitor.update(g_batt_sensor.read_pack_voltage_v());

#if defined(RC_RADIO_BLE)
  g_ble.begin(g_cfg.bind_controller_mac, g_cfg.controller_mac);
#else
  g_radio.begin(g_cfg.bind_controller_mac, g_cfg.controller_mac);
#endif

  g_cli.begin();

  const uint32_t now = millis();
  g_last_control_ms = now;
  g_last_battery_ms = now;
#if !defined(RC_RADIO_BLE)
  g_last_telemetry_ms = now;
#endif
}

void loop() {
  const uint32_t now = millis();

  if (static_cast<uint32_t>(now - g_last_battery_ms) >= kBatteryPeriodMs) {
    g_last_battery_ms = now;
    g_batt_monitor.update(g_batt_sensor.read_pack_voltage_v());
  }

#if !defined(RC_RADIO_BLE)
  handle_live_config_packets();
#endif

  const uint32_t dt_ms = static_cast<uint32_t>(now - g_last_control_ms);
  if (dt_ms >= kControlPeriodMs) {
    g_last_control_ms = now;
    step_control_loop(now, static_cast<float>(dt_ms) * 0.001f);
  }

#if !defined(RC_RADIO_BLE)
  if (static_cast<uint32_t>(now - g_last_telemetry_ms) >= kTelemetryPeriodMs) {
    g_last_telemetry_ms = now;
    send_telemetry(now);
  }
#endif

  rc_car::CarRuntimeView view{};
  view.armed = g_motors.is_enabled();
  view.drivers_enabled = g_motors.is_enabled();
  view.servo_pulse_us = g_servo.last_pulse_us();
  view.last_diff = g_last_diff;
  view.battery = &g_batt_monitor;
#if defined(RC_RADIO_BLE)
  view.failsafe_active = (!g_ble.is_connected()) && (!g_bench.active);
  view.rx_age_ms = g_ble.is_connected() ? static_cast<uint32_t>(now - g_last_ble_rx_ms) : 0xFFFFFFFFu;
  view.speed_limit = g_speed_limit;
  view.ble = &g_ble;
  view.last_pad = g_last_pad;
#else
  view.failsafe_active = g_failsafe.is_timed_out(now) && !g_bench.active;
  view.rx_age_ms = g_failsafe.age_ms(now);
  view.radio = &g_radio;
#endif
  g_cli.poll(g_cfg, g_store, g_batt_sensor, g_bench, view);
}
