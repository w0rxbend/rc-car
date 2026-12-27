#include "serial_cli.hpp"

#include <Arduino.h>
#include <cstdlib>
#include <cstring>

namespace rc_car {

namespace {

int tokenize(char* line, char* argv[], int max_args) {
  int argc = 0;
  char* p = line;
  while (*p != '\0' && argc < max_args) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') {
      ++p;
    }
    if (*p == '\0') {
      break;
    }
    argv[argc++] = p;
    while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') {
      ++p;
    }
    if (*p != '\0') {
      *p++ = '\0';
    }
  }
  return argc;
}

bool parse_role(const char* s, rc_control::CurveRole& out) {
  if (std::strcmp(s, "if") == 0 || std::strcmp(s, "inner_front") == 0) {
    out = rc_control::CurveRole::InnerFront;
    return true;
  }
  if (std::strcmp(s, "of") == 0 || std::strcmp(s, "outer_front") == 0) {
    out = rc_control::CurveRole::OuterFront;
    return true;
  }
  if (std::strcmp(s, "ir") == 0 || std::strcmp(s, "inner_rear") == 0) {
    out = rc_control::CurveRole::InnerRear;
    return true;
  }
  if (std::strcmp(s, "or") == 0 || std::strcmp(s, "outer_rear") == 0) {
    out = rc_control::CurveRole::OuterRear;
    return true;
  }
  return false;
}

bool parse_wheel(const char* s, int& out_idx) {
  if (std::strcmp(s, "fl") == 0) { out_idx = 0; return true; }
  if (std::strcmp(s, "fr") == 0) { out_idx = 1; return true; }
  if (std::strcmp(s, "rl") == 0) { out_idx = 2; return true; }
  if (std::strcmp(s, "rr") == 0) { out_idx = 3; return true; }
  return false;
}

bool parse_mode(const char* s, rc_control::DiffMode& out) {
  if (std::strcmp(s, "ackermann") == 0) { out = rc_control::DiffMode::Ackermann; return true; }
  if (std::strcmp(s, "locked") == 0) { out = rc_control::DiffMode::Locked; return true; }
  if (std::strcmp(s, "open_coast") == 0) { out = rc_control::DiffMode::OpenCoast; return true; }
  if (std::strcmp(s, "overdrive_turn") == 0) { out = rc_control::DiffMode::OverdriveTurn; return true; }
  if (std::strcmp(s, "pivot_assist") == 0) { out = rc_control::DiffMode::PivotAssist; return true; }
  if (std::strcmp(s, "custom_curve") == 0) { out = rc_control::DiffMode::CustomCurve; return true; }
  return false;
}

} // namespace

void SerialCli::begin() {
  len_ = 0;
  Serial.println();
#if defined(RC_RADIO_BLE)
  Serial.println("=== RC-car ESP32-S3 (BLE Gamepad + Programmable Differential) ===");
  Serial.println("Put KK2 Pro in iOS/Xbox or Windows X-Input BLE mode & hold Pair 2s.");
#else
  Serial.println("=== RC-car ESP32-S3 (ESP-NOW + Programmable Differential) ===");
#endif
  Serial.println("Type 'help' for commands.");
  Serial.print("> ");
}

void SerialCli::poll(CarConfig& cfg,
                     ConfigStore& store,
                     BatterySensor& batt_sensor,
                     BenchCommand& bench,
                     const CarRuntimeView& view) {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) {
      break;
    }
    if (ch == '\r' || ch == '\n') {
      if (len_ > 0) {
        buf_[len_] = '\0';
        Serial.println();
        execute_line(buf_, cfg, store, batt_sensor, bench, view);
        len_ = 0;
        Serial.print("> ");
      }
      continue;
    }
    if (ch == 0x08 || ch == 0x7F) {
      if (len_ > 0) {
        --len_;
        Serial.print("\b \b");
      }
      continue;
    }
    if (len_ < kLineCap - 1 && ch >= 0x20 && ch <= 0x7E) {
      buf_[len_++] = static_cast<char>(ch);
      Serial.write(static_cast<uint8_t>(ch));
    }
  }
}

void SerialCli::print_help() const {
  Serial.println("Commands:");
  Serial.println("  status | profiles | profile <0..7>");
#if defined(RC_RADIO_BLE)
  Serial.println("  bt status | bt dump | bt scan | bt bind [clear] | bt clear_bonds");
  Serial.println("  gamepad style <triggers|dual_stick|single_stick>");
  Serial.println("  gamepad deadband <0..0.35> | gamepad expo <0..1> | gamepad invert <steer|throttle> <0|1>");
#endif
  Serial.println("  diff show [slot]");
  Serial.println("  diff mode <ackermann|locked|open_coast|overdrive_turn|pivot_assist|custom_curve>");
  Serial.println("  diff k <k_val> [k_high]");
  Serial.println("  diff bias <-1..1> | diff max <0.1..1.0>");
  Serial.println("  diff overdrive <gain> [dig_gain]");
  Serial.println("  diff coast <steer_thresh> [front_too:0|1]");
  Serial.println("  diff pivot <steer_thresh> <strength> [in_place:0|1] [spin_speed]");
  Serial.println("  diff decay <slow|fast> [zero_brake:0|1]");
  Serial.println("  diff reverse <geo|locked>");
  Serial.println("  curve show [slot]");
  Serial.println("  curve set <if|of|ir|or> <v0> <v1> <v2> <v3> <v4> <v5> <v6> <v7> <v8>");
  Serial.println("  curve point <if|of|ir|or> <idx:0..8> <val>");
  Serial.println("  curve seed <k>");
  Serial.println("  preview [throttle]");
  Serial.println("  motor trim <fl|fr|rl|rr> <gain> | motor invert <fl|fr|rl|rr> <0|1>");
  Serial.println("  motor minduty <0..0.45> | motor slew <rate_per_s>");
  Serial.println("  servo center <us> | servo trim <deg> | servo invert <0|1> | servo maxdeg <deg>");
  Serial.println("  battery scale <ratio> | bench_usb <0|1>");
  Serial.println("  bench <throttle> <steer> [duration_ms<=5000] | stop");
  Serial.println("  save | reset_defaults");
}

#if defined(RC_RADIO_BLE)
void SerialCli::print_bt_status(const CarConfig& cfg, const CarRuntimeView& view) const {
  if (view.ble == nullptr) {
    Serial.println("BLE: unavailable");
    return;
  }
  const auto st = view.ble->status();
  const char* state_str = st.connected ? "CONNECTED" : (st.connecting ? "CONNECTING" : (st.scanning ? "SCANNING" : "IDLE"));
  Serial.printf("BLE: %s | name='%s' | MAC=%02X:%02X:%02X:%02X:%02X:%02X | VID=0x%04X PID=0x%04X\n",
                state_str,
                st.device_name[0] ? st.device_name : "-",
                st.peer_mac[0], st.peer_mac[1], st.peer_mac[2],
                st.peer_mac[3], st.peer_mac[4], st.peer_mac[5],
                st.vendor_id, st.product_id);
  Serial.printf("BLE: reports=%lu batt=%d%% map_parsed=%d (report_id=%u btns=%u) | bind=%s\n",
                static_cast<unsigned long>(st.report_count),
                static_cast<int>(st.battery_percent),
                st.has_report_map ? 1 : 0,
                st.descriptor.primary_report_id,
                st.descriptor.button_count,
                cfg.bind_controller_mac ? "ON" : "OFF");
  Serial.printf("Gamepad: style=%s db=%.2f expo=%.2f inv_s=%d inv_t=%d speed_cap=%.0f%%\n",
                rc_control::gamepad_drive_style_name(cfg.gamepad_cfg.drive_style),
                cfg.gamepad_cfg.stick_deadband,
                cfg.gamepad_cfg.steer_expo,
                cfg.gamepad_cfg.invert_steer ? 1 : 0,
                cfg.gamepad_cfg.invert_throttle ? 1 : 0,
                view.speed_limit * 100.0f);
}

void SerialCli::print_bt_dump(const CarRuntimeView& view) const {
  if (view.ble == nullptr) {
    Serial.println("BLE: unavailable");
    return;
  }
  const auto st = view.ble->status();
  Serial.printf("Last HID report (id=%u, len=%u, total=%lu):",
                st.last_report_id, st.last_raw_len, static_cast<unsigned long>(st.report_count));
  for (uint8_t i = 0; i < st.last_raw_len; ++i) {
    Serial.printf(" %02X", st.last_raw[i]);
  }
  Serial.println();
  const auto& p = view.last_pad;
  Serial.printf("Decoded: LX=%+.2f LY=%+.2f RX=%+.2f RY=%+.2f LT=%.2f RT=%.2f | Hat=%u (U%d D%d L%d R%d)\n",
                p.lx, p.ly, p.rx, p.ry, p.lt, p.rt,
                p.raw_hat, p.dpad_up ? 1 : 0, p.dpad_down ? 1 : 0, p.dpad_left ? 1 : 0, p.dpad_right ? 1 : 0);
  Serial.printf("Buttons: raw=0x%06lX A=%d B=%d X=%d Y=%d LB=%d RB=%d Back=%d Start=%d L3=%d R3=%d\n",
                static_cast<unsigned long>(p.raw_buttons),
                p.btn_a ? 1 : 0, p.btn_b ? 1 : 0, p.btn_x ? 1 : 0, p.btn_y ? 1 : 0,
                p.btn_lb ? 1 : 0, p.btn_rb ? 1 : 0, p.btn_back ? 1 : 0, p.btn_start ? 1 : 0,
                p.btn_l3 ? 1 : 0, p.btn_r3 ? 1 : 0);
}
#endif

void SerialCli::print_status(const CarConfig& cfg, const CarRuntimeView& view) const {
#if defined(RC_RADIO_BLE)
  print_bt_status(cfg, view);
#else
  uint8_t mac[6] = {};
  if (view.radio != nullptr) {
    view.radio->get_own_mac(mac);
  }
  Serial.printf("MAC: %02X:%02X:%02X:%02X:%02X:%02X | RX valid=%lu bad=%lu age=%lums\n",
                mac[0], mac[1], mac[2], mac[3], mac[4], mac[5],
                static_cast<unsigned long>(view.radio ? view.radio->rx_valid_count() : 0),
                static_cast<unsigned long>(view.radio ? view.radio->rx_invalid_count() : 0),
                static_cast<unsigned long>(view.rx_age_ms));
#endif
  if (view.battery != nullptr) {
    Serial.printf("Battery: %.2f V (%s) | USB bench drive: %s\n",
                  view.battery->filtered_voltage_v(),
                  rc_control::battery_state_name(view.battery->state()),
                  cfg.allow_usb_bench_drive ? "ON" : "OFF");
  }
  const auto& d = cfg.profiles[cfg.active_profile];
  Serial.printf("Profile [%u] %s | mode=%s k_eff=%.2f | armed=%d failsafe=%d stby=%d\n",
                cfg.active_profile,
                rc_control::preset_profile_name(cfg.active_profile),
                rc_control::diff_mode_name(d.mode),
                view.last_diff.effective_k,
                view.armed ? 1 : 0,
                view.failsafe_active ? 1 : 0,
                view.drivers_enabled ? 1 : 0);
  Serial.printf("Wheels: FL=%.2f(%s) FR=%.2f(%s) RL=%.2f(%s) RR=%.2f(%s) | Servo=%u us\n",
                view.last_diff.wheel_cmd[0], rc_control::wheel_decay_name(view.last_diff.decay[0]),
                view.last_diff.wheel_cmd[1], rc_control::wheel_decay_name(view.last_diff.decay[1]),
                view.last_diff.wheel_cmd[2], rc_control::wheel_decay_name(view.last_diff.decay[2]),
                view.last_diff.wheel_cmd[3], rc_control::wheel_decay_name(view.last_diff.decay[3]),
                view.servo_pulse_us);
}

void SerialCli::print_profiles(const CarConfig& cfg) const {
  for (uint8_t i = 0; i < rc_control::kDiffProfileSlots; ++i) {
    const auto& d = cfg.profiles[i];
    Serial.printf("%c [%u] %-10s mode=%-14s k=%.2f->%.2f bias=%+.2f decay=%s zero_brk=%d\n",
                  (i == cfg.active_profile) ? '*' : ' ',
                  i,
                  rc_control::preset_profile_name(i),
                  rc_control::diff_mode_name(d.mode),
                  d.k_low_speed,
                  d.k_high_speed,
                  d.front_rear_bias,
                  rc_control::wheel_decay_name(d.default_decay),
                  d.zero_cmd_brake ? 1 : 0);
  }
}

void SerialCli::print_curves(const rc_control::DiffConfig& d, uint8_t slot) const {
  Serial.printf("Custom curves for slot %u (|steer| = 0.000, 0.125, ..., 1.000):\n", slot);
  const char* names[4] = {"IF", "OF", "IR", "OR"};
  const rc_control::CurveRole roles[4] = {
      rc_control::CurveRole::InnerFront,
      rc_control::CurveRole::OuterFront,
      rc_control::CurveRole::InnerRear,
      rc_control::CurveRole::OuterRear,
  };
  for (int r = 0; r < 4; ++r) {
    Serial.printf("  %s:", names[r]);
    const float* k = d.custom_curves.role_data(roles[r]);
    for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
      Serial.printf(" %+5.2f", k[i]);
    }
    Serial.println();
  }
}

void SerialCli::print_diff(const CarConfig& cfg, uint8_t slot) const {
  const auto& d = cfg.profiles[slot % rc_control::kDiffProfileSlots];
  Serial.printf("Slot %u (%s): mode=%s\n",
                slot, rc_control::preset_profile_name(slot), rc_control::diff_mode_name(d.mode));
  Serial.printf("  k_low=%.3f k_high=%.3f bias=%+.3f max=%.2f\n",
                d.k_low_speed, d.k_high_speed, d.front_rear_bias, d.max_wheel_cmd);
  Serial.printf("  overdrive=%.2f dig=%.2f | coast_th=%.2f front_too=%d\n",
                d.overdrive_gain, d.inner_dig_gain, d.open_coast_steer_threshold,
                d.open_coast_front_too ? 1 : 0);
  Serial.printf("  pivot_th=%.2f strength=%.2f in_place=%d spin=%.2f\n",
                d.pivot_steer_threshold, d.pivot_strength,
                d.pivot_in_place ? 1 : 0, d.pivot_in_place_speed);
  Serial.printf("  decay=%s zero_brake=%d reverse=%s\n",
                rc_control::wheel_decay_name(d.default_decay),
                d.zero_cmd_brake ? 1 : 0,
                (d.reverse_mode == rc_control::ReverseDiffMode::LockedInReverse) ? "locked" : "geo");
  if (d.mode == rc_control::DiffMode::CustomCurve) {
    print_curves(d, slot);
  }
}

void SerialCli::print_preview(const CarConfig& cfg, float throttle) const {
  const auto& d = cfg.profiles[cfg.active_profile];
  Serial.printf("Preview slot %u (%s, mode=%s) at throttle=%+.2f:\n",
                cfg.active_profile,
                rc_control::preset_profile_name(cfg.active_profile),
                rc_control::diff_mode_name(d.mode),
                throttle);
  Serial.println("  steer  FL_deg FR_deg |    FL      FR      RL      RR   | scale");
  for (int i = -4; i <= 4; ++i) {
    const float s = static_cast<float>(i) * 0.25f;
    const auto out = rc_control::compute_differential(throttle, s, d, cfg.geometry);
    Serial.printf("  %+5.2f  %+5.1f  %+5.1f  | %+5.2f(%c) %+5.2f(%c) %+5.2f(%c) %+5.2f(%c) | %.2f\n",
                  s, out.fl_angle_deg, out.fr_angle_deg,
                  out.wheel_cmd[0], rc_control::wheel_decay_name(out.decay[0])[0],
                  out.wheel_cmd[1], rc_control::wheel_decay_name(out.decay[1])[0],
                  out.wheel_cmd[2], rc_control::wheel_decay_name(out.decay[2])[0],
                  out.wheel_cmd[3], rc_control::wheel_decay_name(out.decay[3])[0],
                  out.scale_factor);
  }
}

void SerialCli::execute_line(char* line,
                             CarConfig& cfg,
                             ConfigStore& store,
                             BatterySensor& batt_sensor,
                             BenchCommand& bench,
                             const CarRuntimeView& view) {
  char* argv[16];
  const int argc = tokenize(line, argv, 16);
  if (argc == 0) {
    return;
  }

  auto& active = cfg.profiles[cfg.active_profile];

  if (std::strcmp(argv[0], "help") == 0) {
    print_help();
  } else if (std::strcmp(argv[0], "status") == 0) {
    print_status(cfg, view);
  } else if (std::strcmp(argv[0], "profiles") == 0) {
    print_profiles(cfg);
  } else if (std::strcmp(argv[0], "profile") == 0 && argc >= 2) {
    const int slot = std::atoi(argv[1]);
    if (slot < 0 || slot >= static_cast<int>(rc_control::kDiffProfileSlots)) {
      Serial.println("ERR: slot must be 0..7");
    } else {
      cfg.active_profile = static_cast<uint8_t>(slot);
      Serial.printf("OK: active profile = [%u] %s (%s)\n",
                    cfg.active_profile,
                    rc_control::preset_profile_name(cfg.active_profile),
                    rc_control::diff_mode_name(cfg.profiles[cfg.active_profile].mode));
    }
#if defined(RC_RADIO_BLE)
  } else if (std::strcmp(argv[0], "bt") == 0 && argc >= 2) {
    if (std::strcmp(argv[1], "status") == 0) {
      print_bt_status(cfg, view);
    } else if (std::strcmp(argv[1], "dump") == 0) {
      print_bt_dump(view);
    } else if (std::strcmp(argv[1], "scan") == 0 && view.ble != nullptr) {
      view.ble->disconnect_and_rescan();
      Serial.println("OK: restarting BLE gamepad scan");
    } else if (std::strcmp(argv[1], "bind") == 0 && view.ble != nullptr) {
      if (argc >= 3 && std::strcmp(argv[2], "clear") == 0) {
        cfg.bind_controller_mac = false;
        std::memset(cfg.controller_mac, 0, 6);
        view.ble->set_bound_mac(false, cfg.controller_mac);
        Serial.println("OK: cleared BLE MAC binding (run 'save' to persist)");
      } else {
        const auto st = view.ble->status();
        if (!st.connected) {
          Serial.println("ERR: connect gamepad first before binding");
        } else {
          cfg.bind_controller_mac = true;
          std::memcpy(cfg.controller_mac, st.peer_mac, 6);
          view.ble->set_bound_mac(true, cfg.controller_mac);
          Serial.printf("OK: bound to %02X:%02X:%02X:%02X:%02X:%02X (run 'save' to persist)\n",
                        cfg.controller_mac[0], cfg.controller_mac[1], cfg.controller_mac[2],
                        cfg.controller_mac[3], cfg.controller_mac[4], cfg.controller_mac[5]);
        }
      }
    } else if (std::strcmp(argv[1], "clear_bonds") == 0 && view.ble != nullptr) {
      const int n = view.ble->clear_bonds();
      view.ble->disconnect_and_rescan();
      Serial.printf("OK: removed %d BLE bond(s) and restarted scan\n", n);
    } else {
      Serial.println("ERR: usage: bt <status|dump|scan|bind [clear]|clear_bonds>");
    }
  } else if (std::strcmp(argv[0], "gamepad") == 0 && argc >= 3) {
    if (std::strcmp(argv[1], "style") == 0) {
      if (std::strcmp(argv[2], "triggers") == 0) {
        cfg.gamepad_cfg.drive_style = rc_control::GamepadDriveStyle::Triggers;
      } else if (std::strcmp(argv[2], "dual_stick") == 0) {
        cfg.gamepad_cfg.drive_style = rc_control::GamepadDriveStyle::DualStick;
      } else if (std::strcmp(argv[2], "single_stick") == 0) {
        cfg.gamepad_cfg.drive_style = rc_control::GamepadDriveStyle::SingleStick;
      } else {
        Serial.println("ERR: expected triggers|dual_stick|single_stick");
        return;
      }
      Serial.printf("OK: gamepad style = %s\n",
                    rc_control::gamepad_drive_style_name(cfg.gamepad_cfg.drive_style));
    } else if (std::strcmp(argv[1], "deadband") == 0) {
      cfg.gamepad_cfg.stick_deadband = std::strtof(argv[2], nullptr);
      sanitize_car_config(cfg);
      Serial.printf("OK: stick_deadband = %.2f\n", cfg.gamepad_cfg.stick_deadband);
    } else if (std::strcmp(argv[1], "expo") == 0) {
      cfg.gamepad_cfg.steer_expo = std::strtof(argv[2], nullptr);
      sanitize_car_config(cfg);
      Serial.printf("OK: steer_expo = %.2f\n", cfg.gamepad_cfg.steer_expo);
    } else if (std::strcmp(argv[1], "invert") == 0 && argc >= 4) {
      const bool inv = (std::atoi(argv[3]) != 0);
      if (std::strcmp(argv[2], "steer") == 0) {
        cfg.gamepad_cfg.invert_steer = inv;
      } else if (std::strcmp(argv[2], "throttle") == 0) {
        cfg.gamepad_cfg.invert_throttle = inv;
      } else {
        Serial.println("ERR: expected steer or throttle");
        return;
      }
      Serial.printf("OK: invert %s = %d\n", argv[2], inv ? 1 : 0);
    } else {
      Serial.println("ERR: invalid gamepad command");
    }
#endif
  } else if (std::strcmp(argv[0], "diff") == 0 && argc >= 2) {
    if (std::strcmp(argv[1], "show") == 0) {
      const uint8_t slot = (argc >= 3) ? static_cast<uint8_t>(std::atoi(argv[2]) % 8) : cfg.active_profile;
      print_diff(cfg, slot);
    } else if (std::strcmp(argv[1], "mode") == 0 && argc >= 3) {
      rc_control::DiffMode m{};
      if (!parse_mode(argv[2], m)) {
        Serial.println("ERR: unknown mode");
      } else {
        active.mode = m;
        active = rc_control::sanitize_diff_config(active);
        Serial.printf("OK: slot %u mode = %s\n", cfg.active_profile, rc_control::diff_mode_name(active.mode));
      }
    } else if (std::strcmp(argv[1], "k") == 0 && argc >= 3) {
      active.k_low_speed = std::strtof(argv[2], nullptr);
      active.k_high_speed = (argc >= 4) ? std::strtof(argv[3], nullptr) : active.k_low_speed;
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: k_low=%.3f k_high=%.3f\n", active.k_low_speed, active.k_high_speed);
    } else if (std::strcmp(argv[1], "bias") == 0 && argc >= 3) {
      active.front_rear_bias = std::strtof(argv[2], nullptr);
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: front_rear_bias=%+.3f\n", active.front_rear_bias);
    } else if (std::strcmp(argv[1], "max") == 0 && argc >= 3) {
      active.max_wheel_cmd = std::strtof(argv[2], nullptr);
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: max_wheel_cmd=%.2f\n", active.max_wheel_cmd);
    } else if (std::strcmp(argv[1], "overdrive") == 0 && argc >= 3) {
      active.overdrive_gain = std::strtof(argv[2], nullptr);
      if (argc >= 4) {
        active.inner_dig_gain = std::strtof(argv[3], nullptr);
      }
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: overdrive=%.2f inner_dig=%.2f\n", active.overdrive_gain, active.inner_dig_gain);
    } else if (std::strcmp(argv[1], "coast") == 0 && argc >= 3) {
      active.open_coast_steer_threshold = std::strtof(argv[2], nullptr);
      if (argc >= 4) {
        active.open_coast_front_too = (std::atoi(argv[3]) != 0);
      }
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: coast_th=%.2f front_too=%d\n",
                    active.open_coast_steer_threshold, active.open_coast_front_too ? 1 : 0);
    } else if (std::strcmp(argv[1], "pivot") == 0 && argc >= 4) {
      active.pivot_steer_threshold = std::strtof(argv[2], nullptr);
      active.pivot_strength = std::strtof(argv[3], nullptr);
      if (argc >= 5) active.pivot_in_place = (std::atoi(argv[4]) != 0);
      if (argc >= 6) active.pivot_in_place_speed = std::strtof(argv[5], nullptr);
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: pivot th=%.2f str=%.2f in_place=%d spin=%.2f\n",
                    active.pivot_steer_threshold, active.pivot_strength,
                    active.pivot_in_place ? 1 : 0, active.pivot_in_place_speed);
    } else if (std::strcmp(argv[1], "decay") == 0 && argc >= 3) {
      if (std::strcmp(argv[2], "slow") == 0) {
        active.default_decay = rc_control::WheelDecay::DriveSlowDecay;
      } else if (std::strcmp(argv[2], "fast") == 0) {
        active.default_decay = rc_control::WheelDecay::DriveFastDecay;
      } else {
        Serial.println("ERR: expected slow or fast");
        return;
      }
      if (argc >= 4) {
        active.zero_cmd_brake = (std::atoi(argv[3]) != 0);
      }
      Serial.printf("OK: decay=%s zero_brake=%d\n",
                    rc_control::wheel_decay_name(active.default_decay), active.zero_cmd_brake ? 1 : 0);
    } else if (std::strcmp(argv[1], "reverse") == 0 && argc >= 3) {
      if (std::strcmp(argv[2], "locked") == 0) {
        active.reverse_mode = rc_control::ReverseDiffMode::LockedInReverse;
      } else {
        active.reverse_mode = rc_control::ReverseDiffMode::Geometric;
      }
      Serial.println("OK: reverse diff policy updated");
    } else {
      Serial.println("ERR: invalid diff command (try 'help')");
    }
  } else if (std::strcmp(argv[0], "curve") == 0 && argc >= 2) {
    if (std::strcmp(argv[1], "show") == 0) {
      const uint8_t slot = (argc >= 3) ? static_cast<uint8_t>(std::atoi(argv[2]) % 8) : cfg.active_profile;
      print_curves(cfg.profiles[slot], slot);
    } else if (std::strcmp(argv[1], "set") == 0 && argc >= 12) {
      rc_control::CurveRole role{};
      if (!parse_role(argv[2], role)) {
        Serial.println("ERR: role must be if|of|ir|or");
        return;
      }
      float* dst = active.custom_curves.role_data(role);
      for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
        dst[i] = std::strtof(argv[3 + i], nullptr);
      }
      active.mode = rc_control::DiffMode::CustomCurve;
      active = rc_control::sanitize_diff_config(active);
      print_curves(active, cfg.active_profile);
    } else if (std::strcmp(argv[1], "point") == 0 && argc >= 5) {
      rc_control::CurveRole role{};
      const int idx = std::atoi(argv[3]);
      if (!parse_role(argv[2], role) || idx < 0 || idx >= static_cast<int>(rc_control::kDiffCurvePoints)) {
        Serial.println("ERR: usage: curve point <if|of|ir|or> <0..8> <val>");
        return;
      }
      active.custom_curves.role_data(role)[idx] = std::strtof(argv[4], nullptr);
      active.mode = rc_control::DiffMode::CustomCurve;
      active = rc_control::sanitize_diff_config(active);
      Serial.printf("OK: curve[%s][%d] = %+.2f\n", argv[2], idx, active.custom_curves.role_data(role)[idx]);
    } else if (std::strcmp(argv[1], "seed") == 0 && argc >= 3) {
      const float k = std::strtof(argv[2], nullptr);
      active.custom_curves = rc_control::DiffConfig::make_geometric_curve_table(cfg.geometry, k);
      active.mode = rc_control::DiffMode::CustomCurve;
      active = rc_control::sanitize_diff_config(active);
      print_curves(active, cfg.active_profile);
    } else {
      Serial.println("ERR: invalid curve command (try 'help')");
    }
  } else if (std::strcmp(argv[0], "preview") == 0) {
    const float t = (argc >= 2) ? std::strtof(argv[1], nullptr) : 0.70f;
    print_preview(cfg, t);
  } else if (std::strcmp(argv[0], "motor") == 0 && argc >= 3) {
    if (std::strcmp(argv[1], "trim") == 0 && argc >= 4) {
      int w = 0;
      if (!parse_wheel(argv[2], w)) { Serial.println("ERR: wheel must be fl|fr|rl|rr"); return; }
      cfg.motor_cal.wheel_gain[w] = std::strtof(argv[3], nullptr);
      sanitize_car_config(cfg);
      Serial.printf("OK: motor trim[%s] = %.3f\n", argv[2], cfg.motor_cal.wheel_gain[w]);
    } else if (std::strcmp(argv[1], "invert") == 0 && argc >= 4) {
      int w = 0;
      if (!parse_wheel(argv[2], w)) { Serial.println("ERR: wheel must be fl|fr|rl|rr"); return; }
      cfg.motor_cal.wheel_invert[w] = (std::atoi(argv[3]) != 0);
      Serial.printf("OK: motor invert[%s] = %d\n", argv[2], cfg.motor_cal.wheel_invert[w] ? 1 : 0);
    } else if (std::strcmp(argv[1], "minduty") == 0) {
      cfg.motor_cal.min_effective_duty = std::strtof(argv[2], nullptr);
      sanitize_car_config(cfg);
      Serial.printf("OK: min_effective_duty = %.3f\n", cfg.motor_cal.min_effective_duty);
    } else if (std::strcmp(argv[1], "slew") == 0) {
      cfg.motor_cal.slew_rate_per_sec = std::strtof(argv[2], nullptr);
      sanitize_car_config(cfg);
      Serial.printf("OK: slew_rate_per_sec = %.2f\n", cfg.motor_cal.slew_rate_per_sec);
    } else {
      Serial.println("ERR: invalid motor command");
    }
  } else if (std::strcmp(argv[0], "servo") == 0 && argc >= 3) {
    if (std::strcmp(argv[1], "center") == 0) {
      cfg.servo_cal.center_us = static_cast<uint16_t>(std::atoi(argv[2]));
    } else if (std::strcmp(argv[1], "trim") == 0) {
      cfg.servo_cal.trim_deg = std::strtof(argv[2], nullptr);
    } else if (std::strcmp(argv[1], "invert") == 0) {
      cfg.servo_cal.invert = (std::atoi(argv[2]) != 0);
    } else if (std::strcmp(argv[1], "maxdeg") == 0) {
      cfg.servo_cal.max_angle_deg = std::strtof(argv[2], nullptr);
    } else {
      Serial.println("ERR: invalid servo command");
      return;
    }
    sanitize_car_config(cfg);
    Serial.printf("OK: servo center=%u trim=%+.1fdeg inv=%d max=%.1fdeg\n",
                  cfg.servo_cal.center_us, cfg.servo_cal.trim_deg,
                  cfg.servo_cal.invert ? 1 : 0, cfg.servo_cal.max_angle_deg);
  } else if (std::strcmp(argv[0], "battery") == 0 && argc >= 3 && std::strcmp(argv[1], "scale") == 0) {
    cfg.battery_divider_scale = std::strtof(argv[2], nullptr);
    sanitize_car_config(cfg);
    batt_sensor.set_divider_scale(cfg.battery_divider_scale);
    Serial.printf("OK: battery divider scale = %.4f\n", cfg.battery_divider_scale);
  } else if (std::strcmp(argv[0], "bench_usb") == 0 && argc >= 2) {
    cfg.allow_usb_bench_drive = (std::atoi(argv[1]) != 0);
    Serial.printf("OK: allow_usb_bench_drive = %s\n", cfg.allow_usb_bench_drive ? "ON" : "OFF");
  } else if (std::strcmp(argv[0], "bench") == 0 && argc >= 3) {
    const float t = rc_control::clampf(std::strtof(argv[1], nullptr), -1.0f, 1.0f);
    const float s = rc_control::clampf(std::strtof(argv[2], nullptr), -1.0f, 1.0f);
    uint32_t dur = (argc >= 4) ? static_cast<uint32_t>(std::atoi(argv[3])) : 1000u;
    if (dur == 0 || dur > 5000u) {
      dur = 5000u;
    }
    bench.active = true;
    bench.throttle = t;
    bench.steer = s;
    bench.start_ms = millis();
    bench.duration_ms = dur;
    Serial.printf("OK: bench drive throttle=%+.2f steer=%+.2f for %lu ms (type 'stop' to abort)\n",
                  t, s, static_cast<unsigned long>(dur));
  } else if (std::strcmp(argv[0], "stop") == 0) {
    bench.active = false;
    Serial.println("OK: bench drive stopped");
  } else if (std::strcmp(argv[0], "save") == 0) {
    Serial.println(store.save(cfg) ? "OK: saved to NVS" : "ERR: NVS save failed");
  } else if (std::strcmp(argv[0], "reset_defaults") == 0) {
    if (store.reset_to_defaults(cfg)) {
      batt_sensor.set_divider_scale(cfg.battery_divider_scale);
      Serial.println("OK: factory defaults restored and saved");
    } else {
      Serial.println("ERR: reset failed");
    }
  } else {
    Serial.println("ERR: unknown command (type 'help')");
  }
}

} // namespace rc_car
