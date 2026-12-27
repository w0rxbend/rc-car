#include <Arduino.h>
#include <cstdlib>
#include <cstring>

#include "controller_pins.hpp"
#include "radio_controller.hpp"
#include "rc_control/controller_input.hpp"
#include "rc_control/differential.hpp"
#include "rc_control/protocol.hpp"

namespace {

constexpr uint32_t kTxPeriodMs = 20;      // 50 Hz drive packet rate
constexpr uint32_t kDebounceMs = 50;

rc_controller::RadioController g_radio;
rc_control::AxisConfig g_throttle_axis{};
rc_control::AxisConfig g_steer_axis{};

uint16_t g_tx_seq = 0;
uint8_t g_active_profile = 0;
bool g_send_profile_flag = false;
bool g_serial_estop = false;
bool g_telemetry_stream = false;

bool g_prev_profile_btn = true;
uint32_t g_last_profile_btn_ms = 0;
uint32_t g_last_tx_ms = 0;

rc_control::TelemetryPacket g_last_telem{};
bool g_has_telem = false;
uint32_t g_last_telem_ms = 0;

char g_cli_buf[192] = {};
int g_cli_len = 0;

int tokenize(char* line, char* argv[], int max_args) {
  int argc = 0;
  char* p = line;
  while (*p != '\0' && argc < max_args) {
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
    if (*p == '\0') break;
    argv[argc++] = p;
    while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') ++p;
    if (*p != '\0') *p++ = '\0';
  }
  return argc;
}

void handle_cli_line(char* line) {
  char* argv[16];
  const int argc = tokenize(line, argv, 16);
  if (argc == 0) return;

  if (std::strcmp(argv[0], "help") == 0) {
    Serial.println("Controller CLI:");
    Serial.println("  profile <0..7>          - switch car diff profile");
    Serial.println("  k <k_low> [k_high]      - push Ackermann k to car");
    Serial.println("  curve <if|of|ir|or> <9 values> - push custom curve to car slot 6");
    Serial.println("  estop <0|1>             - toggle software e-stop");
    Serial.println("  telem <0|1>             - toggle live telemetry printout");
    Serial.println("  status                  - show controller MAC & last car telemetry");
  } else if (std::strcmp(argv[0], "profile") == 0 && argc >= 2) {
    g_active_profile = static_cast<uint8_t>(std::atoi(argv[1]) % rc_control::kDiffProfileSlots);
    g_send_profile_flag = true;
    Serial.printf("OK: requesting car profile [%u] %s\n",
                  g_active_profile, rc_control::preset_profile_name(g_active_profile));
  } else if (std::strcmp(argv[0], "k") == 0 && argc >= 2) {
    rc_control::DiffConfigPacket pkt{};
    pkt.seq = ++g_tx_seq;
    pkt.profile_slot = g_active_profile;
    pkt.activate_slot = true;
    pkt.save_to_nvs = false;
    pkt.config = rc_control::make_preset_profile(g_active_profile);
    pkt.config.k_low_speed = std::strtof(argv[1], nullptr);
    pkt.config.k_high_speed = (argc >= 3) ? std::strtof(argv[2], nullptr) : pkt.config.k_low_speed;
    Serial.println(g_radio.send_diff_config(pkt) ? "OK: sent diff config" : "ERR: send failed");
  } else if (std::strcmp(argv[0], "curve") == 0 && argc >= 11) {
    rc_control::DiffCurvePacket pkt{};
    pkt.seq = ++g_tx_seq;
    pkt.profile_slot = 6; // User1
    if (std::strcmp(argv[1], "if") == 0) pkt.role = rc_control::CurveRole::InnerFront;
    else if (std::strcmp(argv[1], "of") == 0) pkt.role = rc_control::CurveRole::OuterFront;
    else if (std::strcmp(argv[1], "ir") == 0) pkt.role = rc_control::CurveRole::InnerRear;
    else if (std::strcmp(argv[1], "or") == 0) pkt.role = rc_control::CurveRole::OuterRear;
    else { Serial.println("ERR: role must be if|of|ir|or"); return; }
    for (std::size_t i = 0; i < rc_control::kDiffCurvePoints; ++i) {
      pkt.knots[i] = std::strtof(argv[2 + i], nullptr);
    }
    pkt.set_mode_custom = true;
    pkt.activate_slot = true;
    pkt.save_to_nvs = false;
    g_active_profile = 6;
    Serial.println(g_radio.send_diff_curve(pkt) ? "OK: sent custom curve" : "ERR: send failed");
  } else if (std::strcmp(argv[0], "estop") == 0 && argc >= 2) {
    g_serial_estop = (std::atoi(argv[1]) != 0);
    Serial.printf("OK: estop=%d\n", g_serial_estop ? 1 : 0);
  } else if (std::strcmp(argv[0], "telem") == 0 && argc >= 2) {
    g_telemetry_stream = (std::atoi(argv[1]) != 0);
    Serial.printf("OK: telemetry stream=%d\n", g_telemetry_stream ? 1 : 0);
  } else if (std::strcmp(argv[0], "status") == 0) {
    uint8_t mac[6] = {};
    g_radio.get_own_mac(mac);
    Serial.printf("Controller MAC: %02X:%02X:%02X:%02X:%02X:%02X | profile=%u estop=%d\n",
                  mac[0], mac[1], mac[2], mac[3], mac[4], mac[5], g_active_profile, g_serial_estop ? 1 : 0);
    if (g_has_telem) {
      Serial.printf("Car: batt=%.2fV(%s) prof=%u(%s) armed=%d fs=%d k=%.2f W=[%+.2f,%+.2f,%+.2f,%+.2f]\n",
                    static_cast<float>(g_last_telem.battery_mv) * 0.001f,
                    rc_control::battery_state_name(g_last_telem.battery_state),
                    g_last_telem.active_profile,
                    rc_control::diff_mode_name(g_last_telem.active_mode),
                    g_last_telem.armed ? 1 : 0,
                    g_last_telem.failsafe_active ? 1 : 0,
                    g_last_telem.effective_k,
                    g_last_telem.wheel_cmd[0], g_last_telem.wheel_cmd[1],
                    g_last_telem.wheel_cmd[2], g_last_telem.wheel_cmd[3]);
    } else {
      Serial.println("Car: no telemetry received yet");
    }
  } else {
    Serial.println("ERR: unknown command (try 'help')");
  }
}

void poll_cli() {
  while (Serial.available() > 0) {
    const int ch = Serial.read();
    if (ch < 0) break;
    if (ch == '\r' || ch == '\n') {
      if (g_cli_len > 0) {
        g_cli_buf[g_cli_len] = '\0';
        Serial.println();
        handle_cli_line(g_cli_buf);
        g_cli_len = 0;
        Serial.print("ctrl> ");
      }
      continue;
    }
    if (g_cli_len < static_cast<int>(sizeof(g_cli_buf)) - 1 && ch >= 0x20 && ch <= 0x7E) {
      g_cli_buf[g_cli_len++] = static_cast<char>(ch);
      Serial.write(static_cast<uint8_t>(ch));
    }
  }
}

} // namespace

void setup() {
  Serial.begin(115200);
  delay(100);

  analogReadResolution(12);
  pinMode(rc_controller::pins::kArmSwitchGpio, INPUT_PULLUP);
  pinMode(rc_controller::pins::kProfileBtnGpio, INPUT_PULLUP);
  pinMode(rc_controller::pins::kPivotBtnGpio, INPUT_PULLUP);
  pinMode(rc_controller::pins::kUseLiveKSwitchGpio, INPUT_PULLUP);

  g_radio.begin(nullptr);
  g_last_tx_ms = millis();

  Serial.println();
  Serial.println("=== RC-car Handheld Controller (ESP-NOW) ===");
  Serial.println("Type 'help' for commands.");
  Serial.print("ctrl> ");
}

void loop() {
  const uint32_t now = millis();

  // Debounced profile-cycle push button (falling edge).
  const bool btn_state = (digitalRead(rc_controller::pins::kProfileBtnGpio) == HIGH);
  if (g_prev_profile_btn && !btn_state && static_cast<uint32_t>(now - g_last_profile_btn_ms) >= kDebounceMs) {
    g_last_profile_btn_ms = now;
    g_active_profile = static_cast<uint8_t>((g_active_profile + 1u) % rc_control::kDiffProfileSlots);
    g_send_profile_flag = true;
  }
  g_prev_profile_btn = btn_state;

  // Transmit 50 Hz drive command packets.
  if (static_cast<uint32_t>(now - g_last_tx_ms) >= kTxPeriodMs) {
    g_last_tx_ms = now;

    const uint16_t raw_t = static_cast<uint16_t>(analogRead(rc_controller::pins::kThrottleAdcGpio));
    const uint16_t raw_s = static_cast<uint16_t>(analogRead(rc_controller::pins::kSteerAdcGpio));
    const uint16_t raw_k = static_cast<uint16_t>(analogRead(rc_controller::pins::kDiffKPotGpio));

    rc_control::DriveCommandPacket pkt{};
    pkt.seq = ++g_tx_seq;
    pkt.throttle = rc_control::normalize_axis(raw_t, g_throttle_axis);
    pkt.steer = rc_control::normalize_axis(raw_s, g_steer_axis);
    pkt.live_k = rc_control::map_potentiometer(raw_k, 0.0f, 2.5f);
    pkt.profile_slot = g_active_profile;

    uint8_t flags = 0;
    if (digitalRead(rc_controller::pins::kArmSwitchGpio) == LOW && !g_serial_estop) {
      flags |= rc_control::DriveFlags::kArmed;
    }
    if (g_serial_estop) {
      flags |= rc_control::DriveFlags::kEstop;
    }
    if (digitalRead(rc_controller::pins::kUseLiveKSwitchGpio) == LOW) {
      flags |= rc_control::DriveFlags::kUseLiveK;
    }
    if (digitalRead(rc_controller::pins::kPivotBtnGpio) == LOW) {
      flags |= rc_control::DriveFlags::kPivotEnable;
    }
    if (g_send_profile_flag) {
      flags |= rc_control::DriveFlags::kSelectProfile;
      g_send_profile_flag = false;
    }
    pkt.flags = flags;

    g_radio.send_drive(pkt);
  }

  // Receive car telemetry.
  rc_control::TelemetryPacket telem{};
  uint32_t rx_ms = 0;
  if (g_radio.pop_telemetry(telem, rx_ms)) {
    g_last_telem = telem;
    g_last_telem_ms = rx_ms;
    g_has_telem = true;
    if (g_telemetry_stream) {
      Serial.printf("[T] batt=%.2fV(%s) prof=%u mode=%s k=%.2f W=[%+.2f,%+.2f,%+.2f,%+.2f]\n",
                    static_cast<float>(telem.battery_mv) * 0.001f,
                    rc_control::battery_state_name(telem.battery_state),
                    telem.active_profile,
                    rc_control::diff_mode_name(telem.active_mode),
                    telem.effective_k,
                    telem.wheel_cmd[0], telem.wheel_cmd[1],
                    telem.wheel_cmd[2], telem.wheel_cmd[3]);
    }
  }

  poll_cli();
}
