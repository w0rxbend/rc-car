#pragma once

#include <cstddef>
#include <cstdint>

namespace rc_control {

enum class GamepadDriveStyle : uint8_t {
  Triggers = 0,    // RT = forward, LT = reverse, Left Stick X = steer (default for KK2 Pro)
  DualStick = 1,   // Right Stick Y = throttle, Left Stick X = steer
  SingleStick = 2, // Left Stick Y = throttle, Left Stick X = steer
};

// Normalized, controller-agnostic gamepad snapshot.
// Sticks are in [-1.0, +1.0]: X (+1 = right, -1 = left), Y (+1 = down/raw HID or normalized up: see docs).
// Convention in GamepadState:
//   lx, rx: -1.0 = full left, +1.0 = full right
//   ly, ry: +1.0 = full up/forward, -1.0 = full down/back
//   lt, rt:  0.0 = released, +1.0 = fully pressed
struct GamepadState {
  float lx = 0.0f;
  float ly = 0.0f;
  float rx = 0.0f;
  float ry = 0.0f;
  float lt = 0.0f;
  float rt = 0.0f;

  // D-Pad resolved from Hat Switch (0 = neutral, 1..8 clockwise from North).
  bool dpad_up = false;
  bool dpad_down = false;
  bool dpad_left = false;
  bool dpad_right = false;

  // Standard Xbox / KK2 Pro button mapping.
  bool btn_a = false;
  bool btn_b = false;
  bool btn_x = false;
  bool btn_y = false;
  bool btn_lb = false;
  bool btn_rb = false;
  bool btn_back = false;  // View / Back / Minus
  bool btn_start = false; // Menu / Start / Plus
  bool btn_l3 = false;
  bool btn_r3 = false;

  uint32_t raw_buttons = 0; // Up to 32 raw HID button bits (bit 0 = Button 1)
  uint8_t raw_hat = 0;
  bool valid = false;
};

// Describes one extracted bitfield inside a HID Input Report.
struct HidField {
  bool present = false;
  uint8_t report_id = 0;
  uint16_t bit_offset = 0;
  uint8_t bit_size = 0;
  int32_t logical_min = 0;
  int32_t logical_max = 0;
  uint16_t usage_page = 0;
  uint16_t usage = 0;
};

struct HidDescriptorSummary {
  bool parsed = false;
  bool has_report_ids = false;
  uint8_t primary_report_id = 0;
  uint8_t button_count = 0;
  HidField lx{};
  HidField ly{};
  HidField rx{};
  HidField ry{};
  HidField lt{};
  HidField rt{};
  HidField hat{};
  HidField back_consumer{}; // Consumer AC Back (0x0C / 0x0224) used by Xbox BLE controllers
  HidField buttons[24]{};
};

// Pure C++17 USB/BLE HID Report Descriptor (0x2A4B) parser and Input Report (0x2A4D) decoder.
// Works with GuliKit KK2 Pro (iOS/Xbox BLE mode, Windows X-Input BLE mode, Android BLE mode)
// and generic BLE HID gamepads, with an Xbox BLE fallback decoder.
class HidGamepadParser {
public:
  void reset();

  // Parses a raw HID Report Map (UUID 0x2A4B). Returns true if at least one stick axis was found.
  bool parse_report_map(const uint8_t* map, std::size_t len);

  // Decodes an input report delivered by esp_hidh (where report_id is passed separately and
  // `data` starts at the first payload byte AFTER the report ID).
  bool decode_input_report(uint8_t report_id,
                           const uint8_t* data,
                           std::size_t len,
                           GamepadState& out) const;

  // Decodes the standard 16-byte Xbox Wireless Controller / KK2 Pro BLE Input Report (ID 0x01)
  // directly when no Report Map was parsed.
  static bool decode_xbox_ble_fallback(const uint8_t* data, std::size_t len, GamepadState& out);

  const HidDescriptorSummary& summary() const { return summary_; }

private:
  static int32_t extract_field(const uint8_t* data, std::size_t len, const HidField& f);
  static float normalize_stick(int32_t raw, int32_t lmin, int32_t lmax, bool invert_axis);
  static float normalize_trigger(int32_t raw, int32_t lmin, int32_t lmax);
  static void decode_hat(int32_t raw, int32_t lmin, int32_t lmax, GamepadState& out);

  HidDescriptorSummary summary_{};
};

struct GamepadMapperConfig {
  GamepadDriveStyle drive_style = GamepadDriveStyle::Triggers;
  float stick_deadband = 0.08f;
  float trigger_deadband = 0.04f;
  float steer_expo = 0.25f;
  float throttle_expo = 0.15f;
  bool invert_steer = false;
  bool invert_throttle = false;
};

struct GamepadControlActions {
  float throttle = 0.0f;       // [-1.0, +1.0] (+ forward, - reverse)
  float steer = 0.0f;          // [-1.0, +1.0] (+ left, - right)
  bool armed = false;          // Toggled by Start (only arms when throttle near 0); cleared by B
  bool estop_triggered = false;
  bool temp_diff_lock = false; // Held X -> temporary k=0 locked spool
  bool pivot_enable = false;   // Held A -> allow zero-throttle pivot-in-place
  int8_t profile_delta = 0;    // -1 on LB press, +1 on RB press
  float k_delta = 0.0f;        // +0.10 on D-Pad Up, -0.10 on D-Pad Down
  float bias_delta = 0.0f;     // +0.05 on D-Pad Right, -0.05 on D-Pad Left
  float speed_limit = 1.0f;    // Cycled by Y: 1.0 -> 0.75 -> 0.50 -> 1.0
};

// Stateful edge-detecting mapper from GamepadState to car drive + programmable diff actions.
class GamepadMapper {
public:
  void reset();
  void disarm();
  GamepadControlActions update(const GamepadState& pad, const GamepadMapperConfig& cfg);
  bool is_armed() const { return armed_; }
  float speed_limit() const { return speed_limit_; }

private:
  bool armed_ = false;
  uint8_t speed_step_ = 0; // 0=100%, 1=75%, 2=50%
  float speed_limit_ = 1.0f;

  bool prev_start_ = false;
  bool prev_b_ = false;
  bool prev_lb_ = false;
  bool prev_rb_ = false;
  bool prev_y_ = false;
  bool prev_up_ = false;
  bool prev_down_ = false;
  bool prev_left_ = false;
  bool prev_right_ = false;
};

const char* gamepad_drive_style_name(GamepadDriveStyle style);

} // namespace rc_control
