#include "rc_control/hid_gamepad.hpp"

#include <cmath>
#include <cstring>

#include "rc_control/geometry.hpp"

namespace rc_control {

namespace {

constexpr uint16_t kPageGenericDesktop = 0x01;
constexpr uint16_t kPageSimulation = 0x02;
constexpr uint16_t kPageButton = 0x09;
constexpr uint16_t kPageConsumer = 0x0C;

constexpr uint16_t kUsageX = 0x30;
constexpr uint16_t kUsageY = 0x31;
constexpr uint16_t kUsageZ = 0x32;
constexpr uint16_t kUsageRx = 0x33;
constexpr uint16_t kUsageRy = 0x34;
constexpr uint16_t kUsageRz = 0x35;
constexpr uint16_t kUsageHat = 0x39;
constexpr uint16_t kUsageAccelerator = 0xC4;
constexpr uint16_t kUsageBrake = 0xC5;
constexpr uint16_t kUsageAcBack = 0x0224;

struct GlobalState {
  uint16_t usage_page = 0;
  int32_t logical_min = 0;
  int32_t logical_max = 0;
  uint32_t logical_max_raw = 0;
  uint8_t report_size = 0;
  uint8_t report_count = 0;
  uint8_t report_id = 0;
};

struct LocalState {
  static constexpr std::size_t kMaxUsages = 32;
  uint32_t usages[kMaxUsages] = {};
  std::size_t usage_count = 0;
  bool has_range = false;
  uint32_t usage_min = 0;
  uint32_t usage_max = 0;

  void clear() {
    usage_count = 0;
    has_range = false;
    usage_min = 0;
    usage_max = 0;
  }
};

uint32_t read_u_le(const uint8_t* p, std::size_t size) {
  uint32_t v = 0;
  for (std::size_t i = 0; i < size; ++i) {
    v |= static_cast<uint32_t>(p[i]) << (8u * i);
  }
  return v;
}

int32_t read_s_le(const uint8_t* p, std::size_t size) {
  if (size == 0) return 0;
  const uint32_t u = read_u_le(p, size);
  if (size == 1 && (u & 0x80u)) return static_cast<int32_t>(u | 0xFFFFFF00u);
  if (size == 2 && (u & 0x8000u)) return static_cast<int32_t>(u | 0xFFFF0000u);
  return static_cast<int32_t>(u);
}

uint16_t read_u16_le(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

float shape_axis(float raw, float deadband, float expo) {
  const float v = clampf(raw, -1.0f, 1.0f);
  const float db = clampf(deadband, 0.0f, 0.4f);
  const float mag = std::fabs(v);
  if (mag <= db) {
    return 0.0f;
  }
  const float norm = (mag - db) / (1.0f - db);
  const float e = clampf(expo, 0.0f, 1.0f);
  const float shaped = (1.0f - e) * norm + e * (norm * norm * norm);
  return (v >= 0.0f) ? shaped : -shaped;
}

float shape_trigger(float raw, float deadband) {
  const float v = clampf(raw, 0.0f, 1.0f);
  const float db = clampf(deadband, 0.0f, 0.4f);
  if (v <= db) {
    return 0.0f;
  }
  return clampf((v - db) / (1.0f - db), 0.0f, 1.0f);
}

} // namespace

void HidGamepadParser::reset() {
  summary_ = HidDescriptorSummary{};
}

bool HidGamepadParser::parse_report_map(const uint8_t* map, std::size_t len) {
  reset();
  if (map == nullptr || len == 0) {
    return false;
  }

  GlobalState global{};
  GlobalState stack[4]{};
  int stack_top = 0;
  LocalState local{};

  // Track bit offset per report_id (support up to 8 distinct input report IDs).
  struct ReportCursor {
    uint8_t id = 0;
    uint16_t bit_offset = 0;
    bool used = false;
  };
  ReportCursor cursors[8]{};

  auto get_cursor = [&](uint8_t report_id) -> uint16_t& {
    for (auto& c : cursors) {
      if (c.used && c.id == report_id) {
        return c.bit_offset;
      }
    }
    for (auto& c : cursors) {
      if (!c.used) {
        c.used = true;
        c.id = report_id;
        c.bit_offset = 0;
        return c.bit_offset;
      }
    }
    return cursors[0].bit_offset;
  };

  // Temporary slots so we can disambiguate Z/Rz vs Rx/Ry vs Simulation Brake/Accel.
  HidField f_z{}, f_rz{}, f_rx{}, f_ry{}, f_brake{}, f_accel{};
  int button_slot_idx = 0;

  std::size_t pos = 0;
  while (pos < len) {
    const uint8_t prefix = map[pos++];
    if (prefix == 0xFE) {
      // Long item: skip bDataSize + bLongItemTag + payload.
      if (pos + 2 > len) break;
      const uint8_t data_len = map[pos];
      pos += 2 + data_len;
      continue;
    }

    const uint8_t size_code = prefix & 0x03u;
    const std::size_t item_len = (size_code == 3u) ? 4u : size_code;
    if (pos + item_len > len) {
      break;
    }
    const uint8_t item_type = (prefix >> 2) & 0x03u;
    const uint8_t item_tag = (prefix >> 4) & 0x0Fu;
    const uint8_t* payload = map + pos;
    pos += item_len;

    if (item_type == 1u) {
      // Global item
      switch (item_tag) {
        case 0x0: global.usage_page = static_cast<uint16_t>(read_u_le(payload, item_len)); break;
        case 0x1: global.logical_min = read_s_le(payload, item_len); break;
        case 0x2:
          global.logical_max = read_s_le(payload, item_len);
          global.logical_max_raw = read_u_le(payload, item_len);
          break;
        case 0x7: global.report_size = static_cast<uint8_t>(read_u_le(payload, item_len)); break;
        case 0x8:
          global.report_id = static_cast<uint8_t>(read_u_le(payload, item_len));
          summary_.has_report_ids = true;
          break;
        case 0x9: global.report_count = static_cast<uint8_t>(read_u_le(payload, item_len)); break;
        case 0xA:
          if (stack_top < 4) stack[stack_top++] = global;
          break;
        case 0xB:
          if (stack_top > 0) global = stack[--stack_top];
          break;
        default:
          break;
      }
    } else if (item_type == 2u) {
      // Local item
      switch (item_tag) {
        case 0x0:
          if (local.usage_count < LocalState::kMaxUsages) {
            local.usages[local.usage_count++] = read_u_le(payload, item_len);
          }
          break;
        case 0x1:
          local.usage_min = read_u_le(payload, item_len);
          local.has_range = true;
          break;
        case 0x2:
          local.usage_max = read_u_le(payload, item_len);
          local.has_range = true;
          break;
        default:
          break;
      }
    } else if (item_type == 0u) {
      // Main item
      if (item_tag == 0x8) {
        // Input item
        const uint32_t flags = read_u_le(payload, item_len);
        const bool is_constant = (flags & 0x01u) != 0u;
        uint16_t& bit_cursor = get_cursor(global.report_id);

        // Xbox BLE descriptors frequently encode unsigned 16-bit logical_max (65535) as
        // 2-byte 0xFFFF while logical_min is 0. Treat as unsigned when lmin >= 0 and lmax < lmin.
        int32_t eff_lmax = global.logical_max;
        if (global.logical_min >= 0 && eff_lmax < global.logical_min) {
          eff_lmax = static_cast<int32_t>(global.logical_max_raw & 0x7FFFFFFFu);
        }

        if (!is_constant && global.report_size > 0) {
          for (uint8_t i = 0; i < global.report_count; ++i) {
            uint32_t raw_usage = 0;
            if (local.has_range) {
              raw_usage = local.usage_min + i;
              if (raw_usage > local.usage_max) {
                raw_usage = local.usage_max;
              }
            } else if (local.usage_count > 0) {
              raw_usage = (i < local.usage_count) ? local.usages[i] : local.usages[local.usage_count - 1];
            }

            uint16_t page = global.usage_page;
            uint16_t usage = static_cast<uint16_t>(raw_usage & 0xFFFFu);
            if (raw_usage > 0xFFFFu) {
              page = static_cast<uint16_t>((raw_usage >> 16) & 0xFFFFu);
            }

            HidField field{};
            field.present = true;
            field.report_id = global.report_id;
            field.bit_offset = static_cast<uint16_t>(bit_cursor + i * global.report_size);
            field.bit_size = global.report_size;
            field.logical_min = global.logical_min;
            field.logical_max = eff_lmax;
            field.usage_page = page;
            field.usage = usage;

            if (page == kPageGenericDesktop) {
              switch (usage) {
                case kUsageX:
                  if (!summary_.lx.present) {
                    summary_.lx = field;
                    summary_.primary_report_id = global.report_id;
                  }
                  break;
                case kUsageY:
                  if (!summary_.ly.present) summary_.ly = field;
                  break;
                case kUsageZ:
                  if (!f_z.present) f_z = field;
                  break;
                case kUsageRx:
                  if (!f_rx.present) f_rx = field;
                  break;
                case kUsageRy:
                  if (!f_ry.present) f_ry = field;
                  break;
                case kUsageRz:
                  if (!f_rz.present) f_rz = field;
                  break;
                case kUsageHat:
                  if (!summary_.hat.present) summary_.hat = field;
                  break;
                default:
                  break;
              }
            } else if (page == kPageSimulation) {
              if (usage == kUsageBrake && !f_brake.present) f_brake = field;
              if (usage == kUsageAccelerator && !f_accel.present) f_accel = field;
            } else if (page == kPageButton && global.report_size == 1) {
              if (button_slot_idx < 24 &&
                  (!summary_.lx.present || global.report_id == summary_.primary_report_id)) {
                summary_.buttons[button_slot_idx++] = field;
              }
            } else if (page == kPageConsumer && usage == kUsageAcBack && global.report_size == 1) {
              if (!summary_.back_consumer.present &&
                  (!summary_.lx.present || global.report_id == summary_.primary_report_id)) {
                summary_.back_consumer = field;
              }
            }
          }
        }
        bit_cursor = static_cast<uint16_t>(bit_cursor + global.report_size * global.report_count);
      }
      local.clear();
    }
  }

  // Resolve Right Stick vs Triggers from discovered usages.
  if (f_brake.present || f_accel.present) {
    // Xbox BLE / KK2 Pro iOS/X-Input layout: Brake/Accelerator are triggers, Z/Rz (or Rx/Ry) are Right Stick.
    summary_.lt = f_brake;
    summary_.rt = f_accel;
    summary_.rx = f_z.present ? f_z : f_rx;
    summary_.ry = f_rz.present ? f_rz : f_ry;
  } else if (f_z.present && f_rz.present && f_rx.present && f_ry.present) {
    // 4-axis Android/D-Input gamepad: Z/Rz = Right Stick, Rx/Ry = Triggers.
    summary_.rx = f_z;
    summary_.ry = f_rz;
    summary_.lt = f_rx;
    summary_.rt = f_ry;
  } else {
    summary_.rx = f_z.present ? f_z : f_rx;
    summary_.ry = f_rz.present ? f_rz : f_ry;
  }

  summary_.button_count = static_cast<uint8_t>(button_slot_idx);
  summary_.parsed = summary_.lx.present || summary_.ly.present;
  return summary_.parsed;
}

int32_t HidGamepadParser::extract_field(const uint8_t* data, std::size_t len, const HidField& f) {
  if (!f.present || f.bit_size == 0 || f.bit_size > 32) {
    return 0;
  }
  const std::size_t end_bit = static_cast<std::size_t>(f.bit_offset) + f.bit_size;
  if (end_bit > len * 8u) {
    return 0;
  }

  uint32_t val = 0;
  for (uint8_t i = 0; i < f.bit_size; ++i) {
    const std::size_t bit_idx = static_cast<std::size_t>(f.bit_offset) + i;
    const uint8_t byte_v = data[bit_idx >> 3];
    const uint8_t bit_v = static_cast<uint8_t>((byte_v >> (bit_idx & 7u)) & 1u);
    val |= static_cast<uint32_t>(bit_v) << i;
  }

  // Sign-extend if the HID descriptor declares negative logical_min.
  if (f.logical_min < 0 && f.bit_size < 32) {
    const uint32_t sign_bit = 1u << (f.bit_size - 1u);
    if ((val & sign_bit) != 0u) {
      val |= (~0u << f.bit_size);
    }
  }
  return static_cast<int32_t>(val);
}

float HidGamepadParser::normalize_stick(int32_t raw, int32_t lmin, int32_t lmax, bool invert_axis) {
  if (lmax <= lmin) {
    return 0.0f;
  }
  const float mid = 0.5f * (static_cast<float>(lmin) + static_cast<float>(lmax));
  const float half = 0.5f * (static_cast<float>(lmax) - static_cast<float>(lmin));
  float v = (static_cast<float>(raw) - mid) / half;
  if (invert_axis) {
    v = -v;
  }
  return clampf(v, -1.0f, 1.0f);
}

float HidGamepadParser::normalize_trigger(int32_t raw, int32_t lmin, int32_t lmax) {
  if (lmax <= lmin) {
    return 0.0f;
  }
  const float v = (static_cast<float>(raw) - static_cast<float>(lmin)) /
                  (static_cast<float>(lmax) - static_cast<float>(lmin));
  return clampf(v, 0.0f, 1.0f);
}

void HidGamepadParser::decode_hat(int32_t raw, int32_t lmin, int32_t lmax, GamepadState& out) {
  out.raw_hat = static_cast<uint8_t>(raw & 0x0Fu);
  out.dpad_up = out.dpad_down = out.dpad_left = out.dpad_right = false;
  if (raw < lmin || raw > lmax) {
    return; // Null/centered state (e.g. 0 when lmin=1..8, or 8 when lmin=0..7)
  }
  const int dir = raw - lmin; // 0=N, 1=NE, 2=E, 3=SE, 4=S, 5=SW, 6=W, 7=NW
  if (dir == 0 || dir == 1 || dir == 7) out.dpad_up = true;
  if (dir == 1 || dir == 2 || dir == 3) out.dpad_right = true;
  if (dir == 3 || dir == 4 || dir == 5) out.dpad_down = true;
  if (dir == 5 || dir == 6 || dir == 7) out.dpad_left = true;
}

bool HidGamepadParser::decode_input_report(uint8_t report_id,
                                           const uint8_t* data,
                                           std::size_t len,
                                           GamepadState& out) const {
  if (data == nullptr || len == 0) {
    return false;
  }

  if (!summary_.parsed) {
    if (report_id == 0x01 || report_id == 0x00) {
      return decode_xbox_ble_fallback(data, len, out);
    }
    return false;
  }

  if (summary_.has_report_ids && report_id != summary_.primary_report_id) {
    return false;
  }

  out = GamepadState{};
  if (summary_.lx.present) {
    out.lx = normalize_stick(extract_field(data, len, summary_.lx),
                             summary_.lx.logical_min, summary_.lx.logical_max, false);
  }
  if (summary_.ly.present) {
    // HID Y axis is typically positive-down; invert so +1.0 = stick pushed up/forward.
    out.ly = normalize_stick(extract_field(data, len, summary_.ly),
                             summary_.ly.logical_min, summary_.ly.logical_max, true);
  }
  if (summary_.rx.present) {
    out.rx = normalize_stick(extract_field(data, len, summary_.rx),
                             summary_.rx.logical_min, summary_.rx.logical_max, false);
  }
  if (summary_.ry.present) {
    out.ry = normalize_stick(extract_field(data, len, summary_.ry),
                             summary_.ry.logical_min, summary_.ry.logical_max, true);
  }
  if (summary_.lt.present) {
    out.lt = normalize_trigger(extract_field(data, len, summary_.lt),
                               summary_.lt.logical_min, summary_.lt.logical_max);
  }
  if (summary_.rt.present) {
    out.rt = normalize_trigger(extract_field(data, len, summary_.rt),
                               summary_.rt.logical_min, summary_.rt.logical_max);
  }
  if (summary_.hat.present) {
    decode_hat(extract_field(data, len, summary_.hat),
               summary_.hat.logical_min, summary_.hat.logical_max, out);
  }

  uint32_t btn_mask = 0;
  for (uint8_t i = 0; i < summary_.button_count && i < 24; ++i) {
    if (extract_field(data, len, summary_.buttons[i]) != 0) {
      const uint16_t u = summary_.buttons[i].usage;
      const uint8_t bit = (u >= 1 && u <= 32) ? static_cast<uint8_t>(u - 1) : i;
      btn_mask |= (1u << bit);
    }
  }
  out.raw_buttons = btn_mask;

  // Xbox BLE / KK2 Pro button bit mapping (15 buttons in Usage Page 0x09 + Consumer AC Back).
  // Standard Xbox BLE descriptor uses sparse button indices:
  //   1:A, 2:B, 4:X, 5:Y, 7:LB, 8:RB, 12:Menu(Start), 14:L3, 15:R3
  // Standard Android/D-Input (10-12 dense buttons) uses:
  //   1:A, 2:B, 3:X, 4:Y, 5:LB, 6:RB, 7:Back, 8:Start, 9:L3, 10:R3
  const bool xbox_sparse_layout = (summary_.button_count >= 14) || summary_.back_consumer.present;
  if (xbox_sparse_layout) {
    out.btn_a = (btn_mask & (1u << 0)) != 0u;
    out.btn_b = (btn_mask & (1u << 1)) != 0u;
    out.btn_x = (btn_mask & (1u << 3)) != 0u;
    out.btn_y = (btn_mask & (1u << 4)) != 0u;
    out.btn_lb = (btn_mask & (1u << 6)) != 0u;
    out.btn_rb = (btn_mask & (1u << 7)) != 0u;
    out.btn_back = ((btn_mask & (1u << 10)) != 0u) ||
                   (summary_.back_consumer.present &&
                    extract_field(data, len, summary_.back_consumer) != 0);
    out.btn_start = (btn_mask & (1u << 11)) != 0u;
    out.btn_l3 = (btn_mask & (1u << 13)) != 0u;
    out.btn_r3 = (btn_mask & (1u << 14)) != 0u;
  } else {
    out.btn_a = (btn_mask & (1u << 0)) != 0u;
    out.btn_b = (btn_mask & (1u << 1)) != 0u;
    out.btn_x = (btn_mask & (1u << 2)) != 0u;
    out.btn_y = (btn_mask & (1u << 3)) != 0u;
    out.btn_lb = (btn_mask & (1u << 4)) != 0u;
    out.btn_rb = (btn_mask & (1u << 5)) != 0u;
    out.btn_back = (btn_mask & (1u << 6)) != 0u;
    out.btn_start = (btn_mask & (1u << 7)) != 0u;
    out.btn_l3 = (btn_mask & (1u << 8)) != 0u;
    out.btn_r3 = (btn_mask & (1u << 9)) != 0u;
  }

  out.valid = true;
  return true;
}

bool HidGamepadParser::decode_xbox_ble_fallback(const uint8_t* data, std::size_t len, GamepadState& out) {
  // Standard Xbox One S / Series / KK2 Pro BLE Input Report (Report ID 0x01 payload, 15-16 bytes):
  //   [0..1]  LX (u16, 0..65535)
  //   [2..3]  LY (u16, 0..65535)
  //   [4..5]  RX (u16, 0..65535)
  //   [6..7]  RY (u16, 0..65535)
  //   [8..9]  LT (u10, 0..1023)
  //   [10..11] RT (u10, 0..1023)
  //   [12]    Hat (0=center, 1=N..8=NW)
  //   [13..14] Buttons (15 bits: A=0, B=1, X=3, Y=4, LB=6, RB=7, View=10, Menu=11, L3=13, R3=14)
  //   [15]    Consumer AC Back (bit 0, optional on 16-byte reports)
  if (data == nullptr || len < 15) {
    return false;
  }
  out = GamepadState{};
  out.lx = normalize_stick(read_u16_le(data + 0), 0, 65535, false);
  out.ly = normalize_stick(read_u16_le(data + 2), 0, 65535, true);
  out.rx = normalize_stick(read_u16_le(data + 4), 0, 65535, false);
  out.ry = normalize_stick(read_u16_le(data + 6), 0, 65535, true);
  out.lt = normalize_trigger(read_u16_le(data + 8) & 0x03FFu, 0, 1023);
  out.rt = normalize_trigger(read_u16_le(data + 10) & 0x03FFu, 0, 1023);
  decode_hat(data[12] & 0x0Fu, 1, 8, out);

  const uint16_t btns = read_u16_le(data + 13);
  out.raw_buttons = btns;
  out.btn_a = (btns & (1u << 0)) != 0u;
  out.btn_b = (btns & (1u << 1)) != 0u;
  out.btn_x = (btns & (1u << 3)) != 0u;
  out.btn_y = (btns & (1u << 4)) != 0u;
  out.btn_lb = (btns & (1u << 6)) != 0u;
  out.btn_rb = (btns & (1u << 7)) != 0u;
  out.btn_back = ((btns & (1u << 10)) != 0u) || (len >= 16 && (data[15] & 0x01u) != 0u);
  out.btn_start = (btns & (1u << 11)) != 0u;
  out.btn_l3 = (btns & (1u << 13)) != 0u;
  out.btn_r3 = (btns & (1u << 14)) != 0u;
  out.valid = true;
  return true;
}

void GamepadMapper::reset() {
  armed_ = false;
  speed_step_ = 0;
  speed_limit_ = 1.0f;
  prev_start_ = prev_b_ = prev_lb_ = prev_rb_ = prev_y_ = false;
  prev_up_ = prev_down_ = prev_left_ = prev_right_ = false;
}

void GamepadMapper::disarm() {
  armed_ = false;
}

GamepadControlActions GamepadMapper::update(const GamepadState& pad, const GamepadMapperConfig& cfg) {
  GamepadControlActions act{};
  act.speed_limit = speed_limit_;
  if (!pad.valid) {
    act.armed = armed_;
    return act;
  }

  // Compute raw steer & throttle first so arming interlock can verify throttle is centered.
  // Car frame: +steer = left turn; gamepad lx: -1 = left, +1 = right -> negate lx.
  float steer = shape_axis(-pad.lx, cfg.stick_deadband, cfg.steer_expo);
  if (cfg.invert_steer) {
    steer = -steer;
  }

  float throttle = 0.0f;
  switch (cfg.drive_style) {
    case GamepadDriveStyle::Triggers: {
      const float fwd = shape_trigger(pad.rt, cfg.trigger_deadband);
      const float rev = shape_trigger(pad.lt, cfg.trigger_deadband);
      throttle = shape_axis(fwd - rev, 0.0f, cfg.throttle_expo);
      break;
    }
    case GamepadDriveStyle::DualStick:
      throttle = shape_axis(pad.ry, cfg.stick_deadband, cfg.throttle_expo);
      break;
    case GamepadDriveStyle::SingleStick:
      throttle = shape_axis(pad.ly, cfg.stick_deadband, cfg.throttle_expo);
      break;
  }
  if (cfg.invert_throttle) {
    throttle = -throttle;
  }

  // Rising-edge button detection.
  const bool start_edge = pad.btn_start && !prev_start_;
  const bool b_edge = pad.btn_b && !prev_b_;
  const bool lb_edge = pad.btn_lb && !prev_lb_;
  const bool rb_edge = pad.btn_rb && !prev_rb_;
  const bool y_edge = pad.btn_y && !prev_y_;
  const bool up_edge = pad.dpad_up && !prev_up_;
  const bool down_edge = pad.dpad_down && !prev_down_;
  const bool left_edge = pad.dpad_left && !prev_left_;
  const bool right_edge = pad.dpad_right && !prev_right_;

  prev_start_ = pad.btn_start;
  prev_b_ = pad.btn_b;
  prev_lb_ = pad.btn_lb;
  prev_rb_ = pad.btn_rb;
  prev_y_ = pad.btn_y;
  prev_up_ = pad.dpad_up;
  prev_down_ = pad.dpad_down;
  prev_left_ = pad.dpad_left;
  prev_right_ = pad.dpad_right;

  // B = instant e-stop / disarm.
  if (b_edge) {
    armed_ = false;
    act.estop_triggered = true;
  } else if (start_edge) {
    if (armed_) {
      armed_ = false;
    } else if (std::fabs(throttle) < 0.05f) {
      // Safety interlock: refuse to arm while throttle is held!
      armed_ = true;
    }
  }

  if (lb_edge) act.profile_delta -= 1;
  if (rb_edge) act.profile_delta += 1;
  if (up_edge) act.k_delta += 0.10f;
  if (down_edge) act.k_delta -= 0.10f;
  if (right_edge) act.bias_delta += 0.05f;
  if (left_edge) act.bias_delta -= 0.05f;

  if (y_edge) {
    speed_step_ = static_cast<uint8_t>((speed_step_ + 1u) % 3u);
    static constexpr float kSpeedSteps[3] = {1.00f, 0.75f, 0.50f};
    speed_limit_ = kSpeedSteps[speed_step_];
  }

  act.armed = armed_;
  act.throttle = armed_ ? throttle : 0.0f;
  act.steer = steer;
  act.temp_diff_lock = pad.btn_x;
  act.pivot_enable = pad.btn_a;
  act.speed_limit = speed_limit_;
  return act;
}

const char* gamepad_drive_style_name(GamepadDriveStyle style) {
  switch (style) {
    case GamepadDriveStyle::Triggers: return "triggers";
    case GamepadDriveStyle::DualStick: return "dual_stick";
    case GamepadDriveStyle::SingleStick: return "single_stick";
  }
  return "unknown";
}

} // namespace rc_control
