#include "rc_control/protocol.hpp"

#include <cmath>

namespace rc_control {

namespace {

constexpr std::size_t kHeaderSize = 6; // magic(2) + version(1) + type(1) + seq(2)
constexpr std::size_t kCrcSize = 2;

void put_u16(uint8_t* p, uint16_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFFu);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
}

void put_i16(uint8_t* p, int16_t v) {
  put_u16(p, static_cast<uint16_t>(v));
}

uint16_t get_u16(const uint8_t* p) {
  return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

int16_t get_i16(const uint8_t* p) {
  return static_cast<int16_t>(get_u16(p));
}

int16_t quantize_i16(float v, float scale, float lo, float hi) {
  const float c = clampf(v, lo, hi) * scale;
  const float clamped = clampf(c, -32767.0f, 32767.0f);
  return static_cast<int16_t>(std::lround(clamped));
}

void write_header(uint8_t* out, PacketType type, uint16_t seq) {
  put_u16(out + 0, kProtocolMagic);
  out[2] = kProtocolVersion;
  out[3] = static_cast<uint8_t>(type);
  put_u16(out + 4, seq);
}

std::size_t finalize_frame(uint8_t* out, std::size_t payload_len) {
  const std::size_t body_len = kHeaderSize + payload_len;
  const uint16_t crc = crc16_ccitt(out, body_len);
  put_u16(out + body_len, crc);
  return body_len + kCrcSize;
}

constexpr std::size_t kDrivePayloadLen = 8;      // 3x i16 + 2x u8
constexpr std::size_t kDiffConfigPayloadLen = 25; // compact fixed-point DiffConfig
constexpr std::size_t kDiffCurvePayloadLen = 20;  // slot+role+flags (2) + 9x i16 (18)
constexpr std::size_t kTelemetryPayloadLen = 21;  // batt + state + 4 wheels + steer + k + age

} // namespace

uint16_t crc16_ccitt(const uint8_t* data, std::size_t len) {
  uint16_t crc = 0xFFFFu;
  for (std::size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      if ((crc & 0x8000u) != 0u) {
        crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
      } else {
        crc = static_cast<uint16_t>(crc << 1);
      }
    }
  }
  return crc;
}

bool validate_packet_frame(const uint8_t* data, std::size_t len, PacketType& out_type) {
  if (data == nullptr || len < kHeaderSize + kCrcSize || len > kMaxPacketBytes) {
    return false;
  }
  if (get_u16(data) != kProtocolMagic) {
    return false;
  }
  if (data[2] != kProtocolVersion) {
    return false;
  }
  const uint16_t expected_crc = crc16_ccitt(data, len - kCrcSize);
  const uint16_t received_crc = get_u16(data + len - kCrcSize);
  if (expected_crc != received_crc) {
    return false;
  }
  const uint8_t raw_type = data[3];
  if (raw_type < static_cast<uint8_t>(PacketType::DriveCommand) ||
      raw_type > static_cast<uint8_t>(PacketType::Telemetry)) {
    return false;
  }
  out_type = static_cast<PacketType>(raw_type);
  return true;
}

std::size_t encode_drive_packet(const DriveCommandPacket& pkt, uint8_t* out, std::size_t cap) {
  constexpr std::size_t kTotal = kHeaderSize + kDrivePayloadLen + kCrcSize;
  if (out == nullptr || cap < kTotal) {
    return 0;
  }
  write_header(out, PacketType::DriveCommand, pkt.seq);
  uint8_t* p = out + kHeaderSize;
  put_i16(p + 0, quantize_i16(pkt.throttle, 10000.0f, -1.0f, 1.0f));
  put_i16(p + 2, quantize_i16(pkt.steer, 10000.0f, -1.0f, 1.0f));
  put_i16(p + 4, quantize_i16(pkt.live_k, 1000.0f, -1.0f, 4.0f));
  p[6] = pkt.flags;
  p[7] = static_cast<uint8_t>(pkt.profile_slot % kDiffProfileSlots);
  return finalize_frame(out, kDrivePayloadLen);
}

bool decode_drive_packet(const uint8_t* data, std::size_t len, DriveCommandPacket& out) {
  constexpr std::size_t kTotal = kHeaderSize + kDrivePayloadLen + kCrcSize;
  PacketType type{};
  if (len != kTotal || !validate_packet_frame(data, len, type) || type != PacketType::DriveCommand) {
    return false;
  }
  out.seq = get_u16(data + 4);
  const uint8_t* p = data + kHeaderSize;
  out.throttle = clampf(static_cast<float>(get_i16(p + 0)) / 10000.0f, -1.0f, 1.0f);
  out.steer = clampf(static_cast<float>(get_i16(p + 2)) / 10000.0f, -1.0f, 1.0f);
  out.live_k = clampf(static_cast<float>(get_i16(p + 4)) / 1000.0f, -1.0f, 4.0f);
  out.flags = p[6];
  out.profile_slot = static_cast<uint8_t>(p[7] % kDiffProfileSlots);
  return true;
}

std::size_t encode_diff_config_packet(const DiffConfigPacket& pkt, uint8_t* out, std::size_t cap) {
  constexpr std::size_t kTotal = kHeaderSize + kDiffConfigPayloadLen + kCrcSize;
  if (out == nullptr || cap < kTotal) {
    return 0;
  }
  const DiffConfig cfg = sanitize_diff_config(pkt.config);
  write_header(out, PacketType::DiffConfigSet, pkt.seq);
  uint8_t* p = out + kHeaderSize;
  p[0] = static_cast<uint8_t>(pkt.profile_slot % kDiffProfileSlots);
  p[1] = static_cast<uint8_t>(cfg.mode);
  p[2] = static_cast<uint8_t>(cfg.default_decay);
  p[3] = static_cast<uint8_t>(cfg.reverse_mode);
  uint8_t bits = 0;
  if (pkt.activate_slot) bits |= 1u << 0;
  if (pkt.save_to_nvs) bits |= 1u << 1;
  if (cfg.open_coast_front_too) bits |= 1u << 2;
  if (cfg.pivot_in_place) bits |= 1u << 3;
  if (cfg.zero_cmd_brake) bits |= 1u << 4;
  p[4] = bits;

  put_i16(p + 5, quantize_i16(cfg.k_low_speed, 1000.0f, -1.0f, 4.0f));
  put_i16(p + 7, quantize_i16(cfg.k_high_speed, 1000.0f, -1.0f, 4.0f));
  put_i16(p + 9, quantize_i16(cfg.front_rear_bias, 1000.0f, -1.0f, 1.0f));
  put_i16(p + 11, quantize_i16(cfg.overdrive_gain, 1000.0f, 0.0f, 1.0f));
  put_i16(p + 13, quantize_i16(cfg.inner_dig_gain, 1000.0f, 0.0f, 2.0f));
  put_i16(p + 15, quantize_i16(cfg.open_coast_steer_threshold, 1000.0f, 0.05f, 1.0f));
  put_i16(p + 17, quantize_i16(cfg.pivot_steer_threshold, 1000.0f, 0.20f, 0.98f));
  put_i16(p + 19, quantize_i16(cfg.pivot_strength, 1000.0f, 0.0f, 2.0f));
  put_i16(p + 21, quantize_i16(cfg.pivot_in_place_speed, 1000.0f, 0.0f, 1.0f));
  put_i16(p + 23, quantize_i16(cfg.max_wheel_cmd, 1000.0f, 0.10f, 1.0f));
  return finalize_frame(out, kDiffConfigPayloadLen);
}

bool decode_diff_config_packet(const uint8_t* data, std::size_t len, DiffConfigPacket& out) {
  constexpr std::size_t kTotal = kHeaderSize + kDiffConfigPayloadLen + kCrcSize;
  PacketType type{};
  if (len != kTotal || !validate_packet_frame(data, len, type) || type != PacketType::DiffConfigSet) {
    return false;
  }
  out.seq = get_u16(data + 4);
  const uint8_t* p = data + kHeaderSize;
  out.profile_slot = static_cast<uint8_t>(p[0] % kDiffProfileSlots);
  const uint8_t bits = p[4];
  out.activate_slot = (bits & (1u << 0)) != 0u;
  out.save_to_nvs = (bits & (1u << 1)) != 0u;

  DiffConfig cfg = out.config;
  cfg.mode = static_cast<DiffMode>(p[1]);
  cfg.default_decay = static_cast<WheelDecay>(p[2]);
  cfg.reverse_mode = static_cast<ReverseDiffMode>(p[3]);
  cfg.open_coast_front_too = (bits & (1u << 2)) != 0u;
  cfg.pivot_in_place = (bits & (1u << 3)) != 0u;
  cfg.zero_cmd_brake = (bits & (1u << 4)) != 0u;

  cfg.k_low_speed = static_cast<float>(get_i16(p + 5)) / 1000.0f;
  cfg.k_high_speed = static_cast<float>(get_i16(p + 7)) / 1000.0f;
  cfg.front_rear_bias = static_cast<float>(get_i16(p + 9)) / 1000.0f;
  cfg.overdrive_gain = static_cast<float>(get_i16(p + 11)) / 1000.0f;
  cfg.inner_dig_gain = static_cast<float>(get_i16(p + 13)) / 1000.0f;
  cfg.open_coast_steer_threshold = static_cast<float>(get_i16(p + 15)) / 1000.0f;
  cfg.pivot_steer_threshold = static_cast<float>(get_i16(p + 17)) / 1000.0f;
  cfg.pivot_strength = static_cast<float>(get_i16(p + 19)) / 1000.0f;
  cfg.pivot_in_place_speed = static_cast<float>(get_i16(p + 21)) / 1000.0f;
  cfg.max_wheel_cmd = static_cast<float>(get_i16(p + 23)) / 1000.0f;

  out.config = sanitize_diff_config(cfg);
  return true;
}

std::size_t encode_diff_curve_packet(const DiffCurvePacket& pkt, uint8_t* out, std::size_t cap) {
  constexpr std::size_t kTotal = kHeaderSize + kDiffCurvePayloadLen + kCrcSize;
  if (out == nullptr || cap < kTotal) {
    return 0;
  }
  write_header(out, PacketType::DiffCurveSet, pkt.seq);
  uint8_t* p = out + kHeaderSize;
  p[0] = static_cast<uint8_t>(pkt.profile_slot % kDiffProfileSlots);
  uint8_t meta = static_cast<uint8_t>(pkt.role) & 0x03u;
  if (pkt.set_mode_custom) meta |= 1u << 2;
  if (pkt.activate_slot) meta |= 1u << 3;
  if (pkt.save_to_nvs) meta |= 1u << 4;
  p[1] = meta;

  for (std::size_t i = 0; i < kDiffCurvePoints; ++i) {
    put_i16(p + 2 + i * 2, quantize_i16(pkt.knots[i], 1000.0f, -2.0f, 2.0f));
  }
  return finalize_frame(out, kDiffCurvePayloadLen);
}

bool decode_diff_curve_packet(const uint8_t* data, std::size_t len, DiffCurvePacket& out) {
  constexpr std::size_t kTotal = kHeaderSize + kDiffCurvePayloadLen + kCrcSize;
  PacketType type{};
  if (len != kTotal || !validate_packet_frame(data, len, type) || type != PacketType::DiffCurveSet) {
    return false;
  }
  out.seq = get_u16(data + 4);
  const uint8_t* p = data + kHeaderSize;
  out.profile_slot = static_cast<uint8_t>(p[0] % kDiffProfileSlots);
  const uint8_t meta = p[1];
  out.role = static_cast<CurveRole>(meta & 0x03u);
  out.set_mode_custom = (meta & (1u << 2)) != 0u;
  out.activate_slot = (meta & (1u << 3)) != 0u;
  out.save_to_nvs = (meta & (1u << 4)) != 0u;

  for (std::size_t i = 0; i < kDiffCurvePoints; ++i) {
    out.knots[i] = clampf(static_cast<float>(get_i16(p + 2 + i * 2)) / 1000.0f, -2.0f, 2.0f);
  }
  return true;
}

std::size_t encode_telemetry_packet(const TelemetryPacket& pkt, uint8_t* out, std::size_t cap) {
  constexpr std::size_t kTotal = kHeaderSize + kTelemetryPayloadLen + kCrcSize;
  if (out == nullptr || cap < kTotal) {
    return 0;
  }
  write_header(out, PacketType::Telemetry, pkt.seq);
  uint8_t* p = out + kHeaderSize;
  put_u16(p + 0, pkt.battery_mv);
  p[2] = static_cast<uint8_t>(pkt.battery_state);
  p[3] = static_cast<uint8_t>(pkt.active_profile % kDiffProfileSlots);
  p[4] = static_cast<uint8_t>(pkt.active_mode);
  uint8_t status = 0;
  if (pkt.failsafe_active) status |= 1u << 0;
  if (pkt.armed) status |= 1u << 1;
  p[5] = status;
  p[6] = 0; // reserved

  for (int i = 0; i < kWheelCount; ++i) {
    put_i16(p + 7 + i * 2, quantize_i16(pkt.wheel_cmd[i], 10000.0f, -1.0f, 1.0f));
  }
  put_i16(p + 15, quantize_i16(pkt.steer_deg, 10.0f, -90.0f, 90.0f));
  put_i16(p + 17, quantize_i16(pkt.effective_k, 100.0f, -10.0f, 10.0f));
  put_u16(p + 19, pkt.rx_age_ms);
  return finalize_frame(out, kTelemetryPayloadLen);
}

bool decode_telemetry_packet(const uint8_t* data, std::size_t len, TelemetryPacket& out) {
  constexpr std::size_t kTotal = kHeaderSize + kTelemetryPayloadLen + kCrcSize;
  PacketType type{};
  if (len != kTotal || !validate_packet_frame(data, len, type) || type != PacketType::Telemetry) {
    return false;
  }
  out.seq = get_u16(data + 4);
  const uint8_t* p = data + kHeaderSize;
  out.battery_mv = get_u16(p + 0);
  out.battery_state = static_cast<BatteryState>(p[2]);
  out.active_profile = static_cast<uint8_t>(p[3] % kDiffProfileSlots);
  out.active_mode = static_cast<DiffMode>(p[4]);
  const uint8_t status = p[5];
  out.failsafe_active = (status & (1u << 0)) != 0u;
  out.armed = (status & (1u << 1)) != 0u;
  for (int i = 0; i < kWheelCount; ++i) {
    out.wheel_cmd[i] = clampf(static_cast<float>(get_i16(p + 7 + i * 2)) / 10000.0f, -1.0f, 1.0f);
  }
  out.steer_deg = static_cast<float>(get_i16(p + 15)) / 10.0f;
  out.effective_k = static_cast<float>(get_i16(p + 17)) / 100.0f;
  out.rx_age_ms = get_u16(p + 19);
  return true;
}

} // namespace rc_control
