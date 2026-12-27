#pragma once

#include <cstddef>
#include <cstdint>

#include "rc_control/differential.hpp"
#include "rc_control/safety.hpp"

namespace rc_control {

constexpr uint16_t kProtocolMagic = 0x5243; // "RC"
constexpr uint8_t kProtocolVersion = 1;
constexpr std::size_t kMaxPacketBytes = 64; // Well within ESP-NOW 250-byte MTU

enum class PacketType : uint8_t {
  DriveCommand = 1,
  DiffConfigSet = 2,
  DiffCurveSet = 3,
  Telemetry = 4,
};

namespace DriveFlags {
constexpr uint8_t kArmed = 1u << 0;
constexpr uint8_t kEstop = 1u << 1;
constexpr uint8_t kUseLiveK = 1u << 2;
constexpr uint8_t kPivotEnable = 1u << 3;
constexpr uint8_t kSelectProfile = 1u << 4;
} // namespace DriveFlags

struct DriveCommandPacket {
  uint16_t seq = 0;
  float throttle = 0.0f;    // [-1.0, +1.0]
  float steer = 0.0f;       // [-1.0, +1.0], + = left
  float live_k = 1.0f;      // [-1.0, +4.0], applied if kUseLiveK set
  uint8_t flags = 0;        // DriveFlags bitmask
  uint8_t profile_slot = 0; // [0..7], applied if kSelectProfile set
};

struct DiffConfigPacket {
  uint16_t seq = 0;
  uint8_t profile_slot = 0; // [0..7]
  bool activate_slot = true;
  bool save_to_nvs = false;
  DiffConfig config{};
};

struct DiffCurvePacket {
  uint16_t seq = 0;
  uint8_t profile_slot = 6; // Typically User1/User2 (6 or 7), valid for any [0..7]
  CurveRole role = CurveRole::InnerRear;
  bool set_mode_custom = true;
  bool activate_slot = true;
  bool save_to_nvs = false;
  float knots[kDiffCurvePoints] = {1, 1, 1, 1, 1, 1, 1, 1, 1};
};

struct TelemetryPacket {
  uint16_t seq = 0;
  uint16_t battery_mv = 0;
  BatteryState battery_state = BatteryState::UsbBench;
  uint8_t active_profile = 0;
  DiffMode active_mode = DiffMode::Ackermann;
  bool failsafe_active = true;
  bool armed = false;
  float wheel_cmd[kWheelCount] = {0.0f, 0.0f, 0.0f, 0.0f};
  float steer_deg = 0.0f;
  float effective_k = 1.0f;
  uint16_t rx_age_ms = 0;
};

uint16_t crc16_ccitt(const uint8_t* data, std::size_t len);

// Returns encoded byte length, or 0 if buffer is too small.
std::size_t encode_drive_packet(const DriveCommandPacket& pkt, uint8_t* out, std::size_t cap);
std::size_t encode_diff_config_packet(const DiffConfigPacket& pkt, uint8_t* out, std::size_t cap);
std::size_t encode_diff_curve_packet(const DiffCurvePacket& pkt, uint8_t* out, std::size_t cap);
std::size_t encode_telemetry_packet(const TelemetryPacket& pkt, uint8_t* out, std::size_t cap);

// Inspects header + verifies CRC16; returns true and fills out_type if valid.
bool validate_packet_frame(const uint8_t* data, std::size_t len, PacketType& out_type);

bool decode_drive_packet(const uint8_t* data, std::size_t len, DriveCommandPacket& out);
bool decode_diff_config_packet(const uint8_t* data, std::size_t len, DiffConfigPacket& out);
bool decode_diff_curve_packet(const uint8_t* data, std::size_t len, DiffCurvePacket& out);
bool decode_telemetry_packet(const uint8_t* data, std::size_t len, TelemetryPacket& out);

} // namespace rc_control
