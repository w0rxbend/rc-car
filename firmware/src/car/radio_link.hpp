#pragma once

#include <cstdint>

#include "rc_control/protocol.hpp"

namespace rc_car {

constexpr uint8_t kEspNowChannel = 1;

// Thread-safe ESP-NOW receiver/transmitter for the car.
// The Wi-Fi RX callback only copies validated packets into spinlock-protected slots
// (no Serial output, no heap allocation, no NVS calls in callback context).
class RadioLink {
public:
  bool begin(bool bind_mac, const uint8_t bound_mac[6]);

  bool pop_drive(rc_control::DriveCommandPacket& out, uint32_t& rx_time_ms);
  bool pop_diff_config(rc_control::DiffConfigPacket& out);
  bool pop_diff_curve(rc_control::DiffCurvePacket& out);

  bool send_telemetry(const rc_control::TelemetryPacket& pkt);

  bool has_peer() const { return has_peer_; }
  void get_own_mac(uint8_t out_mac[6]) const;
  void get_peer_mac(uint8_t out_mac[6]) const;
  uint32_t rx_valid_count() const;
  uint32_t rx_invalid_count() const;

private:
  static void on_recv_cb(const uint8_t* mac_addr, const uint8_t* data, int data_len);
  void handle_recv(const uint8_t* mac_addr, const uint8_t* data, int data_len);
  bool ensure_peer_registered(const uint8_t mac[6]);

  bool initialized_ = false;
  bool bind_mac_ = false;
  uint8_t bound_mac_[6] = {0, 0, 0, 0, 0, 0};
  bool has_peer_ = false;
  uint8_t peer_mac_[6] = {0, 0, 0, 0, 0, 0};
  bool peer_added_ = false;

  bool has_new_drive_ = false;
  rc_control::DriveCommandPacket latest_drive_{};
  uint32_t latest_drive_ms_ = 0;

  bool has_new_diff_cfg_ = false;
  rc_control::DiffConfigPacket latest_diff_cfg_{};

  bool has_new_diff_curve_ = false;
  rc_control::DiffCurvePacket latest_diff_curve_{};

  uint32_t rx_valid_ = 0;
  uint32_t rx_invalid_ = 0;
};

} // namespace rc_car
