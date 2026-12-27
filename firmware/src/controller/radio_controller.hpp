#pragma once

#include <cstdint>

#include "rc_control/protocol.hpp"

namespace rc_controller {

constexpr uint8_t kEspNowChannel = 1;

class RadioController {
public:
  bool begin(const uint8_t target_mac[6] = nullptr);
  bool set_peer_mac(const uint8_t mac[6]);

  bool send_drive(const rc_control::DriveCommandPacket& pkt);
  bool send_diff_config(const rc_control::DiffConfigPacket& pkt);
  bool send_diff_curve(const rc_control::DiffCurvePacket& pkt);

  bool pop_telemetry(rc_control::TelemetryPacket& out, uint32_t& rx_time_ms);
  void get_own_mac(uint8_t out_mac[6]) const;

private:
  static void on_recv_cb(const uint8_t* mac_addr, const uint8_t* data, int data_len);
  void handle_recv(const uint8_t* mac_addr, const uint8_t* data, int data_len);

  bool initialized_ = false;
  uint8_t peer_mac_[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; // Broadcast until car MAC is set

  bool has_new_telemetry_ = false;
  rc_control::TelemetryPacket latest_telemetry_{};
  uint32_t latest_telemetry_ms_ = 0;
};

} // namespace rc_controller
