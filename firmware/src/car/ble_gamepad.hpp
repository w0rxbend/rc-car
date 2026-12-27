#pragma once

#include <cstddef>
#include <cstdint>

#include "rc_control/hid_gamepad.hpp"

namespace rc_car {

struct BleGamepadStatus {
  bool initialized = false;
  bool scanning = false;
  bool connecting = false;
  bool connected = false;
  bool has_report_map = false;
  uint8_t peer_mac[6] = {0, 0, 0, 0, 0, 0};
  char device_name[40] = {};
  uint16_t vendor_id = 0;
  uint16_t product_id = 0;
  int8_t battery_percent = -1; // -1 if unknown
  uint32_t report_count = 0;
  uint32_t last_report_ms = 0;
  uint8_t last_report_id = 0;
  uint8_t last_raw_len = 0;
  uint8_t last_raw[32] = {};
  rc_control::HidDescriptorSummary descriptor{};
};

// ESP32-S3 Bluedroid BLE HID Host (esp_hidh) for GuliKit KK2 Pro and standard BLE gamepads.
// Scans automatically, handles SMP bonding, parses the device's HID Report Map (0x2A4B),
// and publishes thread-safe GamepadState snapshots to the 100 Hz control loop.
class BleGamepadLink {
public:
  bool begin(bool bind_mac, const uint8_t bound_mac[6]);

  bool is_connected() const;
  bool read_state(rc_control::GamepadState& out, uint32_t& last_report_ms) const;
  BleGamepadStatus status() const;

  void set_bound_mac(bool enable, const uint8_t mac[6]);
  void disconnect_and_rescan();
  int clear_bonds();

private:
  static void gap_cb(int event, void* param);
  static void hidh_cb(void* handler_args, const char* base, int32_t id, void* event_data);
  static void conn_task_entry(void* arg);

  void on_gap_event(int event, void* param);
  void on_hidh_event(int32_t id, void* event_data);
  void conn_task_loop();
  void start_scan();

  bool match_advertisement(const uint8_t* bda, const uint8_t* adv_data, uint8_t adv_len, char out_name[40]) const;

  bool initialized_ = false;
  bool bind_mac_ = false;
  uint8_t bound_mac_[6] = {0, 0, 0, 0, 0, 0};

  // Protected by internal spinlock in .cpp.
  bool scanning_ = false;
  bool connecting_ = false;
  bool connected_ = false;
  bool pending_connect_ = false;
  bool request_rescan_ = false;
  uint8_t pending_bda_[6] = {0, 0, 0, 0, 0, 0};
  uint8_t pending_addr_type_ = 0;
  char pending_name_[40] = {};

  void* active_dev_ = nullptr; // esp_hidh_dev_t*
  rc_control::HidGamepadParser parser_{};
  rc_control::GamepadState latest_state_{};
  BleGamepadStatus status_{};
};

} // namespace rc_car
