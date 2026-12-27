#pragma once

#include <cstdint>

#include "battery_sensor.hpp"
#include "config_store.hpp"
#include "rc_control/safety.hpp"

#if defined(RC_RADIO_BLE)
#include "ble_gamepad.hpp"
#else
#include "radio_link.hpp"
#endif

namespace rc_car {

struct BenchCommand {
  bool active = false;
  float throttle = 0.0f;
  float steer = 0.0f;
  uint32_t start_ms = 0;
  uint32_t duration_ms = 0;
};

struct CarRuntimeView {
  bool armed = false;
  bool failsafe_active = true;
  bool drivers_enabled = false;
  uint32_t rx_age_ms = 0;
  uint16_t servo_pulse_us = 1500;
  float speed_limit = 1.0f;
  rc_control::DiffOutput last_diff{};
  const rc_control::BatteryMonitor* battery = nullptr;
#if defined(RC_RADIO_BLE)
  BleGamepadLink* ble = nullptr;
  rc_control::GamepadState last_pad{};
#else
  const RadioLink* radio = nullptr;
#endif
};

// Non-blocking USB Serial CLI for live differential programming, custom curve editing,
// Bluetooth gamepad diagnostics, motor/servo calibration, NVS persistence, and bounded bench tests.
class SerialCli {
public:
  void begin();
  void poll(CarConfig& cfg,
            ConfigStore& store,
            BatterySensor& batt_sensor,
            BenchCommand& bench,
            const CarRuntimeView& view);

private:
  void execute_line(char* line,
                    CarConfig& cfg,
                    ConfigStore& store,
                    BatterySensor& batt_sensor,
                    BenchCommand& bench,
                    const CarRuntimeView& view);

  void print_help() const;
  void print_status(const CarConfig& cfg, const CarRuntimeView& view) const;
  void print_profiles(const CarConfig& cfg) const;
  void print_diff(const CarConfig& cfg, uint8_t slot) const;
  void print_curves(const rc_control::DiffConfig& d, uint8_t slot) const;
  void print_preview(const CarConfig& cfg, float throttle) const;
#if defined(RC_RADIO_BLE)
  void print_bt_status(const CarConfig& cfg, const CarRuntimeView& view) const;
  void print_bt_dump(const CarRuntimeView& view) const;
#endif

  static constexpr int kLineCap = 192;
  char buf_[kLineCap] = {};
  int len_ = 0;
};

} // namespace rc_car
