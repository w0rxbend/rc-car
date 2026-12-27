#pragma once

#include <cstdint>

namespace rc_control {

constexpr uint32_t kDefaultFailsafeTimeoutMs = 250; // docs/plan.md: ~250 ms

// Wrap-safe monotonic timeout tracker using unsigned 32-bit subtraction.
class FailsafeWatchdog {
public:
  explicit FailsafeWatchdog(uint32_t timeout_ms = kDefaultFailsafeTimeoutMs);

  void reset();
  void feed(uint32_t now_ms);
  bool is_timed_out(uint32_t now_ms) const;
  uint32_t age_ms(uint32_t now_ms) const;
  bool has_received_packet() const { return has_packet_; }
  uint32_t timeout_ms() const { return timeout_ms_; }

private:
  uint32_t timeout_ms_;
  uint32_t last_packet_ms_ = 0;
  bool has_packet_ = false;
};

enum class BatteryState : uint8_t {
  UsbBench = 0, // < 3.0 V on ADC divider: likely powered by USB only, no 4S pack attached
  Normal = 1,   // Healthy 4S Li-ion pack
  Warning = 2,  // <= 13.2 V: warn controller and limit max drive
  Cutoff = 3,   // <= 12.4 V: stop motors (latched with hysteresis until >= 13.0 V)
};

// 4S 18650 (NCR18650B) battery voltage monitor matching docs/plan.md:
// 100k / 22k divider, warn at 13.2 V, stop at 12.4 V.
struct BatteryConfig {
  float warn_voltage_v = 13.2f;
  float warn_clear_v = 13.5f;
  float cutoff_voltage_v = 12.4f;
  float cutoff_clear_v = 13.0f;
  float usb_bench_max_v = 3.0f;
  float warn_throttle_limit = 0.50f;
  float ema_alpha = 0.15f; // Low-pass smoothing factor
};

class BatteryMonitor {
public:
  explicit BatteryMonitor(const BatteryConfig& cfg = BatteryConfig{});

  void reset();
  BatteryState update(float measured_pack_v);

  BatteryState state() const { return state_; }
  float filtered_voltage_v() const { return filtered_v_; }
  uint16_t filtered_mv() const;
  float drive_limit_scale(bool allow_usb_bench_drive) const;
  bool motors_allowed(bool allow_usb_bench_drive) const;

private:
  BatteryConfig cfg_;
  BatteryState state_ = BatteryState::UsbBench;
  float filtered_v_ = 0.0f;
  bool initialized_ = false;
};

const char* battery_state_name(BatteryState state);

} // namespace rc_control
