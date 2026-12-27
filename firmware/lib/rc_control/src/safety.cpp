#include "rc_control/safety.hpp"

#include <cmath>

#include "rc_control/geometry.hpp"

namespace rc_control {

FailsafeWatchdog::FailsafeWatchdog(uint32_t timeout_ms)
    : timeout_ms_(timeout_ms == 0 ? kDefaultFailsafeTimeoutMs : timeout_ms) {}

void FailsafeWatchdog::reset() {
  has_packet_ = false;
  last_packet_ms_ = 0;
}

void FailsafeWatchdog::feed(uint32_t now_ms) {
  last_packet_ms_ = now_ms;
  has_packet_ = true;
}

uint32_t FailsafeWatchdog::age_ms(uint32_t now_ms) const {
  if (!has_packet_) {
    return 0xFFFFFFFFu;
  }
  // Unsigned subtraction handles 32-bit millis() wraparound cleanly.
  return static_cast<uint32_t>(now_ms - last_packet_ms_);
}

bool FailsafeWatchdog::is_timed_out(uint32_t now_ms) const {
  if (!has_packet_) {
    return true;
  }
  return age_ms(now_ms) >= timeout_ms_;
}

BatteryMonitor::BatteryMonitor(const BatteryConfig& cfg) : cfg_(cfg) {}

void BatteryMonitor::reset() {
  state_ = BatteryState::UsbBench;
  filtered_v_ = 0.0f;
  initialized_ = false;
}

BatteryState BatteryMonitor::update(float measured_pack_v) {
  if (!std::isfinite(measured_pack_v) || measured_pack_v < 0.0f) {
    measured_pack_v = 0.0f;
  }

  if (!initialized_) {
    filtered_v_ = measured_pack_v;
    initialized_ = true;
  } else {
    const float alpha = clampf(cfg_.ema_alpha, 0.01f, 1.0f);
    filtered_v_ = filtered_v_ + alpha * (measured_pack_v - filtered_v_);
  }

  if (filtered_v_ < cfg_.usb_bench_max_v) {
    state_ = BatteryState::UsbBench;
    return state_;
  }

  switch (state_) {
    case BatteryState::UsbBench:
      if (filtered_v_ <= cfg_.cutoff_voltage_v) {
        state_ = BatteryState::Cutoff;
      } else if (filtered_v_ <= cfg_.warn_voltage_v) {
        state_ = BatteryState::Warning;
      } else {
        state_ = BatteryState::Normal;
      }
      break;

    case BatteryState::Normal:
      if (filtered_v_ <= cfg_.cutoff_voltage_v) {
        state_ = BatteryState::Cutoff;
      } else if (filtered_v_ <= cfg_.warn_voltage_v) {
        state_ = BatteryState::Warning;
      }
      break;

    case BatteryState::Warning:
      if (filtered_v_ <= cfg_.cutoff_voltage_v) {
        state_ = BatteryState::Cutoff;
      } else if (filtered_v_ >= cfg_.warn_clear_v) {
        state_ = BatteryState::Normal;
      }
      break;

    case BatteryState::Cutoff:
      // Latched cutoff with hysteresis to avoid motor-load voltage bounce oscillation.
      if (filtered_v_ >= cfg_.cutoff_clear_v) {
        state_ = (filtered_v_ >= cfg_.warn_clear_v) ? BatteryState::Normal : BatteryState::Warning;
      }
      break;
  }

  return state_;
}

uint16_t BatteryMonitor::filtered_mv() const {
  const float mv = clampf(filtered_v_ * 1000.0f, 0.0f, 65535.0f);
  return static_cast<uint16_t>(std::lround(mv));
}

bool BatteryMonitor::motors_allowed(bool allow_usb_bench_drive) const {
  if (state_ == BatteryState::Cutoff) {
    return false;
  }
  if (state_ == BatteryState::UsbBench) {
    return allow_usb_bench_drive;
  }
  return true;
}

float BatteryMonitor::drive_limit_scale(bool allow_usb_bench_drive) const {
  if (!motors_allowed(allow_usb_bench_drive)) {
    return 0.0f;
  }
  if (state_ == BatteryState::Warning) {
    return clampf(cfg_.warn_throttle_limit, 0.1f, 1.0f);
  }
  return 1.0f;
}

const char* battery_state_name(BatteryState state) {
  switch (state) {
    case BatteryState::UsbBench: return "USB_BENCH";
    case BatteryState::Normal: return "NORMAL";
    case BatteryState::Warning: return "LOW_WARN";
    case BatteryState::Cutoff: return "CUTOFF";
  }
  return "UNKNOWN";
}

} // namespace rc_control
