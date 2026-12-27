#pragma once

#include <cstdint>

#include "rc_control/differential.hpp"
#include "rc_control/geometry.hpp"
#include "rc_control/hid_gamepad.hpp"
#include "rc_control/motor_conditioning.hpp"
#include "rc_control/steering.hpp"

namespace rc_car {

struct CarConfig {
  uint8_t active_profile = 0;
  rc_control::DiffConfig profiles[rc_control::kDiffProfileSlots];
  rc_control::MotorCalibration motor_cal{};
  rc_control::ServoCalibration servo_cal{};
  rc_control::VehicleGeometry geometry{};
  rc_control::GamepadMapperConfig gamepad_cfg{};
  float battery_divider_scale = (100.0f + 22.0f) / 22.0f;
  bool allow_usb_bench_drive = false;
  bool bind_controller_mac = false;
  uint8_t controller_mac[6] = {0, 0, 0, 0, 0, 0};
};

CarConfig make_default_car_config();
void sanitize_car_config(CarConfig& cfg);

class ConfigStore {
public:
  bool begin();
  bool load(CarConfig& out_cfg);
  bool save(const CarConfig& cfg);
  bool reset_to_defaults(CarConfig& out_cfg);

private:
  bool initialized_ = false;
};

} // namespace rc_car
