#include "config_store.hpp"

#include <cstring>
#include <nvs.h>
#include <nvs_flash.h>

#include "rc_control/protocol.hpp"

namespace rc_car {

namespace {

constexpr const char* kNvsNamespace = "rc_car";
constexpr const char* kNvsKeyBlob = "cfg_v2";
constexpr uint32_t kBlobMagic = 0x52434346u; // "RCCF"
constexpr uint16_t kBlobVersion = 2u;

struct StoredBlob {
  uint32_t magic;
  uint16_t version;
  uint16_t crc16;
  CarConfig cfg;
};

uint16_t compute_blob_crc(const CarConfig& cfg) {
  return rc_control::crc16_ccitt(reinterpret_cast<const uint8_t*>(&cfg), sizeof(CarConfig));
}

} // namespace

CarConfig make_default_car_config() {
  CarConfig cfg{};
  cfg.geometry = rc_control::VehicleGeometry{};
  cfg.active_profile = 0;
  for (uint8_t i = 0; i < rc_control::kDiffProfileSlots; ++i) {
    cfg.profiles[i] = rc_control::make_preset_profile(i, cfg.geometry);
  }
  cfg.motor_cal = rc_control::MotorCalibration{};
  cfg.servo_cal = rc_control::ServoCalibration{};
  cfg.gamepad_cfg = rc_control::GamepadMapperConfig{};
  cfg.battery_divider_scale = (100.0f + 22.0f) / 22.0f;
  cfg.allow_usb_bench_drive = false;
  cfg.bind_controller_mac = false;
  return cfg;
}

void sanitize_car_config(CarConfig& cfg) {
  if (cfg.active_profile >= rc_control::kDiffProfileSlots) {
    cfg.active_profile = 0;
  }
  for (uint8_t i = 0; i < rc_control::kDiffProfileSlots; ++i) {
    cfg.profiles[i] = rc_control::sanitize_diff_config(cfg.profiles[i]);
  }
  for (int i = 0; i < rc_control::kWheelCount; ++i) {
    cfg.motor_cal.wheel_gain[i] = rc_control::clampf(cfg.motor_cal.wheel_gain[i], 0.5f, 1.25f);
  }
  cfg.motor_cal.min_effective_duty = rc_control::clampf(cfg.motor_cal.min_effective_duty, 0.0f, 0.45f);
  cfg.motor_cal.zero_deadband = rc_control::clampf(cfg.motor_cal.zero_deadband, 0.0f, 0.25f);
  cfg.motor_cal.slew_rate_per_sec = rc_control::clampf(cfg.motor_cal.slew_rate_per_sec, 0.0f, 50.0f);

  cfg.servo_cal.max_angle_deg = rc_control::clampf(cfg.servo_cal.max_angle_deg, 5.0f, 50.0f);
  cfg.servo_cal.trim_deg = rc_control::clampf(cfg.servo_cal.trim_deg, -10.0f, 10.0f);
  cfg.servo_cal.us_per_deg = rc_control::clampf(cfg.servo_cal.us_per_deg, 5.0f, 20.0f);
  if (cfg.servo_cal.center_us < 1000 || cfg.servo_cal.center_us > 2000) {
    cfg.servo_cal.center_us = 1500;
  }
  if (cfg.servo_cal.min_us < 500 || cfg.servo_cal.min_us >= cfg.servo_cal.center_us) {
    cfg.servo_cal.min_us = 900;
  }
  if (cfg.servo_cal.max_us > 2500 || cfg.servo_cal.max_us <= cfg.servo_cal.center_us) {
    cfg.servo_cal.max_us = 2100;
  }

  if (static_cast<uint8_t>(cfg.gamepad_cfg.drive_style) >
      static_cast<uint8_t>(rc_control::GamepadDriveStyle::SingleStick)) {
    cfg.gamepad_cfg.drive_style = rc_control::GamepadDriveStyle::Triggers;
  }
  cfg.gamepad_cfg.stick_deadband = rc_control::clampf(cfg.gamepad_cfg.stick_deadband, 0.0f, 0.35f);
  cfg.gamepad_cfg.trigger_deadband = rc_control::clampf(cfg.gamepad_cfg.trigger_deadband, 0.0f, 0.35f);
  cfg.gamepad_cfg.steer_expo = rc_control::clampf(cfg.gamepad_cfg.steer_expo, 0.0f, 1.0f);
  cfg.gamepad_cfg.throttle_expo = rc_control::clampf(cfg.gamepad_cfg.throttle_expo, 0.0f, 1.0f);

  cfg.battery_divider_scale = rc_control::clampf(cfg.battery_divider_scale, 1.0f, 20.0f);
}

bool ConfigStore::begin() {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    if (nvs_flash_erase() != ESP_OK) {
      return false;
    }
    err = nvs_flash_init();
  }
  initialized_ = (err == ESP_OK);
  return initialized_;
}

bool ConfigStore::load(CarConfig& out_cfg) {
  out_cfg = make_default_car_config();
  if (!initialized_) {
    return false;
  }

  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READONLY, &handle) != ESP_OK) {
    return false;
  }

  StoredBlob blob{};
  size_t len = sizeof(blob);
  const esp_err_t err = nvs_get_blob(handle, kNvsKeyBlob, &blob, &len);
  nvs_close(handle);

  if (err != ESP_OK || len != sizeof(blob)) {
    return false;
  }
  if (blob.magic != kBlobMagic || blob.version != kBlobVersion) {
    return false;
  }
  if (blob.crc16 != compute_blob_crc(blob.cfg)) {
    return false;
  }

  out_cfg = blob.cfg;
  sanitize_car_config(out_cfg);
  return true;
}

bool ConfigStore::save(const CarConfig& cfg) {
  if (!initialized_) {
    return false;
  }
  StoredBlob blob{};
  blob.magic = kBlobMagic;
  blob.version = kBlobVersion;
  blob.cfg = cfg;
  sanitize_car_config(blob.cfg);
  blob.crc16 = compute_blob_crc(blob.cfg);

  nvs_handle_t handle = 0;
  if (nvs_open(kNvsNamespace, NVS_READWRITE, &handle) != ESP_OK) {
    return false;
  }
  esp_err_t err = nvs_set_blob(handle, kNvsKeyBlob, &blob, sizeof(blob));
  if (err == ESP_OK) {
    err = nvs_commit(handle);
  }
  nvs_close(handle);
  return err == ESP_OK;
}

bool ConfigStore::reset_to_defaults(CarConfig& out_cfg) {
  out_cfg = make_default_car_config();
  return save(out_cfg);
}

} // namespace rc_car
