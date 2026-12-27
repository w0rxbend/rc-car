#include "battery_sensor.hpp"

#include <driver/adc.h>
#include <soc/adc_channel.h>

namespace rc_car {

namespace {
constexpr adc1_channel_t kBattChannel = ADC1_GPIO10_CHANNEL; // ADC1_CHANNEL_9 on ESP32-S3
constexpr adc_atten_t kBattAtten = ADC_ATTEN_DB_12;          // Up to ~3.1 V (16.8 V / 5.545 = 3.03 V)
constexpr adc_bits_width_t kBattWidth = ADC_WIDTH_BIT_12;
constexpr int kOversampleCount = 16;
} // namespace

bool BatterySensor::begin(float divider_scale) {
  set_divider_scale(divider_scale);
  if (adc1_config_width(kBattWidth) != ESP_OK) {
    return false;
  }
  if (adc1_config_channel_atten(kBattChannel, kBattAtten) != ESP_OK) {
    return false;
  }
  esp_adc_cal_characterize(ADC_UNIT_1, kBattAtten, kBattWidth, 1100, &adc_chars_);
  initialized_ = true;
  return true;
}

void BatterySensor::set_divider_scale(float scale) {
  if (scale >= 1.0f && scale <= 20.0f) {
    divider_scale_ = scale;
  }
}

float BatterySensor::read_pack_voltage_v() const {
  if (!initialized_) {
    return 0.0f;
  }
  uint32_t raw_sum = 0;
  for (int i = 0; i < kOversampleCount; ++i) {
    const int r = adc1_get_raw(kBattChannel);
    if (r > 0) {
      raw_sum += static_cast<uint32_t>(r);
    }
  }
  const uint32_t raw_avg = raw_sum / kOversampleCount;
  const uint32_t pin_mv = esp_adc_cal_raw_to_voltage(raw_avg, &adc_chars_);
  return (static_cast<float>(pin_mv) * 0.001f) * divider_scale_;
}

} // namespace rc_car
