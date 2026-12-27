#pragma once

#include <esp_adc_cal.h>

namespace rc_car {

// Reads 4S Li-ion pack voltage on GPIO 10 (ADC1_CHANNEL_9) via 100k / 22k voltage divider.
class BatterySensor {
public:
  bool begin(float divider_scale = (100.0f + 22.0f) / 22.0f);
  float read_pack_voltage_v() const;
  float divider_scale() const { return divider_scale_; }
  void set_divider_scale(float scale);

private:
  esp_adc_cal_characteristics_t adc_chars_{};
  float divider_scale_ = (100.0f + 22.0f) / 22.0f;
  bool initialized_ = false;
};

} // namespace rc_car
