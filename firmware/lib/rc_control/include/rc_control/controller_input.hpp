#pragma once

#include <cstdint>

namespace rc_control {

struct AxisConfig {
  uint16_t raw_min = 0;
  uint16_t raw_center = 2048;
  uint16_t raw_max = 4095;
  float deadband = 0.06f; // Center deadband [0..0.4]
  float expo = 0.25f;     // Cubic expo blend [0..1]: 0=linear, 1=pure cubic
  bool invert = false;
};

// Converts a 12-bit ADC stick reading into normalized [-1.0, +1.0] with deadband & expo.
float normalize_axis(uint16_t raw, const AxisConfig& cfg);

// Maps a potentiometer ADC reading [0..4095] linearly to [out_min, out_max].
float map_potentiometer(uint16_t raw, float out_min, float out_max, uint16_t raw_max = 4095);

} // namespace rc_control
