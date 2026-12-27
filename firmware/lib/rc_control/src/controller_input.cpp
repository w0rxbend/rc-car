#include "rc_control/controller_input.hpp"

#include <cmath>

#include "rc_control/geometry.hpp"

namespace rc_control {

float normalize_axis(uint16_t raw, const AxisConfig& cfg) {
  float norm = 0.0f;
  if (raw >= cfg.raw_center) {
    const float span = static_cast<float>(cfg.raw_max > cfg.raw_center ? (cfg.raw_max - cfg.raw_center) : 1u);
    norm = static_cast<float>(raw - cfg.raw_center) / span;
  } else {
    const float span = static_cast<float>(cfg.raw_center > cfg.raw_min ? (cfg.raw_center - cfg.raw_min) : 1u);
    norm = -static_cast<float>(cfg.raw_center - raw) / span;
  }
  norm = clampf(norm, -1.0f, 1.0f);
  if (cfg.invert) {
    norm = -norm;
  }

  const float db = clampf(cfg.deadband, 0.0f, 0.4f);
  const float mag = std::fabs(norm);
  if (mag <= db) {
    return 0.0f;
  }

  const float rescaled = (mag - db) / (1.0f - db);
  const float expo = clampf(cfg.expo, 0.0f, 1.0f);
  const float shaped = (1.0f - expo) * rescaled + expo * (rescaled * rescaled * rescaled);
  return (norm >= 0.0f) ? shaped : -shaped;
}

float map_potentiometer(uint16_t raw, float out_min, float out_max, uint16_t raw_max) {
  if (raw_max == 0) {
    return out_min;
  }
  const float t = clampf(static_cast<float>(raw) / static_cast<float>(raw_max), 0.0f, 1.0f);
  return out_min + t * (out_max - out_min);
}

} // namespace rc_control
