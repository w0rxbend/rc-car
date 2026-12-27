#include "steering_servo.hpp"

#include <driver/mcpwm.h>

#include "pins.hpp"

namespace rc_car {

namespace {
constexpr uint32_t kServoFreqHz = 50;
constexpr uint16_t kHardMinUs = 500;
constexpr uint16_t kHardMaxUs = 2500;
} // namespace

bool SteeringServo::begin(uint16_t initial_pulse_us) {
  if (mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, pins::kSteeringServoGpio) != ESP_OK) {
    return false;
  }

  mcpwm_config_t pwm_cfg{};
  pwm_cfg.frequency = kServoFreqHz;
  pwm_cfg.cmpr_a = 0.0f;
  pwm_cfg.cmpr_b = 0.0f;
  pwm_cfg.duty_mode = MCPWM_DUTY_MODE_0;
  pwm_cfg.counter_mode = MCPWM_UP_COUNTER;

  if (mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_cfg) != ESP_OK) {
    return false;
  }

  initialized_ = true;
  set_pulse_us(initial_pulse_us);
  return true;
}

void SteeringServo::set_pulse_us(uint16_t pulse_us) {
  if (!initialized_) {
    return;
  }
  if (pulse_us < kHardMinUs) {
    pulse_us = kHardMinUs;
  } else if (pulse_us > kHardMaxUs) {
    pulse_us = kHardMaxUs;
  }
  last_pulse_us_ = pulse_us;
  mcpwm_set_duty_in_us(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_OPR_A, pulse_us);
}

} // namespace rc_car
