#include "motor_driver.hpp"

#include <cmath>
#include <driver/gpio.h>
#include <driver/ledc.h>

#include "pins.hpp"

namespace rc_car {

namespace {

constexpr uint32_t kPwmFreqHz = 20000; // Ultrasonic, well under DRV8833 50 kHz limit
constexpr ledc_timer_bit_t kPwmResolution = LEDC_TIMER_10_BIT;
constexpr uint32_t kMaxDuty = (1u << 10) - 1u; // 1023
constexpr ledc_mode_t kLedcMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t kLedcTimer = LEDC_TIMER_0;

struct WheelHardware {
  int in1_gpio;
  int in2_gpio;
  ledc_channel_t ch1;
  ledc_channel_t ch2;
};

// Wheel order matches rc_control::Wheel { FL=0, FR=1, RL=2, RR=3 }.
constexpr WheelHardware kWheels[rc_control::kWheelCount] = {
    {pins::kMotorFlIn1, pins::kMotorFlIn2, LEDC_CHANNEL_0, LEDC_CHANNEL_1},
    {pins::kMotorFrIn1, pins::kMotorFrIn2, LEDC_CHANNEL_4, LEDC_CHANNEL_5},
    {pins::kMotorRlIn1, pins::kMotorRlIn2, LEDC_CHANNEL_2, LEDC_CHANNEL_3},
    {pins::kMotorRrIn1, pins::kMotorRrIn2, LEDC_CHANNEL_6, LEDC_CHANNEL_7},
};

} // namespace

bool MotorDriver::begin() {
  // Guarantee both DRV8833 boards stay in sleep (Hi-Z) before configuring PWM.
  gpio_config_t stby_cfg{};
  stby_cfg.pin_bit_mask = (1ULL << pins::kDriversStbyGpio);
  stby_cfg.mode = GPIO_MODE_OUTPUT;
  stby_cfg.pull_up_en = GPIO_PULLUP_DISABLE;
  stby_cfg.pull_down_en = GPIO_PULLDOWN_ENABLE;
  stby_cfg.intr_type = GPIO_INTR_DISABLE;
  if (gpio_config(&stby_cfg) != ESP_OK) {
    return false;
  }
  gpio_set_level(static_cast<gpio_num_t>(pins::kDriversStbyGpio), 0);
  enabled_ = false;

  ledc_timer_config_t timer_cfg{};
  timer_cfg.speed_mode = kLedcMode;
  timer_cfg.duty_resolution = kPwmResolution;
  timer_cfg.timer_num = kLedcTimer;
  timer_cfg.freq_hz = kPwmFreqHz;
  timer_cfg.clk_cfg = LEDC_AUTO_CLK;
  if (ledc_timer_config(&timer_cfg) != ESP_OK) {
    return false;
  }

  for (int i = 0; i < rc_control::kWheelCount; ++i) {
    const auto& w = kWheels[i];
    const int gpios[2] = {w.in1_gpio, w.in2_gpio};
    const ledc_channel_t chs[2] = {w.ch1, w.ch2};
    for (int j = 0; j < 2; ++j) {
      ledc_channel_config_t ch_cfg{};
      ch_cfg.gpio_num = gpios[j];
      ch_cfg.speed_mode = kLedcMode;
      ch_cfg.channel = chs[j];
      ch_cfg.intr_type = LEDC_INTR_DISABLE;
      ch_cfg.timer_sel = kLedcTimer;
      ch_cfg.duty = 0;
      ch_cfg.hpoint = 0;
      if (ledc_channel_config(&ch_cfg) != ESP_OK) {
        return false;
      }
    }
  }

  initialized_ = true;
  return true;
}

void MotorDriver::set_pin_duty(int ledc_ch, uint32_t duty) {
  if (duty > kMaxDuty) {
    duty = kMaxDuty;
  }
  const auto ch = static_cast<ledc_channel_t>(ledc_ch);
  ledc_set_duty(kLedcMode, ch, duty);
  ledc_update_duty(kLedcMode, ch);
}

void MotorDriver::set_wheel_channel(int wheel_idx, float signed_duty, rc_control::WheelDecay decay) {
  const auto& w = kWheels[wheel_idx];

  if (decay == rc_control::WheelDecay::CoastHiZ) {
    // DRV8833 Coast: IN1=0, IN2=0 -> outputs Hi-Z.
    set_pin_duty(w.ch1, 0);
    set_pin_duty(w.ch2, 0);
    return;
  }

  if (decay == rc_control::WheelDecay::BrakeShort) {
    // DRV8833 Brake: IN1=1, IN2=1 -> shorts motor windings for active brake / dig hold.
    set_pin_duty(w.ch1, kMaxDuty);
    set_pin_duty(w.ch2, kMaxDuty);
    return;
  }

  const float clamped = rc_control::clampf(signed_duty, -1.0f, 1.0f);
  const float mag = std::fabs(clamped);
  const uint32_t duty = static_cast<uint32_t>(std::lround(mag * static_cast<float>(kMaxDuty)));
  const bool forward = (clamped >= 0.0f);

  if (duty == 0) {
    set_pin_duty(w.ch1, 0);
    set_pin_duty(w.ch2, 0);
    return;
  }

  if (decay == rc_control::WheelDecay::DriveSlowDecay) {
    // DRV8833 Slow Decay (drive/brake): active pin held HIGH, opposite pin gets inverted PWM.
    const uint32_t inv_duty = kMaxDuty - duty;
    if (forward) {
      set_pin_duty(w.ch1, kMaxDuty);
      set_pin_duty(w.ch2, inv_duty);
    } else {
      set_pin_duty(w.ch1, inv_duty);
      set_pin_duty(w.ch2, kMaxDuty);
    }
  } else {
    // DRV8833 Fast Decay (drive/coast): active pin gets PWM, opposite pin held LOW.
    if (forward) {
      set_pin_duty(w.ch1, duty);
      set_pin_duty(w.ch2, 0);
    } else {
      set_pin_duty(w.ch1, 0);
      set_pin_duty(w.ch2, duty);
    }
  }
}

void MotorDriver::set_enabled(bool enabled) {
  if (!initialized_) {
    return;
  }
  if (!enabled) {
    for (int i = 0; i < rc_control::kWheelCount; ++i) {
      set_wheel_channel(i, 0.0f, rc_control::WheelDecay::CoastHiZ);
    }
    gpio_set_level(static_cast<gpio_num_t>(pins::kDriversStbyGpio), 0);
    enabled_ = false;
    return;
  }
  gpio_set_level(static_cast<gpio_num_t>(pins::kDriversStbyGpio), 1);
  enabled_ = true;
}

void MotorDriver::emergency_stop() {
  set_enabled(false);
}

void MotorDriver::apply(const rc_control::ConditionedWheelOutput& cmd) {
  if (!initialized_ || !enabled_) {
    return;
  }
  for (int i = 0; i < rc_control::kWheelCount; ++i) {
    set_wheel_channel(i, cmd.duty[i], cmd.decay[i]);
  }
}

} // namespace rc_car
