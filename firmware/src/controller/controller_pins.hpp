#pragma once

namespace rc_controller::pins {

// Starter ESP32-S3 handheld controller pin map (adjust to match final controller wiring).
// All analog inputs are on ADC1 (safe alongside Wi-Fi / ESP-NOW).
constexpr int kThrottleAdcGpio = 1; // ADC1_CH0
constexpr int kSteerAdcGpio = 2;    // ADC1_CH1
constexpr int kDiffKPotGpio = 3;    // ADC1_CH2 (optional live diff-k knob)

// Active-LOW buttons / switches (internal pull-up enabled).
constexpr int kArmSwitchGpio = 4;      // Toggle switch: LOW = armed, HIGH = disarmed
constexpr int kProfileBtnGpio = 5;     // Momentary push button: cycle diff profile 0..7
constexpr int kPivotBtnGpio = 6;       // Momentary push button: enable pivot-in-place
constexpr int kUseLiveKSwitchGpio = 7; // Optional switch: LOW = use live k potentiometer

} // namespace rc_controller::pins
