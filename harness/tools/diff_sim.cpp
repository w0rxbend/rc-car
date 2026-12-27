#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "rc_control/differential.hpp"

int main(int argc, char** argv) {
  int slot = 0;
  float throttle = 0.70f;
  bool override_k = false;
  float custom_k = 1.0f;

  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--profile") == 0 && i + 1 < argc) {
      slot = std::atoi(argv[++i]);
    } else if (std::strcmp(argv[i], "--throttle") == 0 && i + 1 < argc) {
      throttle = std::strtof(argv[++i], nullptr);
    } else if (std::strcmp(argv[i], "--k") == 0 && i + 1 < argc) {
      override_k = true;
      custom_k = std::strtof(argv[++i], nullptr);
    } else if (std::strcmp(argv[i], "--help") == 0) {
      std::printf("Usage: rc_diff_sim [--profile 0..7] [--throttle -1..1] [--k val]\n");
      return 0;
    }
  }

  const uint8_t s_u8 = static_cast<uint8_t>((slot < 0 ? 0 : slot) % rc_control::kDiffProfileSlots);
  const rc_control::VehicleGeometry geom{};
  const rc_control::DiffConfig cfg = rc_control::make_preset_profile(s_u8, geom);

  std::printf("Profile [%u] %s | mode=%s | throttle=%+.2f\n",
              s_u8,
              rc_control::preset_profile_name(s_u8),
              rc_control::diff_mode_name(cfg.mode),
              throttle);
  std::printf("steer  FL_deg FR_deg |     FL        FR        RL        RR    |  k_eff  scale\n");
  std::printf("-------------------------------------------------------------------------------\n");

  for (int i = -4; i <= 4; ++i) {
    const float steer = static_cast<float>(i) * 0.25f;
    const auto out = rc_control::compute_differential(throttle, steer, cfg, geom, override_k, custom_k);
    std::printf("%+5.2f  %+5.1f  %+5.1f  | %+5.2f(%-5s) %+5.2f(%-5s) %+5.2f(%-5s) %+5.2f(%-5s) | %5.2f   %.2f\n",
                steer,
                out.fl_angle_deg,
                out.fr_angle_deg,
                out.wheel_cmd[0], rc_control::wheel_decay_name(out.decay[0]),
                out.wheel_cmd[1], rc_control::wheel_decay_name(out.decay[1]),
                out.wheel_cmd[2], rc_control::wheel_decay_name(out.decay[2]),
                out.wheel_cmd[3], rc_control::wheel_decay_name(out.decay[3]),
                out.effective_k,
                out.scale_factor);
  }
  return 0;
}
