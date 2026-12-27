#include "radio_link.hpp"

#include <Arduino.h>
#include <WiFi.h>
#include <cstring>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace rc_car {

namespace {
RadioLink* g_instance = nullptr;
portMUX_TYPE g_rx_mux = portMUX_INITIALIZER_UNLOCKED;
} // namespace

bool RadioLink::begin(bool bind_mac, const uint8_t bound_mac[6]) {
  g_instance = this;
  bind_mac_ = bind_mac;
  if (bound_mac != nullptr) {
    std::memcpy(bound_mac_, bound_mac, 6);
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    return false;
  }
  if (esp_now_register_recv_cb(&RadioLink::on_recv_cb) != ESP_OK) {
    return false;
  }

  if (bind_mac_) {
    std::memcpy(peer_mac_, bound_mac_, 6);
    has_peer_ = true;
    ensure_peer_registered(peer_mac_);
  }

  initialized_ = true;
  return true;
}

void RadioLink::on_recv_cb(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
  if (g_instance != nullptr) {
    g_instance->handle_recv(mac_addr, data, data_len);
  }
}

void RadioLink::handle_recv(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
  if (mac_addr == nullptr || data == nullptr || data_len <= 0) {
    return;
  }
  if (bind_mac_ && std::memcmp(mac_addr, bound_mac_, 6) != 0) {
    return;
  }

  rc_control::PacketType type{};
  if (!rc_control::validate_packet_frame(data, static_cast<std::size_t>(data_len), type)) {
    portENTER_CRITICAL(&g_rx_mux);
    ++rx_invalid_;
    portEXIT_CRITICAL(&g_rx_mux);
    return;
  }

  const uint32_t now_ms = millis();
  switch (type) {
    case rc_control::PacketType::DriveCommand: {
      rc_control::DriveCommandPacket pkt{};
      if (rc_control::decode_drive_packet(data, static_cast<std::size_t>(data_len), pkt)) {
        portENTER_CRITICAL(&g_rx_mux);
        latest_drive_ = pkt;
        latest_drive_ms_ = now_ms;
        has_new_drive_ = true;
        if (!has_peer_) {
          std::memcpy(peer_mac_, mac_addr, 6);
          has_peer_ = true;
        }
        ++rx_valid_;
        portEXIT_CRITICAL(&g_rx_mux);
      }
      break;
    }

    case rc_control::PacketType::DiffConfigSet: {
      rc_control::DiffConfigPacket pkt{};
      if (rc_control::decode_diff_config_packet(data, static_cast<std::size_t>(data_len), pkt)) {
        portENTER_CRITICAL(&g_rx_mux);
        latest_diff_cfg_ = pkt;
        has_new_diff_cfg_ = true;
        if (!has_peer_) {
          std::memcpy(peer_mac_, mac_addr, 6);
          has_peer_ = true;
        }
        ++rx_valid_;
        portEXIT_CRITICAL(&g_rx_mux);
      }
      break;
    }

    case rc_control::PacketType::DiffCurveSet: {
      rc_control::DiffCurvePacket pkt{};
      if (rc_control::decode_diff_curve_packet(data, static_cast<std::size_t>(data_len), pkt)) {
        portENTER_CRITICAL(&g_rx_mux);
        latest_diff_curve_ = pkt;
        has_new_diff_curve_ = true;
        if (!has_peer_) {
          std::memcpy(peer_mac_, mac_addr, 6);
          has_peer_ = true;
        }
        ++rx_valid_;
        portEXIT_CRITICAL(&g_rx_mux);
      }
      break;
    }

    case rc_control::PacketType::Telemetry:
    default:
      break;
  }
}

bool RadioLink::pop_drive(rc_control::DriveCommandPacket& out, uint32_t& rx_time_ms) {
  bool got = false;
  portENTER_CRITICAL(&g_rx_mux);
  if (has_new_drive_) {
    out = latest_drive_;
    rx_time_ms = latest_drive_ms_;
    has_new_drive_ = false;
    got = true;
  }
  portEXIT_CRITICAL(&g_rx_mux);
  return got;
}

bool RadioLink::pop_diff_config(rc_control::DiffConfigPacket& out) {
  bool got = false;
  portENTER_CRITICAL(&g_rx_mux);
  if (has_new_diff_cfg_) {
    out = latest_diff_cfg_;
    has_new_diff_cfg_ = false;
    got = true;
  }
  portEXIT_CRITICAL(&g_rx_mux);
  return got;
}

bool RadioLink::pop_diff_curve(rc_control::DiffCurvePacket& out) {
  bool got = false;
  portENTER_CRITICAL(&g_rx_mux);
  if (has_new_diff_curve_) {
    out = latest_diff_curve_;
    has_new_diff_curve_ = false;
    got = true;
  }
  portEXIT_CRITICAL(&g_rx_mux);
  return got;
}

bool RadioLink::ensure_peer_registered(const uint8_t mac[6]) {
  if (esp_now_is_peer_exist(mac)) {
    peer_added_ = true;
    return true;
  }
  esp_now_peer_info_t info{};
  std::memcpy(info.peer_addr, mac, 6);
  info.channel = kEspNowChannel;
  info.encrypt = false;
  if (esp_now_add_peer(&info) == ESP_OK) {
    peer_added_ = true;
    return true;
  }
  return false;
}

bool RadioLink::send_telemetry(const rc_control::TelemetryPacket& pkt) {
  if (!initialized_) {
    return false;
  }
  uint8_t target[6];
  bool have = false;
  portENTER_CRITICAL(&g_rx_mux);
  if (has_peer_) {
    std::memcpy(target, peer_mac_, 6);
    have = true;
  }
  portEXIT_CRITICAL(&g_rx_mux);

  if (!have) {
    return false;
  }
  if (!peer_added_ && !ensure_peer_registered(target)) {
    return false;
  }

  uint8_t buf[rc_control::kMaxPacketBytes];
  const std::size_t len = rc_control::encode_telemetry_packet(pkt, buf, sizeof(buf));
  if (len == 0) {
    return false;
  }
  return esp_now_send(target, buf, len) == ESP_OK;
}

void RadioLink::get_own_mac(uint8_t out_mac[6]) const {
  esp_wifi_get_mac(WIFI_IF_STA, out_mac);
}

void RadioLink::get_peer_mac(uint8_t out_mac[6]) const {
  portENTER_CRITICAL(&g_rx_mux);
  std::memcpy(out_mac, peer_mac_, 6);
  portEXIT_CRITICAL(&g_rx_mux);
}

uint32_t RadioLink::rx_valid_count() const {
  portENTER_CRITICAL(&g_rx_mux);
  const uint32_t c = rx_valid_;
  portEXIT_CRITICAL(&g_rx_mux);
  return c;
}

uint32_t RadioLink::rx_invalid_count() const {
  portENTER_CRITICAL(&g_rx_mux);
  const uint32_t c = rx_invalid_;
  portEXIT_CRITICAL(&g_rx_mux);
  return c;
}

} // namespace rc_car
