#include "radio_controller.hpp"

#include <Arduino.h>
#include <WiFi.h>
#include <cstring>
#include <esp_now.h>
#include <esp_wifi.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace rc_controller {

namespace {
RadioController* g_instance = nullptr;
portMUX_TYPE g_rx_mux = portMUX_INITIALIZER_UNLOCKED;
} // namespace

bool RadioController::begin(const uint8_t target_mac[6]) {
  g_instance = this;
  if (target_mac != nullptr) {
    std::memcpy(peer_mac_, target_mac, 6);
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_set_channel(kEspNowChannel, WIFI_SECOND_CHAN_NONE);

  if (esp_now_init() != ESP_OK) {
    return false;
  }
  if (esp_now_register_recv_cb(&RadioController::on_recv_cb) != ESP_OK) {
    return false;
  }

  initialized_ = set_peer_mac(peer_mac_);
  return initialized_;
}

bool RadioController::set_peer_mac(const uint8_t mac[6]) {
  std::memcpy(peer_mac_, mac, 6);
  if (esp_now_is_peer_exist(peer_mac_)) {
    return true;
  }
  esp_now_peer_info_t info{};
  std::memcpy(info.peer_addr, peer_mac_, 6);
  info.channel = kEspNowChannel;
  info.encrypt = false;
  return esp_now_add_peer(&info) == ESP_OK;
}

bool RadioController::send_drive(const rc_control::DriveCommandPacket& pkt) {
  if (!initialized_) {
    return false;
  }
  uint8_t buf[rc_control::kMaxPacketBytes];
  const std::size_t len = rc_control::encode_drive_packet(pkt, buf, sizeof(buf));
  if (len == 0) {
    return false;
  }
  return esp_now_send(peer_mac_, buf, len) == ESP_OK;
}

bool RadioController::send_diff_config(const rc_control::DiffConfigPacket& pkt) {
  if (!initialized_) {
    return false;
  }
  uint8_t buf[rc_control::kMaxPacketBytes];
  const std::size_t len = rc_control::encode_diff_config_packet(pkt, buf, sizeof(buf));
  if (len == 0) {
    return false;
  }
  return esp_now_send(peer_mac_, buf, len) == ESP_OK;
}

bool RadioController::send_diff_curve(const rc_control::DiffCurvePacket& pkt) {
  if (!initialized_) {
    return false;
  }
  uint8_t buf[rc_control::kMaxPacketBytes];
  const std::size_t len = rc_control::encode_diff_curve_packet(pkt, buf, sizeof(buf));
  if (len == 0) {
    return false;
  }
  return esp_now_send(peer_mac_, buf, len) == ESP_OK;
}

void RadioController::on_recv_cb(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
  if (g_instance != nullptr) {
    g_instance->handle_recv(mac_addr, data, data_len);
  }
}

void RadioController::handle_recv(const uint8_t* mac_addr, const uint8_t* data, int data_len) {
  (void)mac_addr;
  if (data == nullptr || data_len <= 0) {
    return;
  }
  rc_control::TelemetryPacket pkt{};
  if (!rc_control::decode_telemetry_packet(data, static_cast<std::size_t>(data_len), pkt)) {
    return;
  }
  const uint32_t now_ms = millis();
  portENTER_CRITICAL(&g_rx_mux);
  latest_telemetry_ = pkt;
  latest_telemetry_ms_ = now_ms;
  has_new_telemetry_ = true;
  portEXIT_CRITICAL(&g_rx_mux);
}

bool RadioController::pop_telemetry(rc_control::TelemetryPacket& out, uint32_t& rx_time_ms) {
  bool got = false;
  portENTER_CRITICAL(&g_rx_mux);
  if (has_new_telemetry_) {
    out = latest_telemetry_;
    rx_time_ms = latest_telemetry_ms_;
    has_new_telemetry_ = false;
    got = true;
  }
  portEXIT_CRITICAL(&g_rx_mux);
  return got;
}

void RadioController::get_own_mac(uint8_t out_mac[6]) const {
  esp_wifi_get_mac(WIFI_IF_STA, out_mac);
}

} // namespace rc_controller
