#include "ble_gamepad.hpp"

#include <Arduino.h>
#include <cctype>
#include <cstring>
#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_event.h>
#include <esp_gap_ble_api.h>
#include <esp_gatt_common_api.h>
#include <esp_gattc_api.h>
#include <esp_hidh.h>
#include <esp_hidh_gattc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/task.h>

namespace rc_car {

namespace {

BleGamepadLink* g_ble = nullptr;
portMUX_TYPE g_ble_mux = portMUX_INITIALIZER_UNLOCKED;

esp_ble_scan_params_t g_scan_params = {
    .scan_type = BLE_SCAN_TYPE_ACTIVE,
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
    .scan_interval = 0x0080, // 80 ms
    .scan_window = 0x0040,   // 40 ms
    .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
};

bool contains_ci(const char* haystack, const char* needle) {
  if (haystack == nullptr || needle == nullptr || *needle == '\0') {
    return false;
  }
  const std::size_t nlen = std::strlen(needle);
  for (const char* p = haystack; *p != '\0'; ++p) {
    std::size_t i = 0;
    while (i < nlen && p[i] != '\0' &&
           std::tolower(static_cast<unsigned char>(p[i])) ==
               std::tolower(static_cast<unsigned char>(needle[i]))) {
      ++i;
    }
    if (i == nlen) {
      return true;
    }
  }
  return false;
}

bool adv_has_hid_service_uuid(uint8_t* adv_data) {
  const uint8_t types[2] = {ESP_BLE_AD_TYPE_16SRV_CMPL, ESP_BLE_AD_TYPE_16SRV_PART};
  for (uint8_t t : types) {
    uint8_t len = 0;
    const uint8_t* p = esp_ble_resolve_adv_data(adv_data, t, &len);
    if (p != nullptr && len >= 2) {
      for (uint8_t i = 0; i + 1 < len; i += 2) {
        const uint16_t uuid16 = static_cast<uint16_t>(p[i]) | (static_cast<uint16_t>(p[i + 1]) << 8);
        if (uuid16 == 0x1812u) {
          return true;
        }
      }
    }
  }
  return false;
}

uint16_t adv_get_appearance(uint8_t* adv_data) {
  uint8_t len = 0;
  const uint8_t* p = esp_ble_resolve_adv_data(adv_data, ESP_BLE_AD_TYPE_APPEARANCE, &len);
  if (p != nullptr && len >= 2) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
  }
  return 0;
}

void adv_get_name(uint8_t* adv_data, char out_name[40]) {
  out_name[0] = '\0';
  uint8_t len = 0;
  const uint8_t* p = esp_ble_resolve_adv_data(adv_data, ESP_BLE_AD_TYPE_NAME_CMPL, &len);
  if (p == nullptr || len == 0) {
    p = esp_ble_resolve_adv_data(adv_data, ESP_BLE_AD_TYPE_NAME_SHORT, &len);
  }
  if (p != nullptr && len > 0) {
    const std::size_t copy_len = (len < 39u) ? len : 39u;
    std::memcpy(out_name, p, copy_len);
    out_name[copy_len] = '\0';
  }
}

} // namespace

void BleGamepadLink::gap_cb(int event, void* param) {
  if (g_ble != nullptr) {
    g_ble->on_gap_event(event, param);
  }
}

void BleGamepadLink::hidh_cb(void* handler_args, const char* base, int32_t id, void* event_data) {
  (void)base;
  auto* self = static_cast<BleGamepadLink*>(handler_args);
  if (self != nullptr) {
    self->on_hidh_event(id, event_data);
  }
}

void BleGamepadLink::conn_task_entry(void* arg) {
  auto* self = static_cast<BleGamepadLink*>(arg);
  if (self != nullptr) {
    self->conn_task_loop();
  }
  vTaskDelete(nullptr);
}

bool BleGamepadLink::begin(bool bind_mac, const uint8_t bound_mac[6]) {
  g_ble = this;
  bind_mac_ = bind_mac;
  if (bound_mac != nullptr) {
    std::memcpy(bound_mac_, bound_mac, 6);
  }

  esp_err_t err = esp_event_loop_create_default();
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    return false;
  }

  if (!btStart()) {
    return false;
  }
  if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED) {
    if (esp_bluedroid_init() != ESP_OK) {
      return false;
    }
  }
  if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED) {
    if (esp_bluedroid_enable() != ESP_OK) {
      return false;
    }
  }

  auto gap_adapter = [](esp_gap_ble_cb_event_t ev, esp_ble_gap_cb_param_t* p) {
    BleGamepadLink::gap_cb(static_cast<int>(ev), p);
  };
  if (esp_ble_gap_register_callback(gap_adapter) != ESP_OK) {
    return false;
  }
  if (esp_ble_gattc_register_callback(esp_hidh_gattc_event_handler) != ESP_OK) {
    return false;
  }
  esp_ble_gatt_set_local_mtu(256);

  // Enable BLE SMP bonding (Just Works) required by Xbox / GuliKit KK2 Pro controllers.
  esp_ble_auth_req_t auth_req = ESP_LE_AUTH_BOND;
  esp_ble_io_cap_t iocap = ESP_IO_CAP_NONE;
  uint8_t key_size = 16;
  uint8_t init_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  uint8_t rsp_key = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
  esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(auth_req));
  esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(iocap));
  esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(key_size));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(init_key));
  esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(rsp_key));

  esp_hidh_config_t hidh_cfg{};
  hidh_cfg.callback = &BleGamepadLink::hidh_cb;
  hidh_cfg.event_stack_size = 4096;
  hidh_cfg.callback_arg = this;
  if (esp_hidh_init(&hidh_cfg) != ESP_OK) {
    return false;
  }

  initialized_ = true;
  status_.initialized = true;

  xTaskCreatePinnedToCore(&BleGamepadLink::conn_task_entry, "ble_hid_conn", 4096, this, 2, nullptr, 0);

  esp_ble_gap_set_scan_params(&g_scan_params);
  return true;
}

void BleGamepadLink::start_scan() {
  if (!initialized_) {
    return;
  }
  portENTER_CRITICAL(&g_ble_mux);
  const bool busy = connected_ || connecting_ || pending_connect_;
  if (!busy) {
    scanning_ = true;
    status_.scanning = true;
  }
  portEXIT_CRITICAL(&g_ble_mux);

  if (!busy) {
    // 0 = continuous scan until we find a gamepad and stop scanning.
    esp_ble_gap_start_scanning(0);
  }
}

bool BleGamepadLink::match_advertisement(const uint8_t* bda,
                                         const uint8_t* adv_data,
                                         uint8_t adv_len,
                                         char out_name[40]) const {
  (void)adv_len;
  uint8_t* mutable_adv = const_cast<uint8_t*>(adv_data);
  adv_get_name(mutable_adv, out_name);

  if (bind_mac_) {
    return std::memcmp(bda, bound_mac_, 6) == 0;
  }

  const uint16_t appearance = adv_get_appearance(mutable_adv);
  // Ignore BLE keyboards and mice even if they advertise HID Service 0x1812.
  if (appearance == ESP_HID_APPEARANCE_KEYBOARD || appearance == ESP_HID_APPEARANCE_MOUSE) {
    return false;
  }

  if (appearance == ESP_HID_APPEARANCE_GAMEPAD || appearance == ESP_HID_APPEARANCE_JOYSTICK) {
    return true;
  }

  const bool has_hid = adv_has_hid_service_uuid(mutable_adv);
  if (has_hid) {
    return true;
  }

  if (contains_ci(out_name, "xbox") || contains_ci(out_name, "gulikit") ||
      contains_ci(out_name, "kingkong") || contains_ci(out_name, "kk2") ||
      contains_ci(out_name, "gamepad") || contains_ci(out_name, "controller")) {
    return true;
  }
  return false;
}

void BleGamepadLink::on_gap_event(int raw_event, void* raw_param) {
  const auto event = static_cast<esp_gap_ble_cb_event_t>(raw_event);
  auto* param = static_cast<esp_ble_gap_cb_param_t*>(raw_param);

  switch (event) {
    case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
      if (param->scan_param_cmpl.status == ESP_BT_STATUS_SUCCESS) {
        start_scan();
      }
      break;

    case ESP_GAP_BLE_SCAN_RESULT_EVT: {
      if (param->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT) {
        break;
      }
      bool can_scan = false;
      portENTER_CRITICAL(&g_ble_mux);
      can_scan = scanning_ && !connected_ && !connecting_ && !pending_connect_;
      portEXIT_CRITICAL(&g_ble_mux);
      if (!can_scan) {
        break;
      }

      char name[40] = {};
      if (match_advertisement(param->scan_rst.bda,
                              param->scan_rst.ble_adv,
                              param->scan_rst.adv_data_len + param->scan_rst.scan_rsp_len,
                              name)) {
        portENTER_CRITICAL(&g_ble_mux);
        if (!pending_connect_ && !connected_ && !connecting_) {
          std::memcpy(pending_bda_, param->scan_rst.bda, 6);
          pending_addr_type_ = static_cast<uint8_t>(param->scan_rst.ble_addr_type);
          std::memcpy(pending_name_, name, sizeof(pending_name_));
          pending_connect_ = true;
          scanning_ = false;
          status_.scanning = false;
          status_.connecting = true;
        }
        portEXIT_CRITICAL(&g_ble_mux);
        esp_ble_gap_stop_scanning();
      }
      break;
    }

    case ESP_GAP_BLE_SEC_REQ_EVT:
      // Accept security/pairing request from the gamepad (Just Works bonding).
      esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
      break;

    case ESP_GAP_BLE_AUTH_CMPL_EVT:
      // Authentication complete; esp_hidh continues GATT discovery automatically on success.
      break;

    default:
      break;
  }
}

void BleGamepadLink::on_hidh_event(int32_t id, void* event_data) {
  auto* param = static_cast<esp_hidh_event_data_t*>(event_data);
  const auto ev = static_cast<esp_hidh_event_t>(id);

  switch (ev) {
    case ESP_HIDH_OPEN_EVENT: {
      esp_hidh_dev_t* dev = param->open.dev;
      if (dev == nullptr) {
        portENTER_CRITICAL(&g_ble_mux);
        connecting_ = false;
        connected_ = false;
        status_.connecting = false;
        status_.connected = false;
        request_rescan_ = true;
        portEXIT_CRITICAL(&g_ble_mux);
        break;
      }

      // Parse the gamepad's actual HID Report Map (UUID 0x2A4B).
      rc_control::HidGamepadParser new_parser{};
      size_t num_maps = 0;
      esp_hid_raw_report_map_t* maps = nullptr;
      bool parsed = false;
      if (esp_hidh_dev_report_maps_get(dev, &num_maps, &maps) == ESP_OK && maps != nullptr && num_maps > 0) {
        for (size_t i = 0; i < num_maps; ++i) {
          if (maps[i].data != nullptr && maps[i].len > 0 &&
              new_parser.parse_report_map(maps[i].data, maps[i].len)) {
            parsed = true;
            break;
          }
        }
      }

      // Request responsive BLE connection interval + 500 ms supervision timeout for failsafe.
      const uint8_t* bda = esp_hidh_dev_bda_get(dev);
      if (bda != nullptr) {
        esp_ble_conn_update_params_t conn_params{};
        std::memcpy(conn_params.bda, bda, 6);
        conn_params.min_int = 6;   // 7.5 ms
        conn_params.max_int = 12;  // 15.0 ms
        conn_params.latency = 0;
        conn_params.timeout = 50;  // 500 ms supervision timeout
        esp_ble_gap_update_conn_params(&conn_params);
      }

      const char* dev_name = esp_hidh_dev_name_get(dev);
      const uint16_t vid = esp_hidh_dev_vendor_id_get(dev);
      const uint16_t pid = esp_hidh_dev_product_id_get(dev);

      portENTER_CRITICAL(&g_ble_mux);
      active_dev_ = dev;
      parser_ = new_parser;
      latest_state_ = rc_control::GamepadState{};
      connecting_ = false;
      connected_ = true;
      status_.connecting = false;
      status_.connected = true;
      status_.scanning = false;
      status_.has_report_map = parsed;
      status_.descriptor = parser_.summary();
      status_.vendor_id = vid;
      status_.product_id = pid;
      status_.battery_percent = -1;
      status_.report_count = 0;
      status_.last_report_ms = millis();
      if (bda != nullptr) {
        std::memcpy(status_.peer_mac, bda, 6);
      }
      if (dev_name != nullptr && dev_name[0] != '\0') {
        std::strncpy(status_.device_name, dev_name, sizeof(status_.device_name) - 1);
        status_.device_name[sizeof(status_.device_name) - 1] = '\0';
      } else {
        std::strncpy(status_.device_name, pending_name_, sizeof(status_.device_name) - 1);
        status_.device_name[sizeof(status_.device_name) - 1] = '\0';
      }
      portEXIT_CRITICAL(&g_ble_mux);
      break;
    }

    case ESP_HIDH_BATTERY_EVENT:
      portENTER_CRITICAL(&g_ble_mux);
      status_.battery_percent = static_cast<int8_t>(param->battery.level);
      portEXIT_CRITICAL(&g_ble_mux);
      break;

    case ESP_HIDH_INPUT_EVENT: {
      if (param->input.data == nullptr || param->input.length == 0) {
        break;
      }
      const uint32_t now_ms = millis();
      rc_control::GamepadState decoded{};
      bool ok = false;

      portENTER_CRITICAL(&g_ble_mux);
      ok = parser_.decode_input_report(
          static_cast<uint8_t>(param->input.report_id),
          param->input.data,
          param->input.length,
          decoded);
      if (ok) {
        latest_state_ = decoded;
      }
      status_.last_report_ms = now_ms;
      status_.last_report_id = static_cast<uint8_t>(param->input.report_id);
      const std::size_t copy_n = (param->input.length < sizeof(status_.last_raw))
                                     ? param->input.length
                                     : sizeof(status_.last_raw);
      status_.last_raw_len = static_cast<uint8_t>(copy_n);
      std::memcpy(status_.last_raw, param->input.data, copy_n);
      ++status_.report_count;
      portEXIT_CRITICAL(&g_ble_mux);
      break;
    }

    case ESP_HIDH_CLOSE_EVENT: {
      esp_hidh_dev_t* dev = param->close.dev;
      portENTER_CRITICAL(&g_ble_mux);
      connected_ = false;
      connecting_ = false;
      active_dev_ = nullptr;
      latest_state_ = rc_control::GamepadState{};
      status_.connected = false;
      status_.connecting = false;
      request_rescan_ = true;
      portEXIT_CRITICAL(&g_ble_mux);

      if (dev != nullptr) {
        esp_hidh_dev_free(dev);
      }
      break;
    }

    default:
      break;
  }
}

void BleGamepadLink::conn_task_loop() {
  for (;;) {
    bool do_connect = false;
    bool do_rescan = false;
    esp_bd_addr_t bda{};
    uint8_t addr_type = 0;

    portENTER_CRITICAL(&g_ble_mux);
    if (pending_connect_) {
      std::memcpy(bda, pending_bda_, 6);
      addr_type = pending_addr_type_;
      pending_connect_ = false;
      connecting_ = true;
      do_connect = true;
    } else if (request_rescan_ && !connected_ && !connecting_) {
      request_rescan_ = false;
      do_rescan = true;
    }
    portEXIT_CRITICAL(&g_ble_mux);

    if (do_connect) {
      // Allow GAP scan stop to settle cleanly before opening GATT connection.
      vTaskDelay(pdMS_TO_TICKS(120));
      esp_hidh_dev_t* dev = esp_hidh_dev_open(bda, ESP_HID_TRANSPORT_BLE, addr_type);
      if (dev == nullptr) {
        portENTER_CRITICAL(&g_ble_mux);
        connecting_ = false;
        status_.connecting = false;
        request_rescan_ = true;
        portEXIT_CRITICAL(&g_ble_mux);
        vTaskDelay(pdMS_TO_TICKS(800));
      }
    } else if (do_rescan) {
      vTaskDelay(pdMS_TO_TICKS(500));
      start_scan();
    } else {
      vTaskDelay(pdMS_TO_TICKS(50));
    }
  }
}

bool BleGamepadLink::is_connected() const {
  portENTER_CRITICAL(&g_ble_mux);
  const bool c = connected_;
  portEXIT_CRITICAL(&g_ble_mux);
  return c;
}

bool BleGamepadLink::read_state(rc_control::GamepadState& out, uint32_t& last_report_ms) const {
  portENTER_CRITICAL(&g_ble_mux);
  const bool c = connected_;
  out = latest_state_;
  last_report_ms = status_.last_report_ms;
  portEXIT_CRITICAL(&g_ble_mux);
  return c && out.valid;
}

BleGamepadStatus BleGamepadLink::status() const {
  portENTER_CRITICAL(&g_ble_mux);
  const BleGamepadStatus s = status_;
  portEXIT_CRITICAL(&g_ble_mux);
  return s;
}

void BleGamepadLink::set_bound_mac(bool enable, const uint8_t mac[6]) {
  portENTER_CRITICAL(&g_ble_mux);
  bind_mac_ = enable;
  if (mac != nullptr) {
    std::memcpy(bound_mac_, mac, 6);
  }
  portEXIT_CRITICAL(&g_ble_mux);
}

void BleGamepadLink::disconnect_and_rescan() {
  esp_hidh_dev_t* dev = nullptr;
  portENTER_CRITICAL(&g_ble_mux);
  dev = static_cast<esp_hidh_dev_t*>(active_dev_);
  if (dev == nullptr) {
    request_rescan_ = true;
  }
  portEXIT_CRITICAL(&g_ble_mux);

  if (dev != nullptr) {
    esp_hidh_dev_close(dev);
  }
}

int BleGamepadLink::clear_bonds() {
  int dev_num = esp_ble_get_bond_device_num();
  if (dev_num <= 0) {
    return 0;
  }
  if (dev_num > 16) {
    dev_num = 16;
  }
  esp_ble_bond_dev_t list[16]{};
  int count = dev_num;
  if (esp_ble_get_bond_device_list(&count, list) != ESP_OK) {
    return 0;
  }
  int removed = 0;
  for (int i = 0; i < count; ++i) {
    if (esp_ble_remove_bond_device(list[i].bd_addr) == ESP_OK) {
      ++removed;
    }
  }
  return removed;
}

} // namespace rc_car
