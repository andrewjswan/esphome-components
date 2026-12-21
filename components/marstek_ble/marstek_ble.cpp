#include "marstek_ble.h"

#include "esphome/core/application.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cinttypes>
#include <cmath>
#include <cstring>

namespace esphome::marstek_ble {

static constexpr uint16_t MARSTEK_SERVICE_UUID = 0xFF00;
static constexpr uint16_t MARSTEK_WRITE_CHAR_UUID = 0xFF01;
static constexpr uint16_t MARSTEK_NOTIFY_CHAR_UUID = 0xFF02;
static constexpr uint16_t CCCD_UUID = 0x2902;

static constexpr uint8_t FRAME_START = 0x73;
static constexpr uint8_t FRAME_TYPE = 0x23;

static constexpr uint8_t CMD_RUNTIME_INFO = 0x03;
static constexpr uint8_t CMD_DEVICE_INFO = 0x04;
static constexpr uint8_t CMD_EPS_MODE = 0x05;
static constexpr uint8_t CMD_WIFI_SSID = 0x08;
static constexpr uint8_t CMD_BUZZER = 0x09;
static constexpr uint8_t CMD_OUTPUT_CONTROL = 0x0E;
static constexpr uint8_t CMD_TIMER_INFO = 0x13;
static constexpr uint8_t CMD_BMS_DATA = 0x14;
static constexpr uint8_t CMD_POWER_LIMIT = 0x15;
static constexpr uint8_t CMD_AC_POWER_LIMIT = 0x16;
static constexpr uint8_t CMD_TOTAL_POWER_LIMIT = 0x17;
static constexpr uint8_t CMD_METER_IP = 0x21;
static constexpr uint8_t CMD_NETWORK_INFO = 0x24;
static constexpr uint8_t CMD_REBOOT = 0x25;
static constexpr uint8_t CMD_LOCAL_API_STATUS = 0x28;

std::deque<MarstekBLE *> MarstekBLE::connect_queue_{};
MarstekBLE *MarstekBLE::active_connecting_{nullptr};

#ifdef USE_MARSTEK_BLE_PERSISTENT
#ifdef USE_SWITCH
void MarstekSwitch::write_state(bool state) {
  this->parent_->queue_write_command(this->cmd_, {static_cast<uint8_t>(state ? 0x01 : 0x00)});
  this->publish_state(state);
}
#endif

#ifdef USE_NUMBER
void MarstekNumber::control(float value) {
  uint16_t watts = static_cast<uint16_t>(value);
  std::vector<uint8_t> payload = {
      static_cast<uint8_t>(watts & 0xFF),
      static_cast<uint8_t>((watts >> 8) & 0xFF),
  };
  this->parent_->queue_write_command(this->cmd_, payload);
  this->publish_state(value);
}
#endif

#ifdef USE_BUTTON
void MarstekButton::press_action() { this->parent_->queue_write_command(this->cmd_, {}); }
#endif
#endif  // USE_MARSTEK_BLE_PERSISTENT

void MarstekBLE::request_connect_(MarstekBLE *instance) {
  if (active_connecting_ == instance) {
    return;
  }
  if (std::find(connect_queue_.begin(), connect_queue_.end(), instance) != connect_queue_.end()) {
    return;
  }
  connect_queue_.push_back(instance);
  process_connect_queue_();
}

void MarstekBLE::release_connect_(MarstekBLE *instance) {
  if (active_connecting_ == instance) {
    active_connecting_ = nullptr;
  } else {
    auto it = std::find(connect_queue_.begin(), connect_queue_.end(), instance);
    if (it != connect_queue_.end()) {
      connect_queue_.erase(it);
    }
  }
  process_connect_queue_();
}

void MarstekBLE::process_connect_queue_() {
  if (active_connecting_ != nullptr || connect_queue_.empty()) {
    return;
  }
  active_connecting_ = connect_queue_.front();
  connect_queue_.pop_front();
  ESP_LOGD(TAG, "[%s] Starting BLE connection from queue", active_connecting_->parent_->address_str().c_str());
  active_connecting_->parent_->set_enabled(true);
}

void MarstekBLE::setup() {
  this->parent_->set_enabled(false);
#ifdef USE_MARSTEK_BLE_ON_DEMAND
  if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
    // Trigger initial poll shortly after boot
    this->set_timeout(2000, [this]() { this->update(); });
    return;
  }
#endif
#ifdef USE_MARSTEK_BLE_PERSISTENT
  this->set_timeout(1000, [this]() { request_connect_(this); });
#endif
}

void MarstekBLE::update() {
#ifdef USE_MARSTEK_BLE_ON_DEMAND
  if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
    if (!this->cmd_queue_.empty() || this->waiting_response_ || active_connecting_ == this) {
      ESP_LOGD(TAG, "[%s] Previous on-demand session still active, skipping cycle",
               this->parent_->address_str().c_str());
      return;
    }
    this->enqueue_poll_commands_();
    if (this->cmd_queue_.empty()) {
      return;
    }
    request_connect_(this);
    return;
  }
#endif
#ifdef USE_MARSTEK_BLE_PERSISTENT
  if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED) {
    request_connect_(this);
    return;
  }
  if (!this->cmd_queue_.empty() || this->waiting_response_) {
    ESP_LOGV(TAG, "[%s] Command queue busy, skipping poll cycle", this->parent_->address_str().c_str());
    return;
  }
  this->enqueue_poll_commands_();
  this->send_next_command_();
#endif
}

void MarstekBLE::loop() {
  if (this->waiting_response_) {
    if (App.get_loop_component_start_time() - this->command_sent_time_ > this->command_timeout_ms_) {
      ESP_LOGW(TAG, "[%s] Timeout waiting for response to cmd 0x%02X", this->parent_->address_str().c_str(),
               this->expected_cmd_);
      this->waiting_response_ = false;
#ifdef USE_MARSTEK_BLE_ON_DEMAND
      if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
        this->finish_session_();
        return;
      }
#endif
#ifdef USE_MARSTEK_BLE_PERSISTENT
      this->send_next_command_();
#endif
    }
  }
}

void MarstekBLE::dump_config() {
  ESP_LOGCONFIG(TAG, "Marstek BLE version: %s", MARSTEK_BLE_VERSION);
  ESP_LOGCONFIG(TAG, "  Connection Mode: %s",
                this->connection_mode_ == ConnectionMode::ON_DEMAND ? LOG_STR_LITERAL("on_demand")
                                                                    : LOG_STR_LITERAL("persistent"));
  ESP_LOGCONFIG(TAG, "  Command Timeout: %" PRIu32 " ms", this->command_timeout_ms_);

#ifdef USE_SENSOR
  LOG_SENSOR("  ", "Battery SOC", this->battery_soc_sensor_);
  LOG_SENSOR("  ", "Battery SOH", this->battery_soh_sensor_);
  LOG_SENSOR("  ", "Design Capacity", this->design_capacity_sensor_);
  LOG_SENSOR("  ", "Battery Voltage", this->battery_voltage_sensor_);
  LOG_SENSOR("  ", "Battery Current", this->battery_current_sensor_);
  LOG_SENSOR("  ", "Battery Power", this->battery_power_sensor_);
  LOG_SENSOR("  ", "Battery Temperature", this->battery_temperature_sensor_);
  LOG_SENSOR("  ", "MOSFET Temperature", this->mosfet_temperature_sensor_);
  LOG_SENSOR("  ", "Voltage Limit", this->voltage_limit_sensor_);
  LOG_SENSOR("  ", "Charge Current Limit", this->charge_current_limit_sensor_);
  LOG_SENSOR("  ", "Discharge Current Limit", this->discharge_current_limit_sensor_);
  LOG_SENSOR("  ", "Runtime Hours", this->runtime_hours_sensor_);
  LOG_SENSOR("  ", "Error Code", this->error_code_sensor_);
  LOG_SENSOR("  ", "Warning Code", this->warning_code_sensor_);
  LOG_SENSOR("  ", "Output 1 Power", this->output_1_power_sensor_);
  LOG_SENSOR("  ", "Grid Power", this->grid_power_sensor_);
  LOG_SENSOR("  ", "Solar Power", this->solar_power_sensor_);
  LOG_SENSOR("  ", "Temperature Low", this->temperature_low_sensor_);
  LOG_SENSOR("  ", "Temperature High", this->temperature_high_sensor_);
  LOG_SENSOR("  ", "Power Rating", this->power_rating_sensor_);
  LOG_SENSOR("  ", "Daily Energy Charged", this->daily_energy_charged_sensor_);
  LOG_SENSOR("  ", "Daily Energy Discharged", this->daily_energy_discharged_sensor_);
  LOG_SENSOR("  ", "Total Energy Charged", this->total_energy_charged_sensor_);
  LOG_SENSOR("  ", "Total Energy Discharged", this->total_energy_discharged_sensor_);
  LOG_SENSOR("  ", "Adaptive Power Out", this->adaptive_power_out_sensor_);
  for (size_t i = 0; i < this->temp_sensors_.size(); i++) {
    LOG_SENSOR("  ", "Temperature Sensor", this->temp_sensors_[i]);
  }
  for (size_t i = 0; i < this->cell_voltage_sensors_.size(); i++) {
    LOG_SENSOR("  ", "Cell Voltage", this->cell_voltage_sensors_[i]);
  }
  LOG_SENSOR("  ", "Monthly Energy Charged", this->monthly_energy_charged_sensor_);
  LOG_SENSOR("  ", "Monthly Energy Discharged", this->monthly_energy_discharged_sensor_);
#endif

#ifdef USE_BINARY_SENSOR
  LOG_BINARY_SENSOR("  ", "WiFi Connected", this->wifi_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "MQTT Connected", this->mqtt_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Output 1 Active", this->output_1_active_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "External 1 Connected", this->external_1_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Smart Meter Connected", this->smart_meter_connected_binary_sensor_);
  LOG_BINARY_SENSOR("  ", "Adaptive Mode", this->adaptive_mode_binary_sensor_);
#endif

#ifdef USE_TEXT_SENSOR
  LOG_TEXT_SENSOR("  ", "Battery State", this->battery_state_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Work Mode", this->work_mode_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Device Type", this->device_type_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Device ID", this->device_id_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Serial Number", this->serial_number_text_sensor_);
  LOG_TEXT_SENSOR("  ", "MAC Address", this->mac_address_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Firmware Version", this->firmware_version_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Hardware Version", this->hardware_version_text_sensor_);
  LOG_TEXT_SENSOR("  ", "WiFi SSID", this->wifi_ssid_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Meter IP", this->meter_ip_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Network Info", this->network_info_text_sensor_);
  LOG_TEXT_SENSOR("  ", "Local API Status", this->local_api_status_text_sensor_);
#endif

#ifdef USE_MARSTEK_BLE_PERSISTENT
#ifdef USE_SWITCH
  LOG_SWITCH("  ", "Output 1", this->output_1_switch_);
  LOG_SWITCH("  ", "EPS Mode", this->eps_mode_switch_);
  LOG_SWITCH("  ", "Buzzer", this->buzzer_switch_);
#endif

#ifdef USE_NUMBER
  LOG_NUMBER("  ", "Max Power Limit", this->max_power_limit_number_);
  LOG_NUMBER("  ", "AC Power Limit", this->ac_power_limit_number_);
  LOG_NUMBER("  ", "Total Power Limit", this->total_power_limit_number_);
#endif

#ifdef USE_BUTTON
  LOG_BUTTON("  ", "Reboot", this->reboot_button_);
#endif
#endif  // USE_MARSTEK_BLE_PERSISTENT
}

void MarstekBLE::gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                                     esp_ble_gattc_cb_param_t *param) {
  switch (event) {
    case ESP_GATTC_OPEN_EVT: {
      if (param->open.status != ESP_GATT_OK) {
        ESP_LOGW(TAG, "[%s] Failed to open GATT connection, status=%d", this->parent_->address_str().c_str(),
                 param->open.status);
        this->finish_session_();
      }
      break;
    }

    case ESP_GATTC_DISCONNECT_EVT: {
      ESP_LOGD(TAG, "[%s] Disconnected (reason=%d)", this->parent_->address_str().c_str(), param->disconnect.reason);
      this->char_write_handle_ = 0;
      this->char_notify_handle_ = 0;
      this->cccd_handle_ = 0;
      this->waiting_response_ = false;
      this->rx_buffer_.clear();
      this->node_state = esp32_ble_tracker::ClientState::IDLE;

#ifdef USE_MARSTEK_BLE_ON_DEMAND
      if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
        this->cmd_queue_.clear();
        this->parent_->set_enabled(false);
        release_connect_(this);
        break;
      }
#endif
#ifdef USE_MARSTEK_BLE_PERSISTENT
      release_connect_(this);
      this->set_timeout(5000, [this]() {
        if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED) {
          request_connect_(this);
        }
      });
#endif
      break;
    }

    case ESP_GATTC_SEARCH_CMPL_EVT: {
      auto *write_chr = this->parent_->get_characteristic(MARSTEK_SERVICE_UUID, MARSTEK_WRITE_CHAR_UUID);
      if (write_chr == nullptr) {
        ESP_LOGE(TAG, "[%s] Write characteristic 0xFF01 not found", this->parent_->address_str().c_str());
        this->finish_session_();
        break;
      }
      this->char_write_handle_ = write_chr->handle;

      auto *notify_chr = this->parent_->get_characteristic(MARSTEK_SERVICE_UUID, MARSTEK_NOTIFY_CHAR_UUID);
      if (notify_chr == nullptr) {
        ESP_LOGE(TAG, "[%s] Notify characteristic 0xFF02 not found", this->parent_->address_str().c_str());
        this->finish_session_();
        break;
      }
      this->char_notify_handle_ = notify_chr->handle;

      auto *descr = this->parent_->get_descriptor(MARSTEK_SERVICE_UUID, MARSTEK_NOTIFY_CHAR_UUID, CCCD_UUID);
      if (descr != nullptr) {
        this->cccd_handle_ = descr->handle;
      }

      esp_err_t status = esp_ble_gattc_register_for_notify(this->parent_->get_gattc_if(),
                                                           this->parent_->get_remote_bda(), this->char_notify_handle_);
      if (status != ESP_OK) {
        ESP_LOGE(TAG, "[%s] register_for_notify failed, status=%d", this->parent_->address_str().c_str(), status);
        this->finish_session_();
      }
      break;
    }

    case ESP_GATTC_REG_FOR_NOTIFY_EVT: {
      if (param->reg_for_notify.status != ESP_GATT_OK) {
        ESP_LOGE(TAG, "[%s] REG_FOR_NOTIFY failed, status=%d", this->parent_->address_str().c_str(),
                 param->reg_for_notify.status);
        this->finish_session_();
        break;
      }
      this->node_state = esp32_ble_tracker::ClientState::ESTABLISHED;

#ifdef USE_MARSTEK_BLE_PERSISTENT
      if (this->connection_mode_ == ConnectionMode::PERSISTENT) {
        // Release connection lock so other devices can establish their persistent connections
        release_connect_(this);
        if (this->cmd_queue_.empty()) {
          this->enqueue_poll_commands_();
        }
      }
#endif

      this->send_next_command_();
      break;
    }

    case ESP_GATTC_NOTIFY_EVT: {
      if (param->notify.handle == this->char_notify_handle_) {
        this->process_incoming_data_(param->notify.value, param->notify.value_len);
      }
      break;
    }

    default:
      break;
  }
}

#ifdef USE_MARSTEK_BLE_PERSISTENT
void MarstekBLE::queue_write_command(uint8_t cmd, const std::vector<uint8_t> &payload) {
  if (this->connection_mode_ != ConnectionMode::PERSISTENT) {
    ESP_LOGW(TAG, "[%s] Control commands are only supported in persistent mode", this->parent_->address_str().c_str());
    return;
  }
  if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED) {
    ESP_LOGW(TAG, "[%s] Cannot send command 0x%02X: BLE not connected", this->parent_->address_str().c_str(), cmd);
    return;
  }
  this->cmd_queue_.push_front(CommandItem{cmd, payload, true});
  if (!this->waiting_response_) {
    this->send_next_command_();
  }
}
#endif  // USE_MARSTEK_BLE_PERSISTENT

void MarstekBLE::send_next_command_() {
  if (this->node_state != esp32_ble_tracker::ClientState::ESTABLISHED || this->char_write_handle_ == 0) {
    return;
  }
  if (this->cmd_queue_.empty()) {
#ifdef USE_MARSTEK_BLE_ON_DEMAND
    if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
      this->finish_session_();
    }
#endif
    return;
  }

  CommandItem item = std::move(this->cmd_queue_.front());
  this->cmd_queue_.pop_front();

  std::vector<uint8_t> frame;
  frame.reserve(5 + item.payload.size());
  frame.push_back(FRAME_START);
  frame.push_back(static_cast<uint8_t>(5 + item.payload.size()));
  frame.push_back(FRAME_TYPE);
  frame.push_back(item.cmd);
  frame.insert(frame.end(), item.payload.begin(), item.payload.end());

  uint8_t checksum = 0;
  for (uint8_t b : frame) {
    checksum ^= b;
  }
  frame.push_back(checksum);

  ESP_LOGV(TAG, "[%s] TX cmd=0x%02X (%zu bytes)", this->parent_->address_str().c_str(), item.cmd, frame.size());

  esp_err_t err =
      esp_ble_gattc_write_char(this->parent_->get_gattc_if(), this->parent_->get_conn_id(), this->char_write_handle_,
                               frame.size(), frame.data(), ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "[%s] Failed to write cmd 0x%02X, err=%d", this->parent_->address_str().c_str(), item.cmd, err);
#ifdef USE_MARSTEK_BLE_ON_DEMAND
    if (this->connection_mode_ == ConnectionMode::ON_DEMAND) {
      this->finish_session_();
    }
#endif
    return;
  }

  this->expected_cmd_ = item.cmd;
  this->waiting_response_ = true;
  this->command_sent_time_ = millis();
}

void MarstekBLE::finish_session_() {
  this->cmd_queue_.clear();
  this->waiting_response_ = false;
  this->rx_buffer_.clear();
  this->node_state = esp32_ble_tracker::ClientState::IDLE;
  this->parent_->set_enabled(false);
  release_connect_(this);
}

void MarstekBLE::process_incoming_data_(const uint8_t *data, uint16_t len) {
  this->rx_buffer_.insert(this->rx_buffer_.end(), data, data + len);

  while (this->rx_buffer_.size() >= 5) {
    // Synchronize to FRAME_START (0x73)
    if (this->rx_buffer_[0] != FRAME_START) {
      this->rx_buffer_.erase(this->rx_buffer_.begin());
      continue;
    }

    uint8_t frame_len = this->rx_buffer_[1];
    if (frame_len < 5) {
      this->rx_buffer_.erase(this->rx_buffer_.begin());
      continue;
    }

    if (this->rx_buffer_[2] != FRAME_TYPE) {
      this->rx_buffer_.erase(this->rx_buffer_.begin());
      continue;
    }

    // Wait until full frame arrives across fragmented BLE packets
    if (this->rx_buffer_.size() < frame_len) {
      return;
    }

    uint8_t expected_xor = 0;
    for (size_t i = 0; i < static_cast<size_t>(frame_len - 1); i++) {
      expected_xor ^= this->rx_buffer_[i];
    }

    uint8_t actual_xor = this->rx_buffer_[frame_len - 1];
    if (expected_xor != actual_xor) {
      ESP_LOGW(TAG, "[%s] Checksum mismatch: expected 0x%02X, got 0x%02X", this->parent_->address_str().c_str(),
               expected_xor, actual_xor);
      this->rx_buffer_.erase(this->rx_buffer_.begin());
      continue;
    }

    uint8_t cmd = this->rx_buffer_[3];
    const uint8_t *payload = this->rx_buffer_.data() + 4;
    size_t payload_len = frame_len - 5;

    ESP_LOGV(TAG, "[%s] RX cmd=0x%02X payload_len=%zu", this->parent_->address_str().c_str(), cmd, payload_len);
    this->parse_frame_(cmd, payload, payload_len);

    this->rx_buffer_.erase(this->rx_buffer_.begin(), this->rx_buffer_.begin() + frame_len);

    if (this->waiting_response_ && cmd == this->expected_cmd_) {
      this->waiting_response_ = false;
      this->send_next_command_();
    }
  }
}
void MarstekBLE::enqueue_poll_commands_() {
  if (!this->device_info_fetched_ && this->has_device_info_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_DEVICE_INFO, {}, false});
  }
  if (this->has_bms_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_BMS_DATA, {}, false});
  }
  if (this->has_runtime_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_RUNTIME_INFO, {}, false});
  }
  if (this->has_timer_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_TIMER_INFO, {}, false});
  }
  if (this->has_wifi_ssid_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_WIFI_SSID, {}, false});
  }
  if (this->has_meter_ip_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_METER_IP, {}, false});
  }
  if (this->has_network_info_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_NETWORK_INFO, {}, false});
  }
  if (this->has_local_api_entities_()) {
    this->cmd_queue_.push_back(CommandItem{CMD_LOCAL_API_STATUS, {}, false});
  }
}

void MarstekBLE::parse_frame_(uint8_t cmd, const uint8_t *payload, size_t len) {
  switch (cmd) {
    case CMD_RUNTIME_INFO:
      this->parse_runtime_info_(payload, len);
      break;
    case CMD_DEVICE_INFO:
      this->parse_device_info_(payload, len);
      this->device_info_fetched_ = true;
      break;
    case CMD_WIFI_SSID:
      this->parse_wifi_ssid_(payload, len);
      break;
    case CMD_TIMER_INFO:
      this->parse_timer_info_(payload, len);
      break;
    case CMD_BMS_DATA:
      this->parse_bms_data_(payload, len);
      break;
    case CMD_METER_IP:
      this->parse_meter_ip_(payload, len);
      break;
    case CMD_NETWORK_INFO:
      this->parse_network_info_(payload, len);
      break;
    case CMD_LOCAL_API_STATUS:
      this->parse_local_api_status_(payload, len);
      break;
    default:
      ESP_LOGV(TAG, "[%s] Received ack or unhandled cmd=0x%02X", this->parent_->address_str().c_str(), cmd);
      break;
  }
}

bool MarstekBLE::has_runtime_entities_() const {
#ifdef USE_SENSOR
  if (this->output_1_power_sensor_ != nullptr || this->grid_power_sensor_ != nullptr ||
      this->solar_power_sensor_ != nullptr || this->temperature_low_sensor_ != nullptr ||
      this->temperature_high_sensor_ != nullptr || this->power_rating_sensor_ != nullptr ||
      this->daily_energy_charged_sensor_ != nullptr || this->daily_energy_discharged_sensor_ != nullptr ||
      this->monthly_energy_charged_sensor_ != nullptr || this->monthly_energy_discharged_sensor_ != nullptr ||
      this->total_energy_charged_sensor_ != nullptr || this->total_energy_discharged_sensor_ != nullptr) {
    return true;
  }
#endif
#ifdef USE_BINARY_SENSOR
  if (this->wifi_connected_binary_sensor_ != nullptr || this->mqtt_connected_binary_sensor_ != nullptr ||
      this->output_1_active_binary_sensor_ != nullptr || this->external_1_connected_binary_sensor_ != nullptr) {
    return true;
  }
#endif
#ifdef USE_TEXT_SENSOR
  if (this->work_mode_text_sensor_ != nullptr) {
    return true;
  }
#endif
  return false;
}

bool MarstekBLE::has_device_info_entities_() const {
#ifdef USE_TEXT_SENSOR
  if (this->device_type_text_sensor_ != nullptr || this->device_id_text_sensor_ != nullptr ||
      this->serial_number_text_sensor_ != nullptr || this->mac_address_text_sensor_ != nullptr ||
      this->firmware_version_text_sensor_ != nullptr || this->hardware_version_text_sensor_ != nullptr) {
    return true;
  }
#endif
  return false;
}

bool MarstekBLE::has_wifi_ssid_entities_() const {
#ifdef USE_TEXT_SENSOR
  return this->wifi_ssid_text_sensor_ != nullptr;
#else
  return false;
#endif
}

bool MarstekBLE::has_timer_entities_() const {
#ifdef USE_SENSOR
  if (this->adaptive_power_out_sensor_ != nullptr) {
    return true;
  }
#endif
#ifdef USE_BINARY_SENSOR
  if (this->smart_meter_connected_binary_sensor_ != nullptr || this->adaptive_mode_binary_sensor_ != nullptr) {
    return true;
  }
#endif
  return false;
}

bool MarstekBLE::has_bms_entities_() const {
#ifdef USE_SENSOR
  if (this->battery_soc_sensor_ != nullptr || this->battery_soh_sensor_ != nullptr ||
      this->design_capacity_sensor_ != nullptr || this->battery_voltage_sensor_ != nullptr ||
      this->battery_current_sensor_ != nullptr || this->battery_power_sensor_ != nullptr ||
      this->battery_temperature_sensor_ != nullptr || this->mosfet_temperature_sensor_ != nullptr ||
      this->voltage_limit_sensor_ != nullptr || this->charge_current_limit_sensor_ != nullptr ||
      this->discharge_current_limit_sensor_ != nullptr || this->runtime_hours_sensor_ != nullptr ||
      this->error_code_sensor_ != nullptr || this->warning_code_sensor_ != nullptr) {
    return true;
  }
  for (auto *s : this->temp_sensors_) {
    if (s != nullptr) {
      return true;
    }
  }
  for (auto *s : this->cell_voltage_sensors_) {
    if (s != nullptr) {
      return true;
    }
  }
#endif
#ifdef USE_TEXT_SENSOR
  if (this->battery_state_text_sensor_ != nullptr) {
    return true;
  }
#endif
  return false;
}

bool MarstekBLE::has_meter_ip_entities_() const {
#ifdef USE_TEXT_SENSOR
  return this->meter_ip_text_sensor_ != nullptr;
#else
  return false;
#endif
}

bool MarstekBLE::has_network_info_entities_() const {
#ifdef USE_TEXT_SENSOR
  return this->network_info_text_sensor_ != nullptr;
#else
  return false;
#endif
}

bool MarstekBLE::has_local_api_entities_() const {
#ifdef USE_TEXT_SENSOR
  return this->local_api_status_text_sensor_ != nullptr;
#else
  return false;
#endif
}
void MarstekBLE::parse_runtime_info_(const uint8_t *payload, size_t len) {
  if (len < 37) {
    ESP_LOGW(TAG, "[%s] Runtime info payload too short: %zu bytes", this->parent_->address_str().c_str(), len);
    return;
  }

  auto read_u16 = [payload](size_t offset) -> uint16_t { return encode_uint16(payload[offset + 1], payload[offset]); };
  auto read_s16 = [payload](size_t offset) -> int16_t {
    return static_cast<int16_t>(encode_uint16(payload[offset + 1], payload[offset]));
  };
  auto read_u32 = [payload](size_t offset) -> uint32_t {
    return encode_uint32(payload[offset + 3], payload[offset + 2], payload[offset + 1], payload[offset]);
  };

#ifdef USE_BINARY_SENSOR
  PUBLISH_STATE(this->wifi_connected_binary_sensor_, (payload[15] & 0x01) != 0);
  PUBLISH_STATE(this->mqtt_connected_binary_sensor_, (payload[15] & 0x02) != 0);
  PUBLISH_STATE(this->output_1_active_binary_sensor_, payload[16] != 0);
  PUBLISH_STATE(this->external_1_connected_binary_sensor_, payload[28] != 0);
#endif

#ifdef USE_SENSOR
  PUBLISH_STATE(this->output_1_power_sensor_, static_cast<float>(read_u16(20)));
#endif

  // Long format (60+ bytes)
  if (len >= 60) {
#ifdef USE_SENSOR
    PUBLISH_STATE(this->temperature_low_sensor_, static_cast<float>(read_s16(33)) / 10.0f);
    PUBLISH_STATE(this->temperature_high_sensor_, static_cast<float>(read_s16(35)) / 10.0f);
#endif
  }

  // Extended format (100+ bytes)
  if (len >= 100) {
#ifdef USE_SENSOR
    PUBLISH_STATE(this->grid_power_sensor_, static_cast<float>(read_s16(0)));
    PUBLISH_STATE(this->solar_power_sensor_, static_cast<float>(read_s16(2)));
    PUBLISH_STATE(this->daily_energy_charged_sensor_, static_cast<float>(read_u32(14)) / 100.0f);
    PUBLISH_STATE(this->monthly_energy_charged_sensor_, static_cast<float>(read_u32(18)) / 1000.0f);
    PUBLISH_STATE(this->daily_energy_discharged_sensor_, static_cast<float>(read_u32(22)) / 100.0f);
    PUBLISH_STATE(this->monthly_energy_discharged_sensor_, static_cast<float>(read_u32(26)) / 100.0f);
    PUBLISH_STATE(this->total_energy_charged_sensor_, static_cast<float>(read_u32(41)) / 100.0f);
    PUBLISH_STATE(this->total_energy_discharged_sensor_, static_cast<float>(read_u32(45)) / 100.0f);
    PUBLISH_STATE(this->power_rating_sensor_, static_cast<float>(read_u16(74)));
#endif

#ifdef USE_TEXT_SENSOR
    if (this->work_mode_text_sensor_ != nullptr) {
      char mode_buf[16];
      snprintf(mode_buf, sizeof(mode_buf), "%u", static_cast<unsigned>(payload[4]));
      this->work_mode_text_sensor_->publish_state(mode_buf);
    }
#endif
  }
}

void MarstekBLE::parse_bms_data_(const uint8_t *payload, size_t len) {
  if (len < 80) {
    ESP_LOGW(TAG, "[%s] BMS data payload too short: %zu bytes", this->parent_->address_str().c_str(), len);
    return;
  }

  auto read_u16 = [payload](size_t offset) -> uint16_t { return encode_uint16(payload[offset + 1], payload[offset]); };
  auto read_s16 = [payload](size_t offset) -> int16_t {
    return static_cast<int16_t>(encode_uint16(payload[offset + 1], payload[offset]));
  };
  auto read_u32 = [payload](size_t offset) -> uint32_t {
    return encode_uint32(payload[offset + 3], payload[offset + 2], payload[offset + 1], payload[offset]);
  };

  float voltage = static_cast<float>(read_u16(14)) / 100.0f;
  float current = static_cast<float>(read_s16(16)) / 10.0f;
  float power = voltage * current;

#ifdef USE_SENSOR
  PUBLISH_STATE(this->voltage_limit_sensor_, static_cast<float>(read_u16(2)) / 10.0f);
  PUBLISH_STATE(this->charge_current_limit_sensor_, static_cast<float>(read_u16(4)) / 10.0f);
  PUBLISH_STATE(this->discharge_current_limit_sensor_, static_cast<float>(read_s16(6)) / 10.0f);
  PUBLISH_STATE(this->battery_soc_sensor_, static_cast<float>(read_u16(8)));
  PUBLISH_STATE(this->battery_soh_sensor_, static_cast<float>(read_u16(10)));
  PUBLISH_STATE(this->design_capacity_sensor_, static_cast<float>(read_u16(12)));
  PUBLISH_STATE(this->battery_voltage_sensor_, voltage);
  PUBLISH_STATE(this->battery_current_sensor_, current);
  PUBLISH_STATE(this->battery_power_sensor_, power);
  PUBLISH_STATE(this->battery_temperature_sensor_, static_cast<float>(read_u16(18)));
  PUBLISH_STATE(this->error_code_sensor_, static_cast<float>(read_u16(26)));
  PUBLISH_STATE(this->warning_code_sensor_, static_cast<float>(read_u32(28)));
  PUBLISH_STATE(this->runtime_hours_sensor_, static_cast<float>(read_u32(32)) / 3600000.0f);
  PUBLISH_STATE(this->mosfet_temperature_sensor_, static_cast<float>(read_u16(38)));

  for (size_t i = 0; i < this->temp_sensors_.size(); i++) {
    size_t offset = 40 + (i * 2);
    PUBLISH_STATE(this->temp_sensors_[i], static_cast<float>(read_u16(offset)));
  }

  for (size_t i = 0; i < this->cell_voltage_sensors_.size(); i++) {
    size_t offset = 48 + (i * 2);
    if (offset + 1 < len) {
      PUBLISH_STATE(this->cell_voltage_sensors_[i], static_cast<float>(read_u16(offset)) / 1000.0f);
    }
  }
#endif

#ifdef USE_TEXT_SENSOR
  if (this->battery_state_text_sensor_ != nullptr) {
    if (std::fabs(power) < 5.0f) {
      this->battery_state_text_sensor_->publish_state("inactive");
    } else if (power > 0.0f) {
      this->battery_state_text_sensor_->publish_state("charging");
    } else {
      this->battery_state_text_sensor_->publish_state("discharging");
    }
  }
#endif
}

void MarstekBLE::parse_device_info_(const uint8_t *payload, size_t len) {
#ifdef USE_TEXT_SENSOR
  std::string info(reinterpret_cast<const char *>(payload), len);
  size_t start = 0;

  while (start < info.size()) {
    size_t comma = info.find(',', start);
    std::string pair = info.substr(start, comma == std::string::npos ? std::string::npos : comma - start);
    size_t eq = pair.find('=');

    if (eq != std::string::npos) {
      std::string key = pair.substr(0, eq);
      std::string val = pair.substr(eq + 1);

      auto trim = [](std::string &s) {
        size_t first = s.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) {
          s.clear();
          return;
        }
        size_t last = s.find_last_not_of(" \t\r\n");
        s = s.substr(first, last - first + 1);
      };

      trim(key);
      trim(val);

      if (key == "type") {
        PUBLISH_STATE(this->device_type_text_sensor_, val);
      } else if (key == "id") {
        PUBLISH_STATE(this->device_id_text_sensor_, val);
      } else if (key == "sn") {
        PUBLISH_STATE(this->serial_number_text_sensor_, val);
      } else if (key == "mac") {
        PUBLISH_STATE(this->mac_address_text_sensor_, val);
      } else if (key == "dev_ver" || key == "fc_ver" || key == "fw") {
        PUBLISH_STATE(this->firmware_version_text_sensor_, val);
      } else if (key == "hw") {
        PUBLISH_STATE(this->hardware_version_text_sensor_, val);
      }
    }

    if (comma == std::string::npos) {
      break;
    }
    start = comma + 1;
  }
#endif
}

void MarstekBLE::parse_wifi_ssid_(const uint8_t *payload, size_t len) {
#ifdef USE_TEXT_SENSOR
  if (this->wifi_ssid_text_sensor_ != nullptr) {
    std::string ssid(reinterpret_cast<const char *>(payload), len);
    size_t end = ssid.find('\0');
    if (end != std::string::npos) {
      ssid.erase(end);
    }
    this->wifi_ssid_text_sensor_->publish_state(ssid);
  }
#endif
}

void MarstekBLE::parse_timer_info_(const uint8_t *payload, size_t len) {
  if (len < 40) {
    ESP_LOGW(TAG, "[%s] Timer info payload too short: %zu bytes", this->parent_->address_str().c_str(), len);
    return;
  }

#ifdef USE_BINARY_SENSOR
  PUBLISH_STATE(this->adaptive_mode_binary_sensor_, payload[0] != 0);
  PUBLISH_STATE(this->smart_meter_connected_binary_sensor_, payload[37] != 0);
#endif

#ifdef USE_SENSOR
  uint16_t adaptive_power = encode_uint16(payload[39], payload[38]);
  PUBLISH_STATE(this->adaptive_power_out_sensor_, static_cast<float>(adaptive_power));
#endif
}
void MarstekBLE::parse_meter_ip_(const uint8_t *payload, size_t len) {
#ifdef USE_TEXT_SENSOR
  if (this->meter_ip_text_sensor_ == nullptr) {
    return;
  }
  bool all_ff = true;
  for (size_t i = 0; i < len; i++) {
    if (payload[i] != 0xFF) {
      all_ff = false;
      break;
    }
  }
  if (all_ff) {
    this->meter_ip_text_sensor_->publish_state("not_set");
    return;
  }
  std::string ip;
  ip.reserve(len);
  for (size_t i = 0; i < len; i++) {
    if (payload[i] != 0x00) {
      ip.push_back(static_cast<char>(payload[i]));
    }
  }
  this->meter_ip_text_sensor_->publish_state(ip);
#endif
}

void MarstekBLE::parse_network_info_(const uint8_t *payload, size_t len) {
#ifdef USE_TEXT_SENSOR
  if (this->network_info_text_sensor_ != nullptr) {
    std::string info(reinterpret_cast<const char *>(payload), len);
    size_t end = info.find('\0');
    if (end != std::string::npos) {
      info.erase(end);
    }
    this->network_info_text_sensor_->publish_state(info);
  }
#endif
}

void MarstekBLE::parse_local_api_status_(const uint8_t *payload, size_t len) {
#ifdef USE_TEXT_SENSOR
  if (this->local_api_status_text_sensor_ == nullptr || len < 3) {
    return;
  }
  uint16_t port = encode_uint16(payload[2], payload[1]);
  char buf[32];
  snprintf(buf, sizeof(buf), "%s/%u", payload[0] == 1 ? "enabled" : "disabled", static_cast<unsigned>(port));
  this->local_api_status_text_sensor_->publish_state(buf);
#endif
}

}  // namespace esphome::marstek_ble
