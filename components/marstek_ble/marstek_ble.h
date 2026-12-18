#pragma once

#include "esphome/core/defines.h"
#include "esphome/core/component.h"
#include "esphome/components/ble_client/ble_client.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"

#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif
#ifdef USE_BINARY_SENSOR
#include "esphome/components/binary_sensor/binary_sensor.h"
#endif
#ifdef USE_TEXT_SENSOR
#include "esphome/components/text_sensor/text_sensor.h"
#endif
#ifdef USE_MARSTEK_BLE_PERSISTENT
#ifdef USE_SWITCH
#include "esphome/components/switch/switch.h"
#endif
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif
#ifdef USE_BUTTON
#include "esphome/components/button/button.h"
#endif
#endif  // USE_MARSTEK_BLE_PERSISTENT

#include <array>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace esphome::marstek_ble {

static const char *const MARSTEK_BLE_VERSION = "2026.12.1";
static const char *const TAG = "marstek_ble";

enum class ConnectionMode : uint8_t {
  ON_DEMAND = 0,
  PERSISTENT = 1,
};

struct CommandItem {
  uint8_t cmd;
  std::vector<uint8_t> payload;
  bool is_write{false};
};

class MarstekBLE;

#ifdef USE_MARSTEK_BLE_PERSISTENT
#ifdef USE_SWITCH
class MarstekSwitch final : public switch_::Switch, public Parented<MarstekBLE> {
 public:
  explicit MarstekSwitch(uint8_t cmd) : cmd_(cmd) {}

 protected:
  void write_state(bool state) override;
  uint8_t cmd_;
};
#endif

#ifdef USE_NUMBER
class MarstekNumber final : public number::Number, public Parented<MarstekBLE> {
 public:
  explicit MarstekNumber(uint8_t cmd) : cmd_(cmd) {}

 protected:
  void control(float value) override;
  uint8_t cmd_;
};
#endif

#ifdef USE_BUTTON
class MarstekButton final : public button::Button, public Parented<MarstekBLE> {
 public:
  explicit MarstekButton(uint8_t cmd) : cmd_(cmd) {}

 protected:
  void press_action() override;
  uint8_t cmd_;
};
#endif
#endif  // USE_MARSTEK_BLE_PERSISTENT

class MarstekBLE final : public PollingComponent, public ble_client::BLEClientNode {
#ifdef USE_SENSOR
  SUB_SENSOR(battery_soc)
  SUB_SENSOR(battery_soh)
  SUB_SENSOR(design_capacity)
  SUB_SENSOR(battery_voltage)
  SUB_SENSOR(battery_current)
  SUB_SENSOR(battery_power)
  SUB_SENSOR(battery_temperature)
  SUB_SENSOR(mosfet_temperature)
  SUB_SENSOR(voltage_limit)
  SUB_SENSOR(charge_current_limit)
  SUB_SENSOR(discharge_current_limit)
  SUB_SENSOR(runtime_hours)
  SUB_SENSOR(error_code)
  SUB_SENSOR(warning_code)
  SUB_SENSOR(output_1_power)
  SUB_SENSOR(grid_power)
  SUB_SENSOR(solar_power)
  SUB_SENSOR(temperature_low)
  SUB_SENSOR(temperature_high)
  SUB_SENSOR(power_rating)
  SUB_SENSOR(daily_energy_charged)
  SUB_SENSOR(daily_energy_discharged)
  SUB_SENSOR(total_energy_charged)
  SUB_SENSOR(total_energy_discharged)
  SUB_SENSOR(adaptive_power_out)
  SUB_SENSOR(monthly_energy_charged)
  SUB_SENSOR(monthly_energy_discharged)
#endif

#ifdef USE_BINARY_SENSOR
  SUB_BINARY_SENSOR(wifi_connected)
  SUB_BINARY_SENSOR(mqtt_connected)
  SUB_BINARY_SENSOR(output_1_active)
  SUB_BINARY_SENSOR(external_1_connected)
  SUB_BINARY_SENSOR(smart_meter_connected)
  SUB_BINARY_SENSOR(adaptive_mode)
#endif

#ifdef USE_TEXT_SENSOR
  SUB_TEXT_SENSOR(battery_state)
  SUB_TEXT_SENSOR(work_mode)
  SUB_TEXT_SENSOR(device_type)
  SUB_TEXT_SENSOR(device_id)
  SUB_TEXT_SENSOR(serial_number)
  SUB_TEXT_SENSOR(mac_address)
  SUB_TEXT_SENSOR(firmware_version)
  SUB_TEXT_SENSOR(hardware_version)
  SUB_TEXT_SENSOR(wifi_ssid)
  SUB_TEXT_SENSOR(meter_ip)
  SUB_TEXT_SENSOR(network_info)
  SUB_TEXT_SENSOR(local_api_status)
#endif

#ifdef USE_MARSTEK_BLE_PERSISTENT
#ifdef USE_SWITCH
  SUB_SWITCH(output_1)
  SUB_SWITCH(eps_mode)
  SUB_SWITCH(buzzer)
#endif

#ifdef USE_NUMBER
  SUB_NUMBER(max_power_limit)
  SUB_NUMBER(ac_power_limit)
  SUB_NUMBER(total_power_limit)
#endif

#ifdef USE_BUTTON
  SUB_BUTTON(reboot)
#endif
#endif  // USE_MARSTEK_BLE_PERSISTENT

 public:
  void setup() override;
  void loop() override;
  void update() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }

  void gattc_event_handler(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                           esp_ble_gattc_cb_param_t *param) override;

  void set_connection_mode(ConnectionMode mode) { this->connection_mode_ = mode; }
  void set_command_timeout(uint32_t timeout_ms) { this->command_timeout_ms_ = timeout_ms; }

#ifdef USE_SENSOR
  void set_temp_sensor(uint8_t index, sensor::Sensor *sensor) {
    if (index < this->temp_sensors_.size()) {
      this->temp_sensors_[index] = sensor;
    }
  }
  void set_cell_voltage_sensor(uint8_t index, sensor::Sensor *sensor) {
    if (index < this->cell_voltage_sensors_.size()) {
      this->cell_voltage_sensors_[index] = sensor;
    }
  }
#endif

#ifdef USE_MARSTEK_BLE_PERSISTENT
  void queue_write_command(uint8_t cmd, const std::vector<uint8_t> &payload);
#endif  // USE_MARSTEK_BLE_PERSISTENT

 protected:
  // Global connection arbitration across multiple MarstekBLE instances
  static std::deque<MarstekBLE *> connect_queue_;
  static MarstekBLE *active_connecting_;

  static void request_connect_(MarstekBLE *instance);
  static void release_connect_(MarstekBLE *instance);
  static void process_connect_queue_();

  void enqueue_poll_commands_();
  void send_next_command_();
  void finish_session_();
  void process_incoming_data_(const uint8_t *data, uint16_t len);
  void parse_frame_(uint8_t cmd, const uint8_t *payload, size_t len);

  void parse_runtime_info_(const uint8_t *payload, size_t len);
  void parse_device_info_(const uint8_t *payload, size_t len);
  void parse_wifi_ssid_(const uint8_t *payload, size_t len);
  void parse_timer_info_(const uint8_t *payload, size_t len);
  void parse_bms_data_(const uint8_t *payload, size_t len);
  void parse_meter_ip_(const uint8_t *payload, size_t len);
  void parse_network_info_(const uint8_t *payload, size_t len);
  void parse_local_api_status_(const uint8_t *payload, size_t len);

  bool has_runtime_entities_() const;
  bool has_device_info_entities_() const;
  bool has_wifi_ssid_entities_() const;
  bool has_timer_entities_() const;
  bool has_bms_entities_() const;
  bool has_meter_ip_entities_() const;
  bool has_network_info_entities_() const;
  bool has_local_api_entities_() const;

#ifdef USE_SENSOR
  std::array<sensor::Sensor *, 4> temp_sensors_{};
  std::array<sensor::Sensor *, 16> cell_voltage_sensors_{};
#endif

  ConnectionMode connection_mode_{ConnectionMode::ON_DEMAND};
  uint32_t command_timeout_ms_{2000};

  uint16_t char_write_handle_{0};
  uint16_t char_notify_handle_{0};
  uint16_t cccd_handle_{0};

  bool device_info_fetched_{false};
  bool waiting_response_{false};
  uint8_t expected_cmd_{0};
  uint32_t command_sent_time_{0};

  std::deque<CommandItem> cmd_queue_;
  std::vector<uint8_t> rx_buffer_;
};

}  // namespace esphome::marstek_ble
