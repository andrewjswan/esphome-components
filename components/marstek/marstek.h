#pragma once

#include "esphome/core/component.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"

#include <cstdint>
#include <string>

namespace esphome::marstek {

static const char *const MARSTEK_VERSION = "2026.12.3";
static const char *const TAG = "marstek";

enum class MarstekMode : uint8_t {
  ACTIVE = 0,
  PASSIVE = 1,
  HYBRID = 2,
};

class Marstek : public PollingComponent {
 public:
  void set_ip_address(const std::string &ip) { this->ip_address_ = ip; }
  void set_port(uint16_t port) { this->port_ = port; }
  void set_mode(MarstekMode mode) { this->mode_ = mode; }
#if defined(USE_MARSTEK_MODE_ACTIVE) || defined(USE_MARSTEK_MODE_HYBRID)
  void set_query_id(int query_id) { this->query_id_ = query_id; }
#endif

  void set_grid_connected_binary_sensor(binary_sensor::BinarySensor *bs) { this->grid_connected_ = bs; }
  void set_battery_level_sensor(sensor::Sensor *s) { this->battery_level_ = s; }
  void set_ongrid_power_sensor(sensor::Sensor *s) { this->ongrid_power_ = s; }
  void set_offgrid_power_sensor(sensor::Sensor *s) { this->offgrid_power_ = s; }
  void set_battery_power_sensor(sensor::Sensor *s) { this->battery_power_ = s; }
  void set_battery_capacity_sensor(sensor::Sensor *s) { this->battery_capacity_ = s; }

  void setup() override;
  void update() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

 protected:
  void parse_response_(const char *data, size_t len);

  int sock_{-1};
  std::string ip_address_;
  uint16_t port_{30000};
  MarstekMode mode_{MarstekMode::HYBRID};
  uint32_t target_addr_{0};

#if defined(USE_MARSTEK_MODE_ACTIVE) || defined(USE_MARSTEK_MODE_HYBRID)
  int query_id_{555};
#endif

#ifdef USE_MARSTEK_MODE_HYBRID
  uint32_t last_rx_time_{0};
  bool has_received_{false};
#endif

  binary_sensor::BinarySensor *grid_connected_{nullptr};
  sensor::Sensor *battery_level_{nullptr};
  sensor::Sensor *ongrid_power_{nullptr};
  sensor::Sensor *offgrid_power_{nullptr};
  sensor::Sensor *battery_power_{nullptr};
  sensor::Sensor *battery_capacity_{nullptr};
};

}  // namespace esphome::marstek
