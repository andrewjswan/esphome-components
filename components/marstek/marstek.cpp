#include "marstek.h"

#include "esphome/components/json/json_util.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cstdio>
#include <fcntl.h>
#include <lwip/sockets.h>

namespace esphome::marstek {

static const char *mode_to_string(MarstekMode mode) {
  switch (mode) {
#ifdef USE_MARSTEK_MODE_ACTIVE
    case MarstekMode::ACTIVE:
      return "active";
#endif
#ifdef USE_MARSTEK_MODE_PASSIVE
    case MarstekMode::PASSIVE:
      return "passive";
#endif
#ifdef USE_MARSTEK_MODE_HYBRID
    case MarstekMode::HYBRID:
      return "hybrid";
#endif
    default:
      return "unknown";
  }
}

void Marstek::setup() {
  this->target_addr_ = inet_addr(this->ip_address_.c_str());

  this->sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (this->sock_ < 0) {
    ESP_LOGE(TAG, "Failed to create UDP socket");
    this->mark_failed();
    return;
  }

  int opt = 1;
  setsockopt(this->sock_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  setsockopt(this->sock_, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt));

  int flags = fcntl(this->sock_, F_GETFL, 0);
  fcntl(this->sock_, F_SETFL, flags | O_NONBLOCK);

  struct sockaddr_in bind_addr{};
  bind_addr.sin_family = AF_INET;
  bind_addr.sin_addr.s_addr = htonl(INADDR_ANY);
  bind_addr.sin_port = htons(this->port_);

  if (bind(this->sock_, (struct sockaddr *) &bind_addr, sizeof(bind_addr)) < 0) {
    ESP_LOGE(TAG, "Failed to bind socket to port %u", this->port_);
    close(this->sock_);
    this->sock_ = -1;
    this->mark_failed();
    return;
  }

  ESP_LOGI(TAG, "Marstek monitor started (%s:%u, mode: %s)", this->ip_address_.c_str(), this->port_,
           mode_to_string(this->mode_));
}

void Marstek::update() {
  if (this->sock_ < 0) {
    return;
  }

#ifdef USE_MARSTEK_MODE_PASSIVE
  if (this->mode_ == MarstekMode::PASSIVE) {
    return;
  }
#endif

#ifdef USE_MARSTEK_MODE_HYBRID
  if (this->mode_ == MarstekMode::HYBRID && this->has_received_) {
    uint32_t elapsed = millis() - this->last_rx_time_;
    if (elapsed < this->get_update_interval()) {
      ESP_LOGV(TAG, "Skipping active query in hybrid mode (last reply %u ms ago)", elapsed);
      return;
    }
  }
#endif

#if defined(USE_MARSTEK_MODE_ACTIVE) || defined(USE_MARSTEK_MODE_HYBRID)
  char payload[64];
  int payload_len =
      snprintf(payload, sizeof(payload), R"({"id":%d,"method":"ES.GetStatus","params":{"id":0}})", this->query_id_);
  if (payload_len <= 0 || static_cast<size_t>(payload_len) >= sizeof(payload)) {
    ESP_LOGE(TAG, "Failed to format ES.GetStatus query");
    return;
  }

  struct sockaddr_in dst_addr{};
  dst_addr.sin_family = AF_INET;
  dst_addr.sin_addr.s_addr = this->target_addr_;
  dst_addr.sin_port = htons(this->port_);

  ssize_t sent = sendto(this->sock_, payload, static_cast<size_t>(payload_len), 0, (struct sockaddr *) &dst_addr,
                        sizeof(dst_addr));

  if (sent < 0) {
    ESP_LOGW(TAG, "Failed to send ES.GetStatus query");
  }
#endif
}

void Marstek::loop() {
  if (this->sock_ < 0) {
    return;
  }

  char buf[1024];
  struct sockaddr_in src_addr{};
  socklen_t addr_len = sizeof(src_addr);

  while (true) {
    addr_len = sizeof(src_addr);
    ssize_t len = recvfrom(this->sock_, buf, sizeof(buf) - 1, 0, (struct sockaddr *) &src_addr, &addr_len);
    if (len <= 0) {
      break;
    }

    if (src_addr.sin_addr.s_addr != this->target_addr_) {
      continue;
    }

    buf[len] = '\0';
    this->parse_response_(buf, static_cast<size_t>(len));
  }
}

void Marstek::parse_response_(const char *data, size_t len) {
  json::parse_json(std::string(data, len), [this](JsonObject root) -> bool {
    if (!root["result"].is<JsonObject>()) {
      return false;
    }

#ifdef USE_MARSTEK_MODE_ACTIVE
    if (this->mode_ == MarstekMode::ACTIVE && (root["id"] | 0) != this->query_id_) {
      return false;
    }
#endif

    JsonObject res = root["result"];

    // Verify essential status fields exist before updating states
    if (!res["bat_soc"].is<float>() || !res["ongrid_power"].is<float>()) {
      return false;
    }

#ifdef USE_MARSTEK_MODE_HYBRID
    if (this->mode_ == MarstekMode::HYBRID) {
      this->last_rx_time_ = millis();
      this->has_received_ = true;
    }
#endif

    float soc = res["bat_soc"].as<float>();
    float ongrid = res["ongrid_power"].as<float>();
    float offgrid = res["offgrid_power"] | 0.0f;
    float bat_pwr = res["bat_power"].is<float>() ? res["bat_power"].as<float>() : (ongrid + offgrid);

    if (this->battery_level_ != nullptr) {
      this->battery_level_->publish_state(soc);
    }
    if (this->ongrid_power_ != nullptr) {
      this->ongrid_power_->publish_state(ongrid);
    }
    if (this->offgrid_power_ != nullptr && res["offgrid_power"].is<float>()) {
      this->offgrid_power_->publish_state(offgrid);
    }
    if (this->battery_power_ != nullptr) {
      this->battery_power_->publish_state(bat_pwr);
    }
    if (this->battery_capacity_ != nullptr && res["bat_cap"].is<float>()) {
      this->battery_capacity_->publish_state(res["bat_cap"].as<float>());
    }

    if (this->grid_connected_ != nullptr) {
      // Grid is present if drawing power from grid, or battery is full and not discharging
      bool grid_ok = (ongrid != 0.0f) || (soc >= 99.0f && bat_pwr <= 0.0f);
      this->grid_connected_->publish_state(grid_ok);
    }

    return true;
  });
}

void Marstek::dump_config() {
  ESP_LOGCONFIG(TAG, "Marstek version: %s", MARSTEK_VERSION);
  ESP_LOGCONFIG(TAG, "  IP Address: %s", this->ip_address_.c_str());
  ESP_LOGCONFIG(TAG, "  Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  Mode: %s", mode_to_string(this->mode_));
#if defined(USE_MARSTEK_MODE_ACTIVE) || defined(USE_MARSTEK_MODE_HYBRID)
  if (this->mode_ != MarstekMode::PASSIVE) {
    ESP_LOGCONFIG(TAG, "  Query ID: %d", this->query_id_);
  }
#endif
  LOG_UPDATE_INTERVAL(this);
  LOG_BINARY_SENSOR("  ", "Grid Connected", this->grid_connected_);
  LOG_SENSOR("  ", "Battery Level", this->battery_level_);
  LOG_SENSOR("  ", "On-Grid Power", this->ongrid_power_);
  LOG_SENSOR("  ", "Off-Grid Power", this->offgrid_power_);
  LOG_SENSOR("  ", "Battery Power", this->battery_power_);
  LOG_SENSOR("  ", "Battery Capacity", this->battery_capacity_);
}

}  // namespace esphome::marstek
