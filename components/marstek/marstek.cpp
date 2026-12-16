#include "marstek.h"
#include "esphome/components/json/json_util.h"
#include "esphome/core/log.h"
#include <fcntl.h>
#include <lwip/sockets.h>

namespace esphome::marstek {

static const char *const TAG = "marstek";
static const char *const QUERY_PAYLOAD = R"({"id":1,"method":"ES.GetStatus","params":{"id":0}})";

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

  ESP_LOGI(TAG, "Marstek monitor started (%s:%u)", this->ip_address_.c_str(), this->port_);
}

void Marstek::update() {
  if (this->sock_ < 0) {
    return;
  }

  struct sockaddr_in dst_addr{};
  dst_addr.sin_family = AF_INET;
  dst_addr.sin_addr.s_addr = this->target_addr_;
  dst_addr.sin_port = htons(this->port_);

  ssize_t sent = sendto(this->sock_, QUERY_PAYLOAD, strlen(QUERY_PAYLOAD), 0,
                        (struct sockaddr *) &dst_addr, sizeof(dst_addr));
  if (sent < 0) {
    ESP_LOGW(TAG, "Failed to send ES.GetStatus query");
  }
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
    ssize_t len = recvfrom(this->sock_, buf, sizeof(buf) - 1, 0,
                           (struct sockaddr *) &src_addr, &addr_len);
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
    JsonObject res = root["result"];

    float soc = res["bat_soc"] | NAN;
    float ongrid = res["ongrid_power"] | 0.0f;
    float offgrid = res["offgrid_power"] | 0.0f;
    float bat_cap = res["bat_cap"] | NAN;
    // Derive battery power if not directly reported (positive = discharge, negative = charge)
    float bat_pwr = res["bat_power"].is<float>() ? res["bat_power"].as<float>() : (ongrid + offgrid);

    if (this->battery_level_ != nullptr && !std::isnan(soc)) {
      this->battery_level_->publish_state(soc);
    }
    if (this->ongrid_power_ != nullptr) {
      this->ongrid_power_->publish_state(ongrid);
    }
    if (this->offgrid_power_ != nullptr) {
      this->offgrid_power_->publish_state(offgrid);
    }
    if (this->battery_power_ != nullptr) {
      this->battery_power_->publish_state(bat_pwr);
    }
    if (this->battery_capacity_ != nullptr && !std::isnan(bat_cap)) {
      this->battery_capacity_->publish_state(bat_cap);
    }

    if (this->grid_connected_ != nullptr) {
      // Grid is present if drawing power from grid, or battery is full and not discharging
      bool grid_ok = (ongrid != 0.0f) || (!std::isnan(soc) && soc >= 99.0f && bat_pwr <= 0.0f);
      this->grid_connected_->publish_state(grid_ok);
    }

    return true;
  });
}

void Marstek::dump_config() {
  ESP_LOGCONFIG(TAG, "Marstek:");
  ESP_LOGCONFIG(TAG, "  IP Address: %s", this->ip_address_.c_str());
  ESP_LOGCONFIG(TAG, "  Port: %u", this->port_);
  LOG_UPDATE_INTERVAL(this);
  LOG_BINARY_SENSOR("  ", "Grid Connected", this->grid_connected_);
  LOG_SENSOR("  ", "Battery Level", this->battery_level_);
  LOG_SENSOR("  ", "On-Grid Power", this->ongrid_power_);
  LOG_SENSOR("  ", "Off-Grid Power", this->offgrid_power_);
  LOG_SENSOR("  ", "Battery Power", this->battery_power_);
  LOG_SENSOR("  ", "Battery Capacity", this->battery_capacity_);
}

}  // namespace esphome::marstek
