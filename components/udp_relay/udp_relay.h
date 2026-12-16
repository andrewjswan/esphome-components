#pragma once

#include "esphome/core/component.h"
#include <lwip/sockets.h>
#include <string>
#include <cstdint>

namespace esphome::udp_relay {

static const char *const UDP_RELAY_VERSION = "2026.12.1";
static const char *const TAG = "udp_relay";

class UDPRelay : public Component {
 public:
  void set_port(uint16_t port) { this->port_ = port; }
  void set_device_ip(const std::string &ip) { this->device_ip_ = ip; }

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::AFTER_WIFI; }

 protected:
  int sock_{-1};
  uint16_t port_{30000};
  std::string device_ip_;
  uint32_t device_addr_{0};
  struct sockaddr_in last_client_{};
  bool has_client_{false};
};

}  // namespace esphome::udp_relay
