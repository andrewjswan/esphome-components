#include "udp_relay.h"

#include "esphome/core/log.h"

#include <fcntl.h>
#include <cstring>

namespace esphome::udp_relay {

static const char *const TAG = "udp_relay";

void UDPRelay::setup() {
  this->device_addr_ = inet_addr(this->device_ip_.c_str());

  this->sock_ = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
  if (this->sock_ < 0) {
    ESP_LOGE(TAG, "Failed to create socket");
    this->mark_failed();
    return;
  }

  int opt = 1;
  setsockopt(this->sock_, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
  setsockopt(this->sock_, SOL_SOCKET, SO_BROADCAST, &opt, sizeof(opt));

  int flags = fcntl(this->sock_, F_GETFL, 0);
  fcntl(this->sock_, F_SETFL, flags | O_NONBLOCK);

  struct sockaddr_in bind_addr {};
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

  ESP_LOGI(TAG, "UDP relay started on port %u (target device: %s)",
           this->port_, this->device_ip_.c_str());
}

void UDPRelay::loop() {
  if (this->sock_ < 0) {
    return;
  }

  uint8_t buf[1024];
  struct sockaddr_in src_addr {};
  socklen_t addr_len = sizeof(src_addr);

  while (true) {
    addr_len = sizeof(src_addr);
    ssize_t len = recvfrom(this->sock_, buf, sizeof(buf), 0,
                           (struct sockaddr *) &src_addr, &addr_len);
    if (len <= 0) {
      break;
    }

    if (src_addr.sin_addr.s_addr == this->device_addr_) {
      // Reply from device -> return to last requester (NAT gateway or Host)
      if (!this->has_client_) {
        continue;
      }
      ESP_LOGD(TAG, "Relaying %d bytes from %s:%u to %s:%u",
               (int) len, this->device_ip_.c_str(), this->port_, 
               inet_ntoa(this->last_client_.sin_addr), ntohs(this->last_client_.sin_port));
      sendto(this->sock_, buf, len, 0,
             (struct sockaddr *) &this->last_client_, sizeof(this->last_client_));
    } else {
      // Request from Host / NAT gateway -> save return endpoint and forward to Device
      this->last_client_ = src_addr;
      this->has_client_ = true;

      struct sockaddr_in dst_addr {};
      dst_addr.sin_family = AF_INET;
      dst_addr.sin_addr.s_addr = this->device_addr_;
      dst_addr.sin_port = htons(this->port_);

      ESP_LOGD(TAG, "Relaying %d bytes from %s:%u to %s:%u",
               (int) len, inet_ntoa(src_addr.sin_addr), ntohs(src_addr.sin_port),
               this->device_ip_.c_str(), this->port_);
      sendto(this->sock_, buf, len, 0,
             (struct sockaddr *) &dst_addr, sizeof(dst_addr));
    }
  }
}

void UDPRelay::dump_config() {
  ESP_LOGCONFIG(TAG, "UDP Relay:");
  ESP_LOGCONFIG(TAG, "  Port: %u", this->port_);
  ESP_LOGCONFIG(TAG, "  Device IP: %s", this->device_ip_.c_str());
}

}  // namespace esphome::udp_relay
