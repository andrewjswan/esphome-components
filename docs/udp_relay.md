## UDP Relay Component

[![esp32_arduino](https://img.shields.io/badge/ESP32-Arduino-darkcyan.svg)](https://esphome.io/)
[![esp32_esp_idf](https://img.shields.io/badge/ESP--IDF-blue.svg)](https://esphome.io/)

The `udp_relay` component forwards UDP datagrams (including subnet broadcasts) between a local device and a remote requester across routed or NAT-isolated subnets (VLANs).

It is designed for local devices whose network stack only responds to requests from their own subnet or sends replies via subnet broadcast (for example, Marstek Local Open API).

### How It Works

1. Binds a non-blocking UDP socket (`SO_REUSEADDR`, `SO_BROADCAST`) on the configured `port`.
2. When a packet arrives from a remote client (e.g., Home Assistant or a NAT gateway), the component saves the requester's IP and source port and forwards the payload to `device_ip:port`.
3. When the target device (`device_ip`) replies via unicast or subnet broadcast, the component relays the response back to the saved requester endpoint.

### Configuration

```yaml
external_components:
  - source: github://andrewjswan/esphome-components
    components: [udp_relay]

udp_relay:
  - port: 30000
    device_ip: 192.168.155.55
```

#### Configuration Variables

- **port** (*Optional*, int): UDP listening and forwarding port. Defaults to `30000`.
- **device_ip** (**Required**, IPv4 address): IP address of the target local device in the same subnet as the ESP node.
- **id** (*Optional*, ID): Manually specify the ID used for code generation.

### Multiple Instances

Multiple relay instances are supported (`MULTI_CONF`), provided each instance uses a unique `port`:

```yaml
udp_relay:
  - port: 30000
    device_ip: 192.168.155.55
  - port: 30001
    device_ip: 192.168.155.57
```
