## Marstek Component

The `marstek` component provides lightweight local monitoring for Marstek energy storage systems (such as Venus E / Venus E Mini) over UDP without relying on cloud services or Home Assistant.

It uses a single `ES.GetStatus` JSON-RPC query per update interval to minimize load on the station's network controller while capturing subnet broadcast replies.

### Prerequisites

1. Open the **Marstek** mobile app and go to your station settings.
2. Enable **Open API** and verify the UDP port (default `30000`).
3. Assign a static IP address to the Marstek device on your router.
4. Ensure the ESP node is in the same subnet (VLAN) as the Marstek device, or use the `udp_relay` component to bridge traffic across routed/NAT subnets.

### Configuration

```yaml
external_components:
  - source: github://andrewjswan/esphome-components
    components: [marstek]

marstek:
  ip_address: 192.168.155.55
  port: 30000
  update_interval: 60s

binary_sensor:
  - platform: marstek
    grid_connected:
      name: "Marstek Grid Connected"

sensor:
  - platform: marstek
    battery_level:
      name: "Marstek Battery Level"
    ongrid_power:
      name: "Marstek On-Grid Power"
    offgrid_power:
      name: "Marstek Off-Grid Power"
    battery_power:
      name: "Marstek Battery Power"
    battery_capacity:
      name: "Marstek Battery Capacity"
```

#### Configuration Variables

- **ip_address** (**Required**, IPv4 address): IP address of the Marstek device (or a `udp_relay` node).
- **port** (*Optional*, int): UDP port configured in Marstek Open API. Defaults to `30000`.
- **update_interval** (*Optional*, Time): Interval between status queries. Defaults to `60s`. Values below `30s` are not recommended to avoid overloading the device's Wi-Fi stack.
- **id** (*Optional*, ID): Manually specify the ID used for code generation.

### Binary Sensors

- **grid_connected** (*Optional*): Reports `ON` when AC grid power is present (station is drawing power from the grid, or battery is full and not discharging) and `OFF` when running on battery power. All options from [Binary Sensor](https://esphome.io/components/binary_sensor/).

### Sensors

- **battery_level** (*Optional*): Current state of charge (`%`). All options from [Sensor](https://esphome.io/components/sensor/).
- **ongrid_power** (*Optional*): Active power on the AC grid input (`W`). All options from [Sensor](https://esphome.io/components/sensor/).
- **offgrid_power** (*Optional*): Active power on the off-grid / UPS output (`W`). All options from [Sensor](https://esphome.io/components/sensor/).
- **battery_power** (*Optional*): Battery charge/discharge power (`W`, negative while charging, positive while discharging). All options from [Sensor](https://esphome.io/components/sensor/).
- **battery_capacity** (*Optional*): Remaining battery energy capacity (`Wh`). All options from [Sensor](https://esphome.io/components/sensor/).
