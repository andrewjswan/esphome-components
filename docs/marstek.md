## Marstek Component

The `marstek` component provides lightweight local monitoring for Marstek energy storage systems (such as Venus E / Venus E Mini) over UDP without relying on cloud services or Home Assistant.

It uses a single `ES.GetStatus` JSON-RPC query per update interval to minimize load on the station's network controller while capturing subnet broadcast replies.

## Prerequisites

1. Open the **Marstek** mobile app and go to your station settings.
2. Enable **Open API** and verify the UDP port (default `30000`).
3. Assign a static IP address to the Marstek device on your router.
4. Ensure the ESP node is in the same subnet (VLAN) as the Marstek device, or use the `udp_relay` component to bridge traffic across routed/NAT subnets.

## Configuration

```yaml
external_components:
  - source: github://andrewjswan/esphome-components
    components: [marstek]

marstek:
  ip_address: 192.168.5.33
  port: 30000
  mode: active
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

### Configuration Variables

- **id** (Optional, ID): Manually specify the ID used for code generation. Required when configuring multiple instances.
- **ip_address** (**Required**, IPv4 address): IP address of the Marstek device (or a `udp_relay` node).
- **port** (Optional, int): UDP port configured in Marstek Open API. Defaults to `30000`.
- **mode** (Optional, string): Operating mode for UDP status polling. Defaults to `active`.
  - `active`: Sends an `ES.GetStatus` query on every `update_interval` and processes only replies matching `query_id`.
  - `passive`: Listens exclusively to subnet broadcast replies triggered by other clients (such as Home Assistant) without ever sending UDP queries.
  - `hybrid`: Passively listens to subnet broadcast replies from other clients and automatically falls back to active polling if no valid replies arrive within `update_interval`.
- **query_id** (Optional, int): JSON-RPC request ID used in `active` and `hybrid` modes to identify own queries. Defaults to `555`.
- **update_interval** (Optional, Time): Interval between status queries (or timeout threshold in `hybrid` mode). Defaults to `60s`. Values below `30s` are not recommended to avoid overloading the device's Wi-Fi stack.

## Multiple Instances

Multiple Marstek devices are supported (`MULTI_CONF`), provided each device uses a unique Open API `port` (configured in the Marstek app) and sensors are linked via `marstek_id`:

```yaml
marstek:
  - id: marstek_mini
    ip_address: 192.168.5.33
    port: 30000
    mode: hybrid
    update_interval: 60s

  - id: marstek_v3
    ip_address: 192.168.5.34
    port: 30001
    mode: active
    update_interval: 60s

binary_sensor:
  - platform: marstek
    marstek_id: marstek_mini
    grid_connected:
      name: "Marstek Mini Grid Connected"

  - platform: marstek
    marstek_id: marstek_v3
    grid_connected:
      name: "Marstek V3 Grid Connected"

sensor:
  - platform: marstek
    marstek_id: marstek_mini
    battery_level:
      name: "Marstek Mini Battery Level"
    ongrid_power:
      name: "Marstek Mini On-Grid Power"

  - platform: marstek
    marstek_id: marstek_v3
    battery_level:
      name: "Marstek V3 Battery Level"
    ongrid_power:
      name: "Marstek V3 On-Grid Power"
```

### Binary Sensors

- **grid_connected** (Optional): Reports `ON` when AC grid power is present (station is drawing power from the grid, or battery is full and not discharging) and `OFF` when running on battery power. All options from [Binary Sensor](https://esphome.io/components/binary_sensor/).

### Sensors

- **battery_level** (Optional): Current state of charge (`%`). All options from [Sensor](https://esphome.io/components/sensor/).
- **ongrid_power** (Optional): Active power on the AC grid input (`W`). All options from [Sensor](https://esphome.io/components/sensor/).
- **offgrid_power** (Optional): Active power on the off-grid / UPS output (`W`). All options from [Sensor](https://esphome.io/components/sensor/).
- **battery_power** (Optional): Battery charge/discharge power (`W`, negative while charging, positive while discharging). All options from [Sensor](https://esphome.io/components/sensor/).
- **battery_capacity** (Optional): Remaining battery energy capacity (`Wh`). All options from [Sensor](https://esphome.io/components/sensor/).

## Deployment Scenarios

Because Marstek devices send Open API responses via subnet UDP broadcast and have a limited network buffer, choosing the right operating mode prevents packet collisions and reduces load on the station:

- **Home Assistant and Marstek in Different VLANs (with `udp_relay`):**
  Subnet broadcasts do not cross router/VLAN boundaries. Run the [UDP Relay](udp_relay.md) component on an ESP node in the same VLAN as the Marstek device, and point the [Marstek for Home Assistant](https://marstek.rhino-inquisitor.com/) integration to that ESP node's IP address. Any ESP node in the same VLAN can simultaneously monitor the battery with `mode: passive` or `mode: hybrid` without generating extra queries.
- **Multiple ESP Nodes in the Same VLAN (Primary / Secondary):**
  Configure only **one** ESP node (or Home Assistant) to actively poll the station (`mode: active`), while setting all other ESP displays or controllers in that subnet to `mode: passive` or `mode: hybrid`. Secondary nodes will receive the broadcast replies for free, and `hybrid` nodes will automatically take over polling if the primary poller goes offline.
- **Standalone ESP Node (No Home Assistant):**
  Use the default `mode: active` with `update_interval: 60s` (or longer) to poll the station directly and display metrics or trigger local automations independently.
- **Multiple Marstek Devices:**
  Assign a unique Open API `port` (e.g., `30000`, `30001`) to each battery in the Marstek app and configure multiple `marstek` entries linked to their respective sensors via `marstek_id`.
