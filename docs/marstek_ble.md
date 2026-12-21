## Marstek BLE Component

The marstek_ble component enables local monitoring and control of Marstek energy storage devices (such as Venus E Mini and Venus E 3.0) over Bluetooth Low Energy (BLE) without relying on cloud servers or the UDP Open API.
It uses standard ESPHome `esp32_ble_tracker` and `ble_client` components, serializes connection attempts across multiple stations, and polls only the registers required by entities configured in your YAML.

### Prerequisites

1. Obtain the BLE MAC address of your Marstek station (for example, via `esp32_ble_tracker` scan logs or the Marstek mobile app).
2. Close the official Marstek mobile app before starting the ESPHome node, as the station supports only one active BLE client at a time.

### Connection Modes

- **on_demand** (default, read-only): Connects periodically (`update_interval >= 60s`, defaults to **5min**), reads configured sensors, and immediately disconnects so the station's BLE slot remains free for the mobile app.
- **persistent** (read and control): Keeps the BLE link active for low-latency updates (`update_interval >= 1s`, defaults to **5s**) and enables switch, number, and button entities.

### Configuration

#### On-Demand Mode (Read-Only)

```yaml
external_components:
  - source: github://andrewjswan/esphome-components
    components: [marstek_ble]

esp32_ble_tracker:

ble_client:
  - mac_address: "AA:BB:CC:DD:EE:01"
    id: ble_marstek_mini

marstek_ble:
  id: marstek_mini
  ble_client_id: ble_marstek_mini
  connection_mode: on_demand
  update_interval: 60s

binary_sensor:
  - platform: marstek_ble
    marstek_ble_id: marstek_mini
    wifi_connected:
      name: "Marstek Mini WiFi Connected"
    output_1_active:
      name: "Marstek Mini Output 1 Active"

sensor:
  - platform: marstek_ble
    marstek_ble_id: marstek_mini
    battery_soc:
      name: "Marstek Mini Battery SOC"
    battery_power:
      name: "Marstek Mini Battery Power"
    output_1_power:
      name: "Marstek Mini Output 1 Power"
    grid_power:
      name: "Marstek Mini Grid Power"
```

##### Configuration Variables

- **id** (Optional, [ID](https://esphome.io/guides/configuration-types/#id)): Manually specify the ID used for code generation.
- **ble_client_id** (**Required**, [ID](https://esphome.io/guides/configuration-types/#id)): ID of the `ble_client` connected to the Marstek device.
- **connection_mode** (Optional, string): Connection strategy (`on_demand` or `persistent`). Defaults to `on_demand`.
- **command_timeout** (Optional, [Time](https://esphome.io/guides/configuration-types/#time)): Timeout while waiting for a response frame from the device. Defaults to **2s**.
- **update_interval** (Optional, [Time](https://esphome.io/guides/configuration-types/#time)): Polling interval. Defaults to **5min*** (minimum 60s) in `on_demand mode` and **5s*** (minimum 1s) in `persistent` mode.


#### Persistent Mode & Multiple Instances

Multiple stations are supported (MULTI_CONF). Connection attempts are queued automatically across all `marstek_ble` instances to avoid `esp32_ble_tracker` collisions:

```yaml
ble_client:
  - mac_address: "AA:BB:CC:DD:EE:01"
    id: ble_marstek_mini
  - mac_address: "AA:BB:CC:DD:EE:02"
    id: ble_marstek_v3

marstek_ble:
  - id: marstek_mini
    ble_client_id: ble_marstek_mini
    connection_mode: on_demand
    update_interval: 60s

  - id: marstek_v3
    ble_client_id: ble_marstek_v3
    connection_mode: persistent
    update_interval: 5s

switch:
  - platform: marstek_ble
    marstek_ble_id: marstek_v3
    output_1:
      name: "Marstek V3 Output 1"
    eps_mode:
      name: "Marstek V3 EPS Mode"
    buzzer:
      name: "Marstek V3 Buzzer"

number:
  - platform: marstek_ble
    marstek_ble_id: marstek_v3
    max_power_limit:
      name: "Marstek V3 Max Power Limit"

button:
  - platform: marstek_ble
    marstek_ble_id: marstek_v3
    reboot:
      name: "Marstek V3 Reboot"
```

##### Binary Sensors

All binary sensors support standard options from [Binary Sensor](https://esphome.io/components/binary_sensor/) and accept `marstek_ble_id** (Optional, ID):

- **wifi_connected** (Optional): Reports ON when the station is connected to Wi-Fi.
- **mqtt_connected** (Optional): Reports ON when the station is connected to the cloud MQTT broker.
- **output_1_active** (Optional): Reports ON when AC Output 1 is enabled.
- **external_1_connected** (Optional): Reports ON when External Port 1 is connected.
- **smart_meter_connected** (Optional): Reports ON when a smart meter (CT) is detected.
- **adaptive_mode** (Optional): Reports ON when adaptive self-consumption mode is active.

##### Text Sensors

All text sensors support standard options from [Text Sensor](https://esphome.io/components/text_sensor/) and accept `marstek_ble_id** (Optional, ID):
- **battery_state** (Optional): Current battery state (charging, discharging, or inactive).
- **work_mode** (Optional): Station operating mode code.
- **device_type** (Optional): Device model identifier (fetched once at boot).
- **device_id** (Optional): Internal device ID (fetched once at boot).
- **serial_number** (Optional): Hardware serial number (fetched once at boot).
- **mac_address** (Optional): Station MAC address (fetched once at boot).
- **firmware_version** (Optional): Firmware version string (fetched once at boot).
- **hardware_version** (Optional): Hardware revision string (fetched once at boot).
- **wifi_ssid** (Optional): Connected Wi-Fi network SSID.
- **meter_ip** (Optional): Configured smart meter IP address (not_set if unconfigured).
- **network_info** (Optional): Network interface details.
- **local_api_status** (Optional): Local Open API status and port (enabled/<port> or disabled/<port>).

##### Control Entities (persistent Mode Only)

The `switch`, `number`, and `button` platforms require `connection_mode: persistent` on the referenced `marstek_ble` hub.

##### Switches

All switches support standard options from [Switch](https://esphome.io/components/switch/) and accept `marstek_ble_id** (Optional, ID):
- **output_1** (Optional): Enables or disables AC Output 1.
- **eps_mode** (Optional): Enables or disables Emergency Power Supply (EPS / UPS) mode.
- **buzzer** (Optional): Enables or disables the station buzzer.

##### Numbers

All numbers support standard options from [Number](https://esphome.io/components/number/) and accept `marstek_ble_id** (Optional, ID). Valid range is `100 W` to `2500 W** (step `50 W`):
- **max_power_limit** (Optional): Maximum output power limit (W).
- **ac_power_limit** (Optional): AC grid power limit (W).
- **total_power_limit** (Optional): Total system power limit (W).

##### Buttons

All buttons support standard options from [Button](https://esphome.io/components/button/) and accept `marstek_ble_id** (Optional, ID):
- **reboot** (Optional): Reboots the Marstek station.

##### Sensors

All sensors support standard options from [Sensor](https://esphome.io/components/sensor/) and accept `marstek_ble_id** (Optional, ID):

###### Battery & BMS Telemetry

- **battery_soc** (Optional): State of charge (%).
- **battery_soh** (Optional): State of health (%).
- **design_capacity** (Optional): Rated battery capacity (Wh).
- **battery_voltage** (Optional): Total battery pack voltage (V).
- **battery_current** (Optional): Battery pack current (A, positive while charging, negative while discharging).
- **battery_powe`r (Optional): Calculated battery power (W, battery_voltage * battery_current).
- **battery_temperature** (Optional): Main battery temperature (°C).
- **mosfet_temperature** (Optional): BMS MOSFET temperature (°C).
- **voltage_limit** (Optional): Charge voltage limit (V).
- **charge_current_limit** (Optional): Maximum allowed charge current (A).
- **discharge_current_limit** (Optional): Maximum allowed discharge current (A).
- **runtime_hours** (Optional): Total cumulative operating time (h).
- **error_code** (Optional): Active BMS error bitmask/code.
- **warning_code** (Optional): Active BMS warning bitmask/code.
- **temp_sensor_1` .. `temp_sensor_4** (Optional): Individual battery temperature probes 1–4 (°C).
- **cell_1_voltage` .. `cell_16_voltage** (Optional): Individual cell voltages 1–16 (V).

###### Power & Energy Counters

- **output_1_power** (Optional): Active power on AC Output 1 (W).
- **grid_power** (Optional): Active power on the AC grid port (W).
- **solar_power** (Optional): Active PV solar input power (W).
- **adaptive_power_out** (Optional): Target adaptive output power (W).
- **power_rating** (Optional): Station rated power (W).
- **temperature_low** (Optional): Minimum system temperature (°C).
- **temperature_high** (Optional): Maximum system temperature (°C).
- **daily_energy_charged** (Optional): Energy charged today (kWh).
- **daily_energy_discharged** (Optional): Energy discharged today (kWh).
- **monthly_energy_charged** (Optional): Energy charged this month (kWh).
- **monthly_energy_discharged** (Optional): Energy discharged this month (kWh).
- **total_energy_charged** (Optional): Lifetime total energy charged (kWh).
- **total_energy_discharged** (Optional): Lifetime total energy discharged (kWh).
