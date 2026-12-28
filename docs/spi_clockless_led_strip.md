## SPI Clockless LED Strip Component

The `spi_clockless_led_strip` light platform allows you to drive clockless addressable LED strips (such as WS2812, WS2812B, SK6812, WS2811) on ESP32 microcontrollers using the **SPI peripheral with DMA** via the official `espressif/led_strip` driver.

### Why SPI DMA instead of RMT?

On classic ESP32 boards (which lack DMA support in the RMT peripheral), driving long LED strips or large matrices (e.g., 500–900+ LEDs) via RMT can cause visible flickering under heavy CPU, Wi-Fi, BLE, or I2S audio (`i2s_audio` / `music_leds`) workloads due to interrupt latency. Offloading bitstream generation to an SPI host with DMA eliminates CPU interrupt jitter and keeps I2S peripherals completely free for audio input.

### Hardware Notes

* **Single Data Pin:** Only the `MOSI` line is used (configured via `pin`). Physical `CLK` and `MISO` pins are not required and remain unused.
* **Dedicated SPI Host:** The driver does not use a `CS` (Chip Select) pin, so the selected SPI bus (`SPI2` or `SPI3`) cannot be shared with other SPI devices (such as displays or SD cards).
* **Logic Level Shifting:** Most 5 V LED strips require a fast 3.3 V to 5 V logic level shifter (such as `74AHCT125` or `74HCT245`) and a 33–330 Ω series resistor on the data line for reliable operation.

### Configuration

```yaml
external_components:
  - source:
      type: github://andrewjswan/esphome-components
    components: [spi_clockless_led_strip]

light:
  - platform: spi_clockless_led_strip
    id: led_matrix_light
    name: "LED Matrix"
    pin: GPIO13
    num_leds: 900
    chipset: WS2812
    rgb_order: GRB
    spi_host: SPI3
    max_refresh_rate: 30ms
```

#### Configuration Variables

* **pin** (**Required**, [Pin](https://esphome.io/guides/configuration-types/#pin)): The GPIO pin connected to the data line (`DIN`) of the LED strip.
* **num_leds** (**Required**, int): The number of LEDs in the strip.
* **chipset** (*Optional*, string): The LED chipset model. One of `WS2812`, `SK6812`, or `WS2811`. Defaults to `WS2812`.
* **rgb_order** (*Optional*, string): The color channel order (`RGB`, `RBG`, `GRB`, `GBR`, `BRG`, `BGR`). Defaults to `GRB`.
* **is_rgbw** (*Optional*, boolean): Enable 4-channel RGBW mode (e.g., for SK6812 RGBW strips). Defaults to `false`.
* **spi_host** (*Optional*, string): The hardware SPI controller to use. One of `SPI2` (`HSPI`) or `SPI3` (`VSPI`). Defaults to `SPI3`.
* **max_refresh_rate** (*Optional*, [Time](https://esphome.io/guides/configuration-types/#time)): Minimum interval between frame updates (e.g., `30ms` for 900 LEDs).
* All other options from [Addressable Light](https://esphome.io/components/light/).
