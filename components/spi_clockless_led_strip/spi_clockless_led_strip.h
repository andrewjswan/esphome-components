#pragma once

#ifdef USE_ESP32

#include "esphome/components/light/addressable_light.h"
#include "esphome/components/light/channel_colors.h"
#include "esphome/core/component.h"

#include <driver/spi_master.h>
#include <led_strip.h>

namespace esphome::spi_clockless_led_strip {

static const char *const SPI_CLOCKLESS_VERSION = "2026.12.1";
static const char *const TAG = "spi_clockless_led_strip";

enum StripChipset : uint8_t {
  CHIPSET_WS2812,
  CHIPSET_SK6812,
  CHIPSET_WS2811,
};

enum SPIHost : uint8_t {
  SPI_HOST_2,
  SPI_HOST_3,
};

class SPIClocklessLedStripLightOutput final : public light::BufferedAddressableLight {
 public:
  SPIClocklessLedStripLightOutput(uint16_t num_leds, light::ChannelColors channel_colors)
      : BufferedAddressableLight(channel_colors, num_leds) {}
  void setup() override;
  void write_state(light::LightState *state) override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  void dump_config() override;
  void set_buffer(uint8_t *led_data) { this->internal_accessor_.set_buffer(led_data, this->num_leds_); }

  light::LightTraits get_traits() override {
    auto traits = light::LightTraits();
    if (this->is_rgbw_) {
      traits.set_supported_color_modes({light::ColorMode::RGB_WHITE, light::ColorMode::WHITE});
    } else {
      traits.set_supported_color_modes({light::ColorMode::RGB});
    }
    return traits;
  }

  void set_pin(uint8_t pin) { this->pin_ = pin; }
  void set_led_model(StripChipset model) { this->led_model_ = model; }
  void set_is_rgbw(bool is_rgbw) { this->is_rgbw_ = is_rgbw; }
  void set_spi_host(SPIHost spi_host) { this->spi_host_ = spi_host; }
  void set_max_refresh_rate(uint32_t interval_us) { this->max_refresh_rate_ = interval_us; }

 protected:
  led_strip_handle_t led_strip_{nullptr};
  uint8_t pin_{0};
  StripChipset led_model_{CHIPSET_WS2812};
  bool is_rgbw_{false};
  SPIHost spi_host_{SPI_HOST_3};
  uint32_t last_refresh_{0};
  uint32_t max_refresh_rate_{0};
};

}  // namespace esphome::spi_clockless_led_strip

#endif  // USE_ESP32
