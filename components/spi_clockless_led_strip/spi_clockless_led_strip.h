#pragma once

#ifdef USE_ESP32

#include "esphome/components/light/addressable_light.h"
#include "esphome/core/component.h"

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

class SPIClocklessLedStripLightOutput final : public light::AddressableLight {
 public:
  void setup() override;
  void dump_config() override;
  void write_state(light::LightState *state) override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  int32_t size() const override { return this->num_leds_; }

  void clear_effect_data() override { this->internal_accessor_.clear_effect_data(this->num_leds_); }
  light::LightTraits get_traits() override { return this->internal_accessor_.channel_colors.traits(); }

  void set_channel_colors(light::ChannelColors channel_colors) {
    this->internal_accessor_.channel_colors = channel_colors;
  }
  void set_buffer(uint8_t *led_data) { this->internal_accessor_.set_buffer(led_data, this->num_leds_); }
  void set_led_model(StripChipset model) { this->led_model_ = model; }
  void set_max_refresh_rate(uint32_t interval_us) { this->max_refresh_rate_ = interval_us; }
  void set_num_leds(uint16_t num_leds) { this->num_leds_ = num_leds; }
  void set_pin(uint8_t pin) { this->pin_ = pin; }
  void set_spi_host(SPIHost spi_host) { this->spi_host_ = spi_host; }

 protected:
  light::CorrectedBufferColorAccessor internal_accessor_{nullptr, nullptr, {0, 1, 2}, &this->correction_};
  led_strip_handle_t led_strip_{nullptr};
  uint16_t num_leds_{0};
  uint8_t pin_{0};
  StripChipset led_model_{CHIPSET_WS2812};
  SPIHost spi_host_{SPI_HOST_3};
  uint32_t last_refresh_{0};
  uint32_t max_refresh_rate_{0};
};

}  // namespace esphome::spi_clockless_led_strip

#endif  // USE_ESP32
