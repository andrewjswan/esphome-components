#pragma once

#ifdef USE_ESP_IDF

#include "esphome/components/light/addressable_light.h"
#include "esphome/components/light/light_output.h"
#include "esphome/core/color.h"
#include "esphome/core/component.h"
#include "esphome/core/helpers.h"

#include <driver/spi_master.h>
#include <led_strip.h>

namespace esphome::spi_clockless_led_strip {

static const char *const SPI_CLOCKLESS_VERSION = "2026.12.1";
static const char *const TAG = "spi_clockless_led_strip";

enum RGBOrder : uint8_t {
  ORDER_RGB,
  ORDER_RBG,
  ORDER_GRB,
  ORDER_GBR,
  ORDER_BRG,
  ORDER_BGR,
};

enum LEDModel : uint8_t {
  LED_MODEL_WS2812,
  LED_MODEL_SK6812,
  LED_MODEL_WS2811,
};

enum SPIHost : uint8_t {
  SPI_HOST_2,
  SPI_HOST_3,
};

class SPIClocklessLedStripLightOutput : public light::AddressableLight {
 public:
  void setup() override;
  void write_state(light::LightState *state) override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  void dump_config() override;

  int32_t size() const override { return this->num_leds_; }
  void clear_effect_data() override {
    for (int i = 0; i < this->num_leds_; i++) {
      this->effect_data_[i] = 0;
    }
  }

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
  void set_num_leds(uint16_t num_leds) { this->num_leds_ = num_leds; }
  void set_rgb_order(RGBOrder rgb_order) { this->rgb_order_ = rgb_order; }
  void set_led_model(LEDModel model) { this->led_model_ = model; }
  void set_is_rgbw(bool is_rgbw) { this->is_rgbw_ = is_rgbw; }
  void set_spi_host(SPIHost spi_host) { this->spi_host_ = spi_host; }
  void set_max_refresh_rate(uint32_t interval_us) { this->max_refresh_rate_ = interval_us; }

 protected:
  light::ESPColorView get_view_internal(int32_t index) const override;

  size_t get_buffer_size_() const { return this->num_leds_ * (this->is_rgbw_ ? 4 : 3); }

  uint8_t *buf_{nullptr};
  uint8_t *effect_data_{nullptr};
  led_strip_handle_t led_strip_{nullptr};

  uint8_t pin_{0};
  uint16_t num_leds_{0};
  RGBOrder rgb_order_{ORDER_GRB};
  LEDModel led_model_{LED_MODEL_WS2812};
  bool is_rgbw_{false};
  SPIHost spi_host_{SPI_HOST_3};

  uint32_t last_refresh_{0};
  optional<uint32_t> max_refresh_rate_{};
};

}  // namespace esphome::spi_clockless_led_strip

#endif  // USE_ESP_IDF
