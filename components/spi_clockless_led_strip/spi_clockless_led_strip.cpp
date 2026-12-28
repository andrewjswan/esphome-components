#include "spi_clockless_led_strip.h"

#ifdef USE_ESP32

#include "esphome/core/log.h"
#include <cinttypes>

namespace esphome::spi_clockless_led_strip {

void SPIClocklessLedStripLightOutput::setup() {
  if (this->internal_accessor_.color_data == nullptr) {
    ESP_LOGE(TAG, "LED buffer allocation failed");
    this->mark_failed();
    return;
  }

  led_model_t model = LED_MODEL_WS2812;
  switch (this->led_model_) {
    case CHIPSET_WS2812:
      model = LED_MODEL_WS2812;
      break;
    case CHIPSET_SK6812:
      model = LED_MODEL_SK6812;
      break;
    case CHIPSET_WS2811:
      model = LED_MODEL_WS2811;
      break;
  }

  led_strip_config_t strip_config = {};
  strip_config.strip_gpio_num = this->pin_;
  strip_config.max_leds = this->num_leds_;
  strip_config.led_model = model;
  const bool is_rgbw = this->internal_accessor_.channel_colors.has_white();
  strip_config.color_component_format =
      is_rgbw ? LED_STRIP_COLOR_COMPONENT_FMT_RGBW : LED_STRIP_COLOR_COMPONENT_FMT_RGB;
  strip_config.flags.invert_out = false;

  led_strip_spi_config_t spi_config = {};
  spi_config.clk_src = SPI_CLK_SRC_DEFAULT;
  spi_config.spi_bus = (this->spi_host_ == SPI_HOST_2) ? SPI2_HOST : SPI3_HOST;
  spi_config.flags.with_dma = true;

  esp_err_t err = led_strip_new_spi_device(&strip_config, &spi_config, &this->led_strip_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "led_strip_new_spi_device failed: %s", esp_err_to_name(err));
    this->mark_failed();
    return;
  }

  this->accessor_ = &this->internal_accessor_;
}

void SPIClocklessLedStripLightOutput::write_state(light::LightState *state) {
  if (this->is_failed() || this->led_strip_ == nullptr) {
    return;
  }

  uint32_t now = micros();
  if (this->max_refresh_rate_ > 0 && (now - this->last_refresh_) < this->max_refresh_rate_) {
    this->schedule_show();
    return;
  }
  this->last_refresh_ = now;
  this->mark_shown_();

  const bool is_rgbw = this->internal_accessor_.channel_colors.has_white();
  const uint8_t stride = is_rgbw ? 4 : 3;
  const uint8_t *data = this->internal_accessor_.color_data;
  for (uint16_t i = 0; i < this->num_leds_; i++) {
    const uint8_t *px = data + (i * stride);
    if (is_rgbw) {
      led_strip_set_pixel_rgbw(this->led_strip_, i, px[0], px[1], px[2], px[3]);
    } else {
      led_strip_set_pixel(this->led_strip_, i, px[0], px[1], px[2]);
    }
  }

  esp_err_t err = led_strip_refresh(this->led_strip_);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "led_strip_refresh failed: %s", esp_err_to_name(err));
  }
}

void SPIClocklessLedStripLightOutput::dump_config() {
  ESP_LOGCONFIG(TAG, "SPI Clockless LED Strip version: %s", SPI_CLOCKLESS_VERSION);
  ESP_LOGCONFIG(TAG, "  Pin: GPIO%u", this->pin_);
  ESP_LOGCONFIG(TAG, "  SPI Host: %s", (this->spi_host_ == SPI_HOST_2) ? "SPI2 (HSPI)" : "SPI3 (VSPI)");
  ESP_LOGCONFIG(TAG, "  Num LEDs: %u", this->num_leds_);
  ESP_LOGCONFIG(TAG, "  Is RGBW: %s", YESNO(this->internal_accessor_.channel_colors.has_white()));
  if (this->max_refresh_rate_ > 0) {
    ESP_LOGCONFIG(TAG, "  Max Refresh Rate: %" PRIu32 " us", this->max_refresh_rate_);
  }
}

}  // namespace esphome::spi_clockless_led_strip

#endif  // USE_ESP32
