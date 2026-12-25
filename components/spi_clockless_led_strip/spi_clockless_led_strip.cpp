#include "spi_clockless_led_strip.h"

#ifdef USE_ESP_IDF

#include "esphome/core/log.h"

namespace esphome::spi_clockless_led_strip {

void SPIClocklessLedStripLightOutput::setup() {
  ESP_LOGCONFIG(TAG, "Setting up SPI Clockless LED Strip...");

  size_t buffer_size = this->get_buffer_size_();
  RAMAllocator<uint8_t> allocator(RAMAllocator<uint8_t>::ALLOC_INTERNAL);
  this->buf_ = allocator.allocate(buffer_size);
  if (this->buf_ == nullptr) {
    ESP_LOGE(TAG, "Failed to allocate LED buffer (%zu bytes)", buffer_size);
    this->mark_failed();
    return;
  }
  memset(this->buf_, 0, buffer_size);

  this->effect_data_ = allocator.allocate(this->num_leds_);
  if (this->effect_data_ == nullptr) {
    ESP_LOGE(TAG, "Failed to allocate effect buffer (%u bytes)", this->num_leds_);
    this->mark_failed();
    return;
  }
  memset(this->effect_data_, 0, this->num_leds_);

  led_model_t model = LED_MODEL_WS2812;
  switch (this->led_model_) {
    case LED_MODEL_WS2812:
      model = LED_MODEL_WS2812;
      break;
    case LED_MODEL_SK6812:
      model = LED_MODEL_SK6812;
      break;
    case LED_MODEL_WS2811:
      model = LED_MODEL_WS2811;
      break;
  }

  led_strip_config_t strip_config = {};
  strip_config.strip_gpio_num = this->pin_;
  strip_config.max_leds = this->num_leds_;
  strip_config.led_model = model;
  strip_config.color_component_format =
      this->is_rgbw_ ? LED_STRIP_COLOR_COMPONENT_FMT_RGBW : LED_STRIP_COLOR_COMPONENT_FMT_RGB;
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
}

void SPIClocklessLedStripLightOutput::write_state(light::LightState *state) {
  if (this->is_failed() || this->led_strip_ == nullptr) {
    return;
  }

  uint32_t now = micros();
  if (this->max_refresh_rate_.has_value() && (now - this->last_refresh_) < *this->max_refresh_rate_) {
    this->schedule_show();
    return;
  }
  this->last_refresh_ = now;
  this->mark_shown();

  const uint8_t stride = this->is_rgbw_ ? 4 : 3;
  for (uint16_t i = 0; i < this->num_leds_; i++) {
    const uint8_t *pixel = this->buf_ + (i * stride);
    if (this->is_rgbw_) {
      led_strip_set_pixel_rgbw(this->led_strip_, i, pixel[0], pixel[1], pixel[2], pixel[3]);
    } else {
      led_strip_set_pixel(this->led_strip_, i, pixel[0], pixel[1], pixel[2]);
    }
  }

  esp_err_t err = led_strip_refresh(this->led_strip_);
  if (err != ESP_OK) {
    ESP_LOGW(TAG, "led_strip_refresh failed: %s", esp_err_to_name(err));
  }
}

light::ESPColorView SPIClocklessLedStripLightOutput::get_view_internal(int32_t index) const {
  size_t pos = index * (this->is_rgbw_ ? 4 : 3);
  uint8_t *base = this->buf_ + pos;
  uint8_t *white = this->is_rgbw_ ? (base + 3) : nullptr;

  switch (this->rgb_order_) {
    case ORDER_RGB:
      return light::ESPColorView(base + 0, base + 1, base + 2, white, this->effect_data_ + index, &this->correction_);
    case ORDER_RBG:
      return light::ESPColorView(base + 0, base + 2, base + 1, white, this->effect_data_ + index, &this->correction_);
    case ORDER_GRB:
      return light::ESPColorView(base + 1, base + 0, base + 2, white, this->effect_data_ + index, &this->correction_);
    case ORDER_GBR:
      return light::ESPColorView(base + 2, base + 0, base + 1, white, this->effect_data_ + index, &this->correction_);
    case ORDER_BRG:
      return light::ESPColorView(base + 1, base + 2, base + 0, white, this->effect_data_ + index, &this->correction_);
    case ORDER_BGR:
      return light::ESPColorView(base + 2, base + 1, base + 0, white, this->effect_data_ + index, &this->correction_);
    default:
      return light::ESPColorView(base + 1, base + 0, base + 2, white, this->effect_data_ + index, &this->correction_);
  }
}

void SPIClocklessLedStripLightOutput::dump_config() {
  ESP_LOGCONFIG(TAG, "SPI Clockless LED Strip version: %s", SPI_CLOCKLESS_VERSION);
  ESP_LOGCONFIG(TAG, "  Pin: GPIO%u", this->pin_);
  ESP_LOGCONFIG(TAG, "  SPI Host: %s", (this->spi_host_ == SPI_HOST_2) ? "SPI2 (HSPI)" : "SPI3 (VSPI)");
  ESP_LOGCONFIG(TAG, "  Num LEDs: %u", this->num_leds_);
  ESP_LOGCONFIG(TAG, "  Is RGBW: %s", YESNO(this->is_rgbw_));
  if (this->max_refresh_rate_.has_value()) {
    ESP_LOGCONFIG(TAG, "  Max Refresh Rate: %u us", *this->max_refresh_rate_);
  }
}

}  // namespace esphome::spi_clockless_led_strip

#endif  // USE_ESP_IDF
