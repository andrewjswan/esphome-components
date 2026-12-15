#include "shadow.h"

namespace esphome::shadow {

void ShadowBase::setup() {
  ESP_LOGCONFIG(TAG, "Setting up shadow...");
  this->disable_loop();

#ifdef USE_OTA_STATE_LISTENER
  ota::get_global_ota_callback()->add_global_state_listener(this);
#endif

  this->start();
}

#ifdef USE_OTA_STATE_LISTENER
void ShadowBase::on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) {
  if (state == ota::OTA_STARTED) {
    this->stop();
  }
}
#endif

void ShadowBase::start() {
  if (this->shadow_handle_ != nullptr) {
    return;
  }

  this->stop_requested_.store(false, std::memory_order_release);

  BaseType_t res = xTaskCreatePinnedToCore(ShadowBase::shadow_function,
                                           TAG,
                                           this->stack_size_,
                                           static_cast<void *>(this),
                                           this->shadow_priority_,
                                           &this->shadow_handle_,
                                           tskNO_AFFINITY);

  if (res != pdPASS) {
    this->shadow_handle_ = nullptr;
    ESP_LOGE(TAG, "Failed to create shadow task");
    this->mark_failed();
    return;
  }

  ESP_LOGCONFIG(TAG, "Shadow task started");
}

void ShadowBase::shadow_function(void *params) {
  auto *this_task = static_cast<ShadowBase *>(params);

  if (this_task->startup_delay_ > 0) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(this_task->startup_delay_ * 1000));
  }

  while (!this_task->stop_requested_.load(std::memory_order_acquire)) {
    this_task->execute_work(this_task->stop_requested_);

    if (this_task->stop_requested_.load(std::memory_order_acquire)) {
      break;
    }

    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(this_task->shadow_interval_ * 1000));
  }

  this_task->shadow_handle_ = nullptr;
  ESP_LOGD(TAG, "Shadow task exited cleanly");
  vTaskDelete(nullptr);
}

void ShadowBase::stop() {
  this->stop_requested_.store(true, std::memory_order_release);
  this->disable_loop();

  if (this->shadow_handle_ != nullptr) {
    xTaskNotifyGive(this->shadow_handle_);
  }

  ESP_LOGCONFIG(TAG, "Stopping shadow task...");
}

void ShadowBase::dump_config() {
  ESP_LOGCONFIG(TAG, "Shadow version: %s", SHADOW_VERSION);
  ESP_LOGCONFIG(TAG, "  Startup delay: %us", this->startup_delay_);
  ESP_LOGCONFIG(TAG, "       Interval: %us", this->shadow_interval_);
  ESP_LOGCONFIG(TAG, "       Priority: %u", this->shadow_priority_);
  ESP_LOGCONFIG(TAG, "     Stack size: %u", this->stack_size_);
}

}  // namespace esphome::shadow
