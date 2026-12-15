#pragma once

#include <atomic>
#include <functional>
#include <mutex>
#include <optional>
#include <type_traits>
#include <utility>

#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/log.h"

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

namespace esphome::shadow {

static const char *const SHADOW_VERSION = "2026.12.5";
static const char *const TAG = "shadow";

class ShadowBase : public Component
#ifdef USE_OTA_STATE_LISTENER
    ,
                   public ota::OTAGlobalStateListener
#endif
{
 public:
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }

  void setup() override;
  void start();
  void stop();
  void dump_config() override;

  void set_shadow_interval(uint32_t shadow_interval) { this->shadow_interval_ = shadow_interval; }
  void set_startup_delay(uint32_t startup_delay) { this->startup_delay_ = startup_delay; }
  void set_shadow_priority(uint8_t shadow_priority) { this->shadow_priority_ = shadow_priority; }
  void set_stack_size(uint32_t stack_size) { this->stack_size_ = stack_size; }

#ifdef USE_OTA_STATE_LISTENER
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) override;
#endif

 protected:
  virtual void execute_work(const std::atomic<bool> &stop_requested) = 0;

  TaskHandle_t shadow_handle_{nullptr};
  uint32_t shadow_interval_{60};
  uint32_t startup_delay_{0};
  uint32_t stack_size_{8192};
  uint8_t shadow_priority_{1};
  std::atomic<bool> stop_requested_{false};

  static void shadow_function(void *params);
};

// Specialization for void return type (with or without 'then' trigger)
template<typename T = void> class Shadow final : public ShadowBase {
 public:
  using WorkFn = std::function<void(const std::atomic<bool> &)>;

  void set_work_lambda(WorkFn &&fn) { this->work_lambda_ = std::move(fn); }
  void set_work_lambda(std::function<void()> &&fn) {
    this->work_lambda_ = [f = std::move(fn)](const std::atomic<bool> & /*stop_requested*/) { f(); };
  }

  Trigger<> *get_then_trigger() {
    this->has_then_ = true;
    return &this->then_trigger_;
  }

  void loop() override {
    if (!this->has_then_ || !this->has_result_.exchange(false, std::memory_order_acquire)) {
      this->disable_loop();
      return;
    }

    this->disable_loop();
    if (!this->stop_requested_.load(std::memory_order_acquire)) {
      this->then_trigger_.trigger();
    }
  }

 protected:
  void execute_work(const std::atomic<bool> &stop_requested) override {
    if (this->work_lambda_) {
      this->work_lambda_(stop_requested);
    }

    if (this->has_then_ && !stop_requested.load(std::memory_order_acquire)) {
      this->has_result_.store(true, std::memory_order_release);
      this->enable_loop_soon_any_context();
    }
  }

  WorkFn work_lambda_{nullptr};
  Trigger<> then_trigger_;
  bool has_then_{false};
  std::atomic<bool> has_result_{false};
};

// Specialization for typed return value std::optional<T> passed to 'then' trigger
template<typename T>
  requires(!std::is_void_v<T>)
class Shadow<T> final : public ShadowBase {
 public:
  using WorkFn = std::function<std::optional<T>(const std::atomic<bool> &)>;

  void set_work_lambda(WorkFn &&fn) { this->work_lambda_ = std::move(fn); }
  void set_work_lambda(std::function<std::optional<T>()> &&fn) {
    this->work_lambda_ = [f = std::move(fn)](const std::atomic<bool> & /*stop_requested*/) { return f(); };
  }

  Trigger<T> *get_then_trigger() { return &this->then_trigger_; }

  void loop() override {
    if (!this->has_result_.load(std::memory_order_acquire)) {
      this->disable_loop();
      return;
    }

    std::optional<T> value;
    {
      std::lock_guard<std::mutex> lock(this->result_mutex_);
      value = std::move(this->pending_result_);
      this->pending_result_.reset();
      this->has_result_.store(false, std::memory_order_release);
    }

    this->disable_loop();
    if (value.has_value() && !this->stop_requested_.load(std::memory_order_acquire)) {
      this->then_trigger_.trigger(*value);
    }
  }

 protected:
  void execute_work(const std::atomic<bool> &stop_requested) override {
    if (!this->work_lambda_) {
      return;
    }

    std::optional<T> res = this->work_lambda_(stop_requested);
    if (res.has_value() && !stop_requested.load(std::memory_order_acquire)) {
      {
        std::lock_guard<std::mutex> lock(this->result_mutex_);
        this->pending_result_ = std::move(res);
        this->has_result_.store(true, std::memory_order_release);
      }
      this->enable_loop_soon_any_context();
    }
  }

  WorkFn work_lambda_{nullptr};
  Trigger<T> then_trigger_;
  std::mutex result_mutex_;
  std::optional<T> pending_result_;
  std::atomic<bool> has_result_{false};
};

}  // namespace esphome::shadow
