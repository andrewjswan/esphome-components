#pragma once

#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/version.h"

#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace esphome::nerdminer {

static const char *const TAG = "nerdminer";
static const char *const NERDMINER_CLIENT = "NerdMinerV2";
static const char *const NERDMINER_VERSION = ESPHOME_VERSION "-2.0.5";

class NerdMiner final : public Component
#ifdef USE_OTA_STATE_LISTENER
    ,
                        public ota::OTAGlobalStateListener
#endif
{
 public:
  void setup() override;
  void start();
  void stop();

  void dump_config() override;

  bool getMinerState();
  uint32_t getTotalHashes();
  uint32_t getBlockTemplates();
  double getBestDiff();
  uint32_t get32BitShares();
  uint64_t getHores();
  uint32_t getValidBlocks();
  double getHashrate();
  uint32_t getKHashes();

#ifdef USE_OTA_STATE_LISTENER
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error, ota::OTAComponent *comp) override;
#endif

 protected:
  TaskHandle_t stratum_handle_{nullptr};
  TaskHandle_t monitor_handle_{nullptr};
  TaskHandle_t miner_hw_handle_{nullptr};
  TaskHandle_t miner_sw_handle_{nullptr};

};  // NerdMiner

}  // namespace esphome::nerdminer
