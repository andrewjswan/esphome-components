#pragma once

#include <sdkconfig.h>
#include <stdbool.h>
#include <stdint.h>

#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)

namespace esphome::nerdminer {

/**
 * Run power-on known-answer self-test for the Xtensa IRAM SW SHA-256d prefilter.
 * Returns true if the assembly prefilter matches the C reference implementation.
 */
bool sha256_prefilter_init();

/**
 * Prepare 16-word bake buffer in the exact layout expected by nerd_sha256d_prefilter.
 */
void sha256_prefilter_bake(const uint32_t *midstate, const uint8_t *tail16, uint32_t *bake16);

extern "C" bool nerd_sha256d_prefilter(const uint32_t *midstate, const uint8_t *tail16, const uint32_t *bake16);

}  // namespace esphome::nerdminer

#endif  // CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S3
