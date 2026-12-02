#pragma once

#include <sdkconfig.h>
#include <stdbool.h>
#include <stdint.h>

#if defined(CONFIG_IDF_TARGET_ESP32)

namespace esphome::nerdminer {

/**
 * Initialize hardware SHA peripheral clock and clear reset state.
 */
void sha256_pipelined_init();

/**
 * Run power-on self-test across cycle-counted pipelined profiles (v2 -> v2_margin -> v2_wide -> polled)
 * and select the fastest loop passing the 262,144-nonce known-answer test.
 */
void sha256_pipelined_select_loop();

/**
 * Feed software verification result of a hardware candidate into runtime health monitor.
 * Automatically steps down to wider timing margins if DPORT bus contention causes mismatches.
 */
void sha256_pipelined_health(bool confirmed);

/**
 * Run pipelined Xtensa SHA-256 double-hash loop on classic ESP32 (rev 3+).
 *
 * Uses cycle-counted non-polling assembly schedules (or polled fallback) to check
 * 16-bit early-reject candidates without reading SHA_256_BUSY_REG on the hot path.
 *
 * Note: When returning true, the candidate nonce is (*nonce_swapped - 1) and must be
 * verified in software to obtain the full 32-byte digest.
 *
 * @param header_swapped Pre-byteswapped 80-byte block header (20 x uint32_t).
 * @param nonce_swapped  In/out big-endian nonce value.
 * @param max_iterations Maximum hashes to compute before returning to caller.
 * @param hashes_done    Output count of double-hashes completed in this call.
 * @param mining_flag    Pointer to active flag; loop aborts if false.
 * @return true if a 16-bit early-reject candidate was found, false otherwise.
 */
bool sha256_pipelined_mine(const uint32_t *header_swapped, uint32_t *nonce_swapped, uint32_t max_iterations,
                           uint32_t *hashes_done, const volatile bool *mining_flag);

}  // namespace esphome::nerdminer

#endif  // CONFIG_IDF_TARGET_ESP32
