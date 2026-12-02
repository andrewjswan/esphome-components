#pragma once

#include <sdkconfig.h>
#include <stdbool.h>
#include <stdint.h>

#if defined(CONFIG_IDF_TARGET_ESP32)

namespace esphome::nerdminer {

/**
 * Safe DPORT-guarded hardware SHA-256 double-hash loop for classic ESP32 revisions < 3.0.
 *
 * Uses official DPORT_REG_WRITE / DPORT_SEQUENCE_REG_READ macros with interrupt guards
 * to work around the ESP32 ECO 3.10 DPORT bus contention errata on rev 1.x silicon.
 *
 * Note: When returning true, the candidate nonce is (*nonce_swapped - 1).
 *
 * @param header_swapped Pre-byteswapped 80-byte block header (20 x uint32_t).
 * @param nonce_swapped  In/out big-endian nonce value.
 * @param max_iterations Maximum hashes to compute before returning to caller.
 * @param hashes_done    Output count of double-hashes completed in this call.
 * @param hash_out       Output buffer (32 bytes) receiving the little-endian final digest when true is returned.
 * @param mining_flag    Pointer to active flag; loop aborts if false.
 * @return true if a 16-bit early-reject candidate was found, false otherwise.
 */
bool sha256_classic_safe_mine(const uint32_t *header_swapped, uint32_t *nonce_swapped, uint32_t max_iterations,
                              uint32_t *hashes_done, uint8_t *hash_out, const volatile bool *mining_flag);

}  // namespace esphome::nerdminer

#endif  // CONFIG_IDF_TARGET_ESP32
