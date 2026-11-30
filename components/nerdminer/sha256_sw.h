#pragma once

#include <stdbool.h>
#include <stdint.h>

namespace esphome::nerdminer {

struct Sha256SwBaked {
  uint32_t midstate[8];
  uint32_t tail[3];
  uint32_t w16;
  uint32_t w17;
  uint32_t w18_base;
  uint32_t w19_base;
  uint32_t r3_state[8];
  uint32_t r3_t1_base;
  uint32_t r3_t2;
};

/**
 * Precompute midstate (first 64 bytes) and round 0..2 state of the 80-byte block header.
 */
void sha256_sw_bake(Sha256SwBaked &baked, const uint8_t *block_header);

/**
 * Compute double SHA-256 for a single native little-endian nonce with early reject at round 60.
 *
 * @param baked    Precomputed job state from sha256_sw_bake().
 * @param nonce    Candidate nonce in native little-endian CPU order.
 * @param hash_out Output 32-byte little-endian digest (populated only when returning true).
 * @return true if upper 16 bits of the 256-bit hash are zero, false otherwise.
 */
bool sha256_sw_mine_nonce(const Sha256SwBaked &baked, uint32_t nonce, uint8_t *hash_out);

}  // namespace esphome::nerdminer
