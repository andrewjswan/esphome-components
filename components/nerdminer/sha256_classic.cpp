#include "sha256_classic.h"

#if defined(CONFIG_IDF_TARGET_ESP32)

#include <esp_attr.h>
#include <soc/dport_access.h>
#include <soc/dport_reg.h>
#include <soc/hwcrypto_reg.h>

namespace esphome::nerdminer {

bool IRAM_ATTR sha256_classic_safe_mine(const uint32_t *header_swapped, uint32_t *nonce_swapped,
                                        uint32_t max_iterations, uint32_t *hashes_done, uint8_t *hash_out,
                                        const volatile bool *mining_flag) {
  uint32_t n_swapped = *nonce_swapped;
  uint32_t count = 0;

  while (count < max_iterations && *mining_flag) {
    for (int i = 0; i < 16; ++i) {
      DPORT_REG_WRITE(SHA_TEXT_BASE + i * 4, *(header_swapped + i));
    }
    DPORT_REG_WRITE(SHA_256_START_REG, 1);
    while (DPORT_REG_READ(SHA_256_BUSY_REG) != 0) {
    }

    DPORT_REG_WRITE(SHA_TEXT_BASE + 0 * 4, *(header_swapped + 16));
    DPORT_REG_WRITE(SHA_TEXT_BASE + 1 * 4, *(header_swapped + 17));
    DPORT_REG_WRITE(SHA_TEXT_BASE + 2 * 4, *(header_swapped + 18));
    DPORT_REG_WRITE(SHA_TEXT_BASE + 3 * 4, n_swapped);
    DPORT_REG_WRITE(SHA_TEXT_BASE + 4 * 4, 0x80000000U);
    for (int i = 5; i < 15; ++i) {
      DPORT_REG_WRITE(SHA_TEXT_BASE + i * 4, 0U);
    }
    DPORT_REG_WRITE(SHA_TEXT_BASE + 15 * 4, 0x00000280U);

    DPORT_REG_WRITE(SHA_256_CONTINUE_REG, 1);
    while (DPORT_REG_READ(SHA_256_BUSY_REG) != 0) {
    }

    DPORT_REG_WRITE(SHA_256_LOAD_REG, 1);
    while (DPORT_REG_READ(SHA_256_BUSY_REG) != 0) {
    }

    DPORT_REG_WRITE(SHA_TEXT_BASE + 8 * 4, 0x80000000U);
    for (int i = 9; i < 15; ++i) {
      DPORT_REG_WRITE(SHA_TEXT_BASE + i * 4, 0U);
    }
    DPORT_REG_WRITE(SHA_TEXT_BASE + 15 * 4, 0x00000100U);

    DPORT_REG_WRITE(SHA_256_START_REG, 1);
    while (DPORT_REG_READ(SHA_256_BUSY_REG) != 0) {
    }

    DPORT_REG_WRITE(SHA_256_LOAD_REG, 1);
    while (DPORT_REG_READ(SHA_256_BUSY_REG) != 0) {
    }

    n_swapped++;
    count++;

    DPORT_INTERRUPT_DISABLE();
    uint32_t fin = DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 7 * 4);
    if ((fin & 0xFFFFU) == 0U) {
      auto *out_words = reinterpret_cast<uint32_t *>(hash_out);
      *(out_words + 7) = __builtin_bswap32(fin);
      *(out_words + 0) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 0 * 4));
      *(out_words + 1) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 1 * 4));
      *(out_words + 2) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 2 * 4));
      *(out_words + 3) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 3 * 4));
      *(out_words + 4) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 4 * 4));
      *(out_words + 5) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 5 * 4));
      *(out_words + 6) = __builtin_bswap32(DPORT_SEQUENCE_REG_READ(SHA_TEXT_BASE + 6 * 4));
      DPORT_INTERRUPT_RESTORE();

      *nonce_swapped = n_swapped;
      *hashes_done = count;
      return true;
    }
    DPORT_INTERRUPT_RESTORE();
  }

  *nonce_swapped = n_swapped;
  *hashes_done = count;
  return false;
}

}  // namespace esphome::nerdminer

#endif  // CONFIG_IDF_TARGET_ESP32
