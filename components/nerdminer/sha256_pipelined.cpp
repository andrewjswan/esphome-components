#include "sha256_pipelined.h"

#if defined(CONFIG_IDF_TARGET_ESP32)

#include <cstring>

#include <esp_attr.h>
#include <esp_idf_version.h>
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
#include <esp_private/periph_ctrl.h>
#else
#include <driver/periph_ctrl.h>
#endif
#include <soc/dport_access.h>
#include <soc/dport_reg.h>
#include <soc/hwcrypto_reg.h>

#include "esphome/core/log.h"

namespace esphome::nerdminer {

namespace {

constexpr const char *PL_TAG = "nerdminer.pl";

// Layout shared with Xtensa assembly kernels (offsets must match .equ constants below)
struct PlCtx {
  uint32_t hdr[20];        // Byte-swapped 80-byte block header (offsets 0..79)
  uint32_t nonce;          // In: starting swapped nonce; Out: next swapped nonce (offset 80)
  uint32_t budget;         // In: max nonces to test; Out: remaining nonces (offset 84)
  volatile uint32_t run;   // Checked each iteration; cleared externally to abort (offset 88)
  uint32_t pad;            // SHA-256 padding word 0x80000000 (offset 92)
};

using PlMineFn = uint32_t (*)(volatile uint32_t *sha_base, PlCtx *ctx);

extern "C" uint32_t nerd_pl_mine_v2(volatile uint32_t *sha_base, PlCtx *ctx);
extern "C" uint32_t nerd_pl_mine_v2_margin(volatile uint32_t *sha_base, PlCtx *ctx);
extern "C" uint32_t nerd_pl_mine_v2_wide(volatile uint32_t *sha_base, PlCtx *ctx);

// Non-polling cycle-counted Xtensa SHA-256d kernels placed in IRAM.
// Maintains >= 3 CPU cycles between consecutive DPORT stores to prevent silent drops
// during concurrent Core 0 DPORT/APB bus traffic.
asm(R"(
    .equ CTX_HDR16,  64
    .equ CTX_NONCE,  80
    .equ CTX_BUDGET, 84
    .equ CTX_RUN,    88
    .equ CTX_PAD,    92

    .equ R_START,    0x90
    .equ R_CONT,     0x94
    .equ R_LOAD,     0x98

    .macro PL_NOPS n
    .rept \n
    nop.n
    .endr
    .endm

    .macro PL_ENGINE_SETTLE
    movi.n  a7, 28
1:  addi.n  a7, a7, -1
    bnez    a7, 1b
    .endm

    .macro PL_COPY src, dst, wgap
    l32i    a7, a3, \src
    s32i.n  a7, a2, \dst
    PL_NOPS \wgap
    .endm

    .macro PL_ZERO dst, wgap
    s32i.n  a8, a2, \dst
    nop.n
    PL_NOPS \wgap
    .endm

    .macro PL_HDRW k, lpos, wgap
    PL_COPY \k * 4, \k * 4, \wgap
    .if \lpos == \k + 1
    l16ui   a6, a2, 28
    .endif
    .endm

    .macro PL_MINE name, sect, p1, d2, p2, pl1, d3, p3, pl2, lpos, wgap
    .section \sect, "ax"
    .global \name
    .type   \name, @function
    .balign 4
\name:
    entry   a1, 48
    l32i    a4, a3, CTX_NONCE
    l32i    a5, a3, CTX_BUDGET
    movi.n  a8, 0
    PL_ENGINE_SETTLE

    PL_COPY 0, 0, \wgap
    PL_COPY 4, 4, \wgap
    PL_COPY 8, 8, \wgap
    PL_COPY 12, 12, \wgap
    PL_COPY 16, 16, \wgap
    PL_COPY 20, 20, \wgap
    PL_COPY 24, 24, \wgap
    PL_COPY 28, 28, \wgap
    PL_COPY 32, 32, \wgap
    PL_COPY 36, 36, \wgap
    PL_COPY 40, 40, \wgap
    PL_COPY 44, 44, \wgap
    PL_COPY 48, 48, \wgap
    PL_COPY 52, 52, \wgap
    PL_COPY 56, 56, \wgap
    PL_COPY 60, 60, \wgap

    movi.n  a6, 1
    s32i    a6, a2, R_START
    j       .Lhead_\name

    .balign 4
.Lw2b_\name:
    PL_NOPS \p2
    s32i    a6, a2, R_LOAD
    PL_NOPS \pl1
    s32i    a6, a2, R_START

    PL_NOPS \d3
    PL_COPY 32, 32, \wgap
    PL_COPY 36, 36, \wgap
    PL_COPY 40, 40, \wgap
    PL_COPY 44, 44, \wgap
    PL_COPY 48, 48, \wgap
    PL_COPY 52, 52, \wgap
    PL_COPY 56, 56, \wgap
    PL_COPY 60, 60, \wgap
    PL_NOPS \p3
    s32i    a6, a2, R_LOAD
    PL_NOPS \pl2

    PL_HDRW 0, \lpos, \wgap
    PL_HDRW 1, \lpos, \wgap
    PL_HDRW 2, \lpos, \wgap
    PL_HDRW 3, \lpos, \wgap
    PL_HDRW 4, \lpos, \wgap
    PL_HDRW 5, \lpos, \wgap
    PL_HDRW 6, \lpos, \wgap
    PL_HDRW 7, \lpos, \wgap
    movi.n  a7, 1
    s32i    a7, a2, R_START

.Lhead_\name:
    PL_NOPS 5
    beqz    a6, .Lhit_\name
    beqz    a5, .Lstop_\name
    l32i    a7, a3, CTX_RUN
    beqz    a7, .Lstop_\name
    addi.n  a5, a5, -1
    movi.n  a6, 1

    PL_COPY CTX_HDR16, 0, \wgap
    PL_COPY CTX_HDR16 + 4, 4, \wgap
    PL_COPY CTX_HDR16 + 8, 8, \wgap
    l32i    a7, a3, CTX_PAD
    s32i.n  a4, a2, 12
    addi.n  a4, a4, 1
    PL_NOPS \wgap
    s32i.n  a7, a2, 16
    nop.n
    PL_NOPS \wgap
    PL_ZERO 20, \wgap
    PL_ZERO 24, \wgap
    PL_ZERO 28, \wgap
    PL_ZERO 32, \wgap
    PL_ZERO 36, \wgap
    PL_ZERO 40, \wgap
    PL_ZERO 44, \wgap
    PL_ZERO 48, \wgap
    PL_ZERO 52, \wgap
    PL_ZERO 56, \wgap
    movi    a7, 640
    s32i.n  a7, a2, 60
    PL_NOPS \p1
    s32i    a6, a2, R_CONT

    PL_NOPS \d2
    PL_COPY CTX_PAD, 32, \wgap
    movi    a7, 256
    s32i.n  a7, a2, 60
    j       .Lw2b_\name

.Lhit_\name:
    movi.n  a6, 1
    j       .Lout_\name
.Lstop_\name:
    movi.n  a6, 0
.Lout_\name:
    PL_ENGINE_SETTLE
    s32i    a4, a3, CTX_NONCE
    s32i    a5, a3, CTX_BUDGET
    mov.n   a2, a6
    retw.n
    .size   \name, . - \name
    .endm

    PL_MINE nerd_pl_mine_v2,        .iram1.plmine2,   4, 16, 40, 10, 14, 27, 10, 2, 1
    PL_MINE nerd_pl_mine_v2_margin, .iram1.plmine2m,  6, 16, 42, 12, 14, 29, 12, 2, 1
    PL_MINE nerd_pl_mine_v2_wide,   .iram1.plmine2w, 18, 16, 54, 24, 14, 41, 24, 2, 1
)");

// Polled fallback loop (checks SHA_256_BUSY_REG and flushes DPORT bridge via 0x3FF40078)
// clang-format off
uint32_t IRAM_ATTR nerd_pl_mine_polled(volatile uint32_t *sha_base, PlCtx *ctx) {
  if (ctx->budget == 0 || !ctx->run) {
    return 0;
  }

  const uint32_t sha_pad = 0x80000000U;
  const uint32_t first_sha_bit_len = 0x00000280U;
  const uint32_t second_sha_bit_len = 0x00000100U;
  uint32_t loop_state[2] = {ctx->budget, 0U};

  __asm__ __volatile__(
      "l32i.n   a2,  %[nonce], 0     \n"
      "addi     a5,  %[sb], 0x90     \n"
      "movi.n   a8,  0               \n"
      "l32i.n   a9,  %[state], 0     \n"

      "pipe_start:                   \n"
      "l32i.n   a3,  %[in],  0       \n"
      "s32i.n   a3,  %[sb],  0       \n"
      "l32i.n   a3,  %[in],  4       \n"
      "s32i.n   a3,  %[sb],  4       \n"
      "l32i.n   a3,  %[in],  8       \n"
      "s32i.n   a3,  %[sb],  8       \n"
      "l32i.n   a3,  %[in], 12       \n"
      "s32i.n   a3,  %[sb], 12       \n"
      "l32i.n   a3,  %[in], 16       \n"
      "s32i.n   a3,  %[sb], 16       \n"
      "l32i.n   a3,  %[in], 20       \n"
      "s32i.n   a3,  %[sb], 20       \n"
      "l32i.n   a3,  %[in], 24       \n"
      "s32i.n   a3,  %[sb], 24       \n"
      "l32i.n   a3,  %[in], 28       \n"
      "s32i.n   a3,  %[sb], 28       \n"
      "l32i.n   a3,  %[in], 32       \n"
      "s32i.n   a3,  %[sb], 32       \n"
      "l32i.n   a3,  %[in], 36       \n"
      "s32i.n   a3,  %[sb], 36       \n"
      "l32i.n   a3,  %[in], 40       \n"
      "s32i.n   a3,  %[sb], 40       \n"
      "l32i.n   a3,  %[in], 44       \n"
      "s32i.n   a3,  %[sb], 44       \n"
      "l32i.n   a3,  %[in], 48       \n"
      "s32i.n   a3,  %[sb], 48       \n"
      "l32i.n   a3,  %[in], 52       \n"
      "s32i.n   a3,  %[sb], 52       \n"
      "l32i.n   a3,  %[in], 56       \n"
      "s32i.n   a3,  %[sb], 56       \n"
      "l32i.n   a3,  %[in], 60       \n"
      "s32i.n   a3,  %[sb], 60       \n"

      "movi.n   a3, 1                \n"
      "s32i.n   a3, a5, 0            \n"
      "memw                          \n"

      "l32i     a3,  %[in], 64       \n"
      "s32i.n   a3,  %[sb],  0       \n"
      "l32i     a3,  %[in], 68       \n"
      "s32i.n   a3,  %[sb],  4       \n"
      "l32i     a3,  %[in], 72       \n"
      "s32i.n   a3,  %[sb],  8       \n"
      "s32i.n   a2,  %[sb], 12       \n"
      "s32i.n   %[pad], %[sb], 16    \n"
      "s32i.n   a8,  %[sb], 20       \n"
      "s32i.n   a8,  %[sb], 24       \n"
      "s32i.n   a8,  %[sb], 28       \n"
      "s32i.n   a8,  %[sb], 32       \n"
      "s32i.n   a8,  %[sb], 36       \n"
      "s32i.n   a8,  %[sb], 40       \n"
      "s32i.n   a8,  %[sb], 44       \n"
      "s32i.n   a8,  %[sb], 48       \n"
      "s32i.n   a8,  %[sb], 52       \n"
      "s32i.n   a8,  %[sb], 56       \n"
      "s32i.n   %[len1], %[sb], 60   \n"

      "pipe_wait1:                   \n"
      "l32i.n   a3, a5, 12           \n"
      "bnez.n   a3, pipe_wait1       \n"

      "movi.n   a3, 1                \n"
      "s32i.n   a3, a5, 4            \n"
      "memw                          \n"

      "pipe_wait2:                   \n"
      "l32i.n   a4, a5, 12           \n"
      "bnez.n   a4, pipe_wait2       \n"

      "movi.n   a4, 1                \n"
      "s32i.n   a4, a5, 8            \n"
      "memw                          \n"

      "addi.n   a2, a2, 1            \n"

      "pipe_wait3:                   \n"
      "l32i.n   a4, a5, 12           \n"
      "bnez.n   a4, pipe_wait3       \n"

      "s32i.n   %[pad], %[sb], 32    \n"
      "s32i.n   %[len2], %[sb], 60   \n"

      "movi.n   a4, 1                \n"
      "s32i.n   a4, a5, 0            \n"
      "memw                          \n"

      "addi.n   a9, a9, -1           \n"

      "pipe_wait4:                   \n"
      "l32i.n   a4, a5, 12           \n"
      "bnez.n   a4, pipe_wait4       \n"

      "movi.n   a3, 1                \n"
      "s32i.n   a3, a5, 8            \n"
      "memw                          \n"

      "pipe_wait5:                   \n"
      "l32i.n   a4, a5, 12           \n"
      "bnez.n   a4, pipe_wait5       \n"

      "movi     a4, 0x3FF40078       \n"
      "l32i.n   a4, a4, 0            \n"
      "l32i.n   a3, %[sb], 28        \n"
      "extui    a3, a3, 0, 16        \n"
      "beqz.n   a3, pipe_found       \n"

      "beqz.n   a9, pipe_end         \n"
      "l32i     a3, %[flag], 0       \n"
      "bnez.n   a3, pipe_start       \n"
      "j        pipe_end             \n"

      "pipe_found:                   \n"
      "movi.n   a3, 1                \n"
      "s32i.n   a3, %[state], 4      \n"

      "pipe_end:                     \n"
      "s32i.n   a2, %[nonce], 0      \n"
      "s32i.n   a9, %[state], 0      \n"
      :
      : [sb] "r"(sha_base), [in] "r"(ctx->hdr), [nonce] "r"(&ctx->nonce),
        [state] "r"(loop_state), [flag] "r"(&ctx->run), [pad] "r"(sha_pad),
        [len1] "r"(first_sha_bit_len), [len2] "r"(second_sha_bit_len)
      : "a2", "a3", "a4", "a5", "a8", "a9", "memory");

  ctx->budget = loop_state[0];
  return loop_state[1];
}
// clang-format on

struct PlLoopEntry {
  PlMineFn fn;
  const char *name;
};

constexpr PlLoopEntry PL_LOOPS[] = {
    {nerd_pl_mine_v2, "v2 (247 cyc)"},
    {nerd_pl_mine_v2_margin, "v2_margin (257 cyc)"},
    {nerd_pl_mine_v2_wide, "v2_wide (317 cyc)"},
    {nerd_pl_mine_polled, "polled (fallback)"},
};

constexpr size_t PL_LOOP_COUNT = sizeof(PL_LOOPS) / sizeof(PL_LOOPS[0]);
volatile size_t s_pl_loop_idx = 0;

// Known-answer test over 262,144 nonces starting at 0x1000
bool pl_selftest(PlMineFn fn) {
  static constexpr uint32_t EXPECTED[] = {0xa94c, 0xe496, 0x1f476, 0x302f0, 0x35af9, 0x3cf5c};
  constexpr uint32_t FIRST = 0x1000U;
  static PlCtx test_ctx{};

  for (uint32_t i = 0; i < 19U; ++i) {
    test_ctx.hdr[i] = 0x9E3779B9U * (i + 1U);
  }
  test_ctx.hdr[19] = 0U;
  test_ctx.nonce = FIRST;
  test_ctx.budget = 262144U;
  test_ctx.pad = 0x80000000U;
  test_ctx.run = 1U;

  periph_module_reset(PERIPH_SHA_MODULE);
  size_t found = 0;
  auto *sha_base = reinterpret_cast<volatile uint32_t *>(SHA_TEXT_BASE);

  while (test_ctx.budget > 0 && fn(sha_base, &test_ctx) != 0U) {
    if (found >= (sizeof(EXPECTED) / sizeof(EXPECTED[0])) || (test_ctx.nonce - 1U - FIRST) != EXPECTED[found]) {
      return false;
    }
    found++;
  }
  return found == (sizeof(EXPECTED) / sizeof(EXPECTED[0])) && test_ctx.budget == 0U;
}

}  // namespace

void sha256_pipelined_init() {
  periph_module_enable(PERIPH_SHA_MODULE);
  periph_module_reset(PERIPH_SHA_MODULE);
}

void sha256_pipelined_select_loop() {
  sha256_pipelined_init();
  size_t idx = 0;

  // Best-of-three self-test so a single transient bus stall does not discard a fast loop
  while (idx + 1U < PL_LOOP_COUNT && !pl_selftest(PL_LOOPS[idx].fn) && !pl_selftest(PL_LOOPS[idx].fn) &&
         !pl_selftest(PL_LOOPS[idx].fn)) {
    ESP_LOGW(PL_TAG, "HW SHA loop '%s' failed self-test", PL_LOOPS[idx].name);
    idx++;
  }

  s_pl_loop_idx = idx;
  ESP_LOGI(PL_TAG, "Selected HW SHA loop: %s", PL_LOOPS[idx].name);
}

void sha256_pipelined_health(bool confirmed) {
  static uint32_t hits = 0;
  static uint32_t unconfirmed = 0;

  hits++;
  if (!confirmed) {
    unconfirmed++;
  }
  if (hits < 256U) {
    return;
  }

  size_t cur = s_pl_loop_idx;
  if (unconfirmed >= 8U && cur + 1U < PL_LOOP_COUNT) {
    cur++;
    s_pl_loop_idx = cur;
    ESP_LOGW(PL_TAG, "%u/%u HW candidates unconfirmed; stepping down to: %s", unconfirmed, hits, PL_LOOPS[cur].name);
  }
  hits = 0;
  unconfirmed = 0;
}

bool IRAM_ATTR sha256_pipelined_mine(const uint32_t *header_swapped, uint32_t *nonce_swapped, uint32_t max_iterations,
                                     uint32_t *hashes_done, const volatile bool *mining_flag) {
  if (max_iterations == 0U || !*mining_flag) {
    *hashes_done = 0U;
    return false;
  }

  static PlCtx ctx{};
  std::memcpy(ctx.hdr, header_swapped, sizeof(ctx.hdr));
  ctx.nonce = *nonce_swapped;
  ctx.budget = max_iterations;
  ctx.pad = 0x80000000U;
  ctx.run = *mining_flag ? 1U : 0U;

  // Reset SHA peripheral state before starting a chunk so any prior abandoned state is cleared
  periph_module_reset(PERIPH_SHA_MODULE);

  auto *sha_base = reinterpret_cast<volatile uint32_t *>(SHA_TEXT_BASE);
  uint32_t hit = PL_LOOPS[s_pl_loop_idx].fn(sha_base, &ctx);

  *nonce_swapped = ctx.nonce;
  *hashes_done = max_iterations - ctx.budget;
  return hit != 0U;
}

}  // namespace esphome::nerdminer

#endif  // CONFIG_IDF_TARGET_ESP32
