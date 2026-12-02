#include "sha256_prefilter.h"

#if defined(CONFIG_IDF_TARGET_ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)

#include <cstring>

#include "esphome/core/log.h"
#include "sha256_plus.h"

namespace esphome::nerdminer {

namespace {

constexpr const char *SW_PF_TAG = "nerdminer.sw";

constexpr uint32_t SW_K[4] = {0x428A2F98U, 0x71374491U, 0xB5C0FBCFU, 0xE9B5DBA5U};

inline uint32_t rotr32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32U - n)); }
inline uint32_t s0(uint32_t x) { return rotr32(x, 7U) ^ rotr32(x, 18U) ^ (x >> 3U); }
inline uint32_t s1(uint32_t x) { return rotr32(x, 17U) ^ rotr32(x, 19U) ^ (x >> 10U); }
inline uint32_t s2(uint32_t x) { return rotr32(x, 2U) ^ rotr32(x, 13U) ^ rotr32(x, 22U); }
inline uint32_t s3(uint32_t x) { return rotr32(x, 6U) ^ rotr32(x, 11U) ^ rotr32(x, 25U); }
inline uint32_t f0(uint32_t x, uint32_t y, uint32_t z) { return (x & y) | (z & (x | y)); }
inline uint32_t f1(uint32_t x, uint32_t y, uint32_t z) { return z ^ (x & (y ^ z)); }

inline uint32_t get_be32(const uint8_t *b, size_t i) {
  return (static_cast<uint32_t>(*(b + i)) << 24) | (static_cast<uint32_t>(*(b + i + 1)) << 16) |
         (static_cast<uint32_t>(*(b + i + 2)) << 8) | static_cast<uint32_t>(*(b + i + 3));
}

inline void round_step(uint32_t a, uint32_t b, uint32_t c, uint32_t &d, uint32_t e, uint32_t f, uint32_t g, uint32_t &h,
                       uint32_t x, uint32_t k) {
  uint32_t t1 = h + s3(e) + f1(e, f, g) + k + x;
  uint32_t t2 = s2(a) + f0(a, b, c);
  d += t1;
  h = t1 + t2;
}

}  // namespace

void sha256_prefilter_bake(const uint32_t *midstate, const uint8_t *tail16, uint32_t *bake16) {
  uint32_t w0 = get_be32(tail16, 0);
  uint32_t w1 = get_be32(tail16, 4);
  uint32_t w2 = get_be32(tail16, 8);

  *(bake16 + 0) = w0;
  *(bake16 + 1) = w1;
  *(bake16 + 2) = w2;
  *(bake16 + 3) = s1(0U) + s0(w1) + w0;
  *(bake16 + 4) = s1(640U) + s0(w2) + w1;

  uint32_t a0 = *(midstate + 0);
  uint32_t a1 = *(midstate + 1);
  uint32_t a2 = *(midstate + 2);
  uint32_t a3 = *(midstate + 3);
  uint32_t a4 = *(midstate + 4);
  uint32_t a5 = *(midstate + 5);
  uint32_t a6 = *(midstate + 6);
  uint32_t a7 = *(midstate + 7);

  round_step(a0, a1, a2, a3, a4, a5, a6, a7, w0, SW_K[0]);
  round_step(a7, a0, a1, a2, a3, a4, a5, a6, w1, SW_K[1]);
  round_step(a6, a7, a0, a1, a2, a3, a4, a5, w2, SW_K[2]);

  // Precompute partial round 3 in the exact register slot order loaded by nerd_sha256d_prefilter
  *(bake16 + 5) = a0;                                       // d -> a2 (becomes new e after adding temp1)
  *(bake16 + 6) = a1;                                       // e -> a3 (becomes new f in round 4)
  *(bake16 + 7) = a2;                                       // f -> a5 (becomes new g in round 4)
  *(bake16 + 8) = a3;                                       // g -> a6 (becomes new h in round 4)
  *(bake16 + 9) = a5;                                       // a -> a7 (becomes new a = temp1 + temp2)
  *(bake16 + 10) = a6;                                      // b -> a8 (becomes new b in round 4)
  *(bake16 + 11) = a7;                                      // c -> a9 (becomes new c in round 4)
  *(bake16 + 12) = a0;                                      // d -> a10 (becomes new d in round 4)
  *(bake16 + 13) = a4 + s3(a1) + f1(a1, a2, a3) + SW_K[3];  // partial temp1 -> a11 (W[3] added in asm)
  *(bake16 + 14) = s2(a5) + f0(a5, a6, a7);                 // temp2 -> a13
  *(bake16 + 15) = 0U;
}

bool sha256_prefilter_init() {
  uint8_t header[80];
  for (uint32_t i = 0; i < 80U; ++i) {
    *(header + i) = static_cast<uint8_t>(i * 37U + 11U);
  }

  uint32_t midstate[8];
  uint32_t bake17[17];
  uint32_t bake16[16];
  uint8_t tail16[16];
  uint8_t hash_ref[32];

  std::memcpy(tail16, header + 64, 16);
  nerd_mids(midstate, header);
  nerd_sha256_bake(midstate, header + 64, bake17);
  sha256_prefilter_bake(midstate, tail16, bake16);

  uint32_t matches = 0;
  for (uint32_t n = 0; n < 131072U; ++n) {
    std::memcpy(tail16 + 12, &n, sizeof(uint32_t));
    bool asm_hit = nerd_sha256d_prefilter(midstate, tail16, bake16);
    bool ref_hit = nerd_sha256d_baked_nonce(midstate, n, bake17, hash_ref);
    if (asm_hit != ref_hit) {
      ESP_LOGW(SW_PF_TAG, "SW prefilter self-test mismatch at nonce %lu (asm=%d, ref=%d); using C fallback",
               static_cast<unsigned long>(n), asm_hit ? 1 : 0, ref_hit ? 1 : 0);
      return false;
    }
    if (asm_hit) {
      matches++;
    }
  }

  ESP_LOGI(SW_PF_TAG, "SW SHA-256d ASM prefilter verified (%lu hits in 128K self-test)",
           static_cast<unsigned long>(matches));
  return matches > 0U;
}

}  // namespace esphome::nerdminer

asm(R"(
    .section .text.sw_sha256d, "ax"
    .literal_position
    .literal .Lsw_k0, 0x11002000
    .literal .Lsw_k1, 0x80000000
    .literal .Lsw_k2, 0x00a00055
    .literal .Lsw_k3, 0xb956c25b
    .literal .Lsw_k4, 0x59f111f1
    .literal .Lsw_k5, 0x923f82a4
    .literal .Lsw_k6, 0xab1c5ed5
    .literal .Lsw_k7, 0xd807aa98
    .literal .Lsw_k8, 0x12835b01
    .literal .Lsw_k9, 0x243185be
    .literal .Lsw_k10, 0x550c7dc3
    .literal .Lsw_k11, 0x72be5d74
    .literal .Lsw_k12, 0x80deb1fe
    .literal .Lsw_k13, 0x9bdc06a7
    .literal .Lsw_k14, 0xc19bf3f4
    .literal .Lsw_k15, 0xe49b69c1
    .literal .Lsw_k16, 0xefbe4786
    .literal .Lsw_k17, 0x0fc19dc6
    .literal .Lsw_k18, 0x240ca1cc
    .literal .Lsw_k19, 0x2de92c6f
    .literal .Lsw_k20, 0x4a7484aa
    .literal .Lsw_k21, 0x5cb0a9dc
    .literal .Lsw_k22, 0x76f988da
    .literal .Lsw_k23, 0x983e5152
    .literal .Lsw_k24, 0xa831c66d
    .literal .Lsw_k25, 0xb00327c8
    .literal .Lsw_k26, 0xbf597fc7
    .literal .Lsw_k27, 0xc6e00bf3
    .literal .Lsw_k28, 0xd5a79147
    .literal .Lsw_k29, 0x06ca6351
    .literal .Lsw_k30, 0x14292967
    .literal .Lsw_k31, 0x27b70a85
    .literal .Lsw_k32, 0x2e1b2138
    .literal .Lsw_k33, 0x4d2c6dfc
    .literal .Lsw_k34, 0x53380d13
    .literal .Lsw_k35, 0x650a7354
    .literal .Lsw_k36, 0x766a0abb
    .literal .Lsw_k37, 0x81c2c92e
    .literal .Lsw_k38, 0x92722c85
    .literal .Lsw_k39, 0xa2bfe8a1
    .literal .Lsw_k40, 0xa81a664b
    .literal .Lsw_k41, 0xc24b8b70
    .literal .Lsw_k42, 0xc76c51a3
    .literal .Lsw_k43, 0xd192e819
    .literal .Lsw_k44, 0xd6990624
    .literal .Lsw_k45, 0xf40e3585
    .literal .Lsw_k46, 0x106aa070
    .literal .Lsw_k47, 0x19a4c116
    .literal .Lsw_k48, 0x1e376c08
    .literal .Lsw_k49, 0x2748774c
    .literal .Lsw_k50, 0x34b0bcb5
    .literal .Lsw_k51, 0x391c0cb3
    .literal .Lsw_k52, 0x4ed8aa4a
    .literal .Lsw_k53, 0x5b9cca4f
    .literal .Lsw_k54, 0x682e6ff3
    .literal .Lsw_k55, 0x748f82ee
    .literal .Lsw_k56, 0x78a5636f
    .literal .Lsw_k57, 0x84c87814
    .literal .Lsw_k58, 0x8cc70208
    .literal .Lsw_k59, 0x90befffa
    .literal .Lsw_k60, 0xa4506ceb
    .literal .Lsw_k61, 0xbef9a3f7
    .literal .Lsw_k62, 0xc67178f2
    .literal .Lsw_k63, 0x00a00000
    .literal .Lsw_k64, 0x00400022
    .literal .Lsw_k65, 0xfc08884d
    .literal .Lsw_k66, 0x98c7e2a2
    .literal .Lsw_k67, 0x6a09e667
    .literal .Lsw_k68, 0xbb67ae85
    .literal .Lsw_k69, 0x3c6ef372
    .literal .Lsw_k70, 0x510e527f
    .literal .Lsw_k71, 0x9b05688c
    .literal .Lsw_k72, 0x1f83d9ab
    .literal .Lsw_k73, 0xd16e48e2
    .literal .Lsw_k74, 0x71374491
    .literal .Lsw_k75, 0xb5c0fbcf
    .literal .Lsw_k76, 0xe9b5dba5
    .literal .Lsw_k77, 0x3956c25b
    .literal .Lsw_k78, 0x5807aa98
    .literal .Lsw_k79, 0xc19bf274
    .literal .Lsw_k80, 0x000032e7
    .balign 4
    .global nerd_sha256d_prefilter
    .type   nerd_sha256d_prefilter, @function
nerd_sha256d_prefilter:
    entry   a1, 320
    s32i    a2, a1, 256
    l8ui    a6, a3, 12
    l8ui    a7, a3, 13
    l8ui    a8, a3, 14
    l8ui    a9, a3, 15
    slli    a6, a6, 24
    slli    a7, a7, 16
    or      a6, a6, a7
    slli    a8, a8, 8
    or      a6, a6, a8
    or      a6, a6, a9
    s32i    a6, a1, 12
    l32i    a7, a4, 8
    s32i    a7, a1, 8
    l32i    a7, a4, 12
    s32i    a7, a1, 64
    l32i    a7, a4, 16
    s32i    a7, a1, 68
    l32i    a2, a1, 64
    l32i    a3, a1, 8
    ssai    17
    src     a5, a2, a2
    ssai    19
    src     a8, a2, a2
    xor     a5, a5, a8
    srli    a8, a2, 10
    xor     a5, a5, a8
    ssai    7
    src     a7, a6, a6
    ssai    18
    src     a8, a6, a6
    xor     a7, a7, a8
    srli    a8, a6, 3
    xor     a7, a7, a8
    add     a5, a5, a7
    add     a5, a5, a3
    s32i    a5, a1, 72
    l32i    a9, a1, 68
    ssai    17
    src     a10, a9, a9
    ssai    19
    src     a12, a9, a9
    xor     a10, a10, a12
    srli    a12, a9, 10
    xor     a10, a10, a12
    add     a10, a10, a6
    l32r    a11, .Lsw_k0
    add     a10, a10, a11
    s32i    a10, a1, 76
    ssai    17
    src     a13, a5, a5
    ssai    19
    src     a15, a5, a5
    xor     a13, a13, a15
    srli    a15, a5, 10
    xor     a13, a13, a15
    l32r    a14, .Lsw_k1
    add     a13, a13, a14
    s32i    a13, a1, 80
    ssai    17
    src     a7, a10, a10
    ssai    19
    src     a11, a10, a10
    xor     a7, a7, a11
    srli    a11, a10, 10
    xor     a7, a7, a11
    s32i    a7, a1, 84
    ssai    17
    src     a12, a13, a13
    ssai    19
    src     a15, a13, a13
    xor     a12, a12, a15
    srli    a15, a13, 10
    xor     a12, a12, a15
    movi    a14, 640
    add     a12, a12, a14
    s32i    a12, a1, 88
    ssai    17
    src     a8, a7, a7
    ssai    19
    src     a14, a7, a7
    xor     a8, a8, a14
    srli    a14, a7, 10
    xor     a8, a8, a14
    add     a8, a8, a2
    s32i    a8, a1, 92
    ssai    17
    src     a15, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a15, a15, a14
    srli    a14, a12, 10
    xor     a15, a15, a14
    add     a15, a15, a9
    s32i    a15, a1, 96
    ssai    17
    src     a11, a8, a8
    ssai    19
    src     a3, a8, a8
    xor     a11, a11, a3
    srli    a3, a8, 10
    xor     a11, a11, a3
    add     a11, a11, a5
    s32i    a11, a1, 100
    ssai    17
    src     a14, a15, a15
    ssai    19
    src     a6, a15, a15
    xor     a14, a14, a6
    srli    a6, a15, 10
    xor     a14, a14, a6
    add     a14, a14, a10
    s32i    a14, a1, 104
    ssai    17
    src     a3, a11, a11
    ssai    19
    src     a7, a11, a11
    xor     a3, a3, a7
    srli    a7, a11, 10
    xor     a3, a3, a7
    add     a3, a3, a13
    s32i    a3, a1, 108
    l32i    a6, a1, 84
    ssai    17
    src     a7, a14, a14
    ssai    19
    src     a12, a14, a14
    xor     a7, a7, a12
    srli    a12, a14, 10
    xor     a7, a7, a12
    add     a7, a7, a6
    s32i    a7, a1, 112
    l32i    a2, a1, 88
    ssai    17
    src     a12, a3, a3
    ssai    19
    src     a8, a3, a3
    xor     a12, a12, a8
    srli    a8, a3, 10
    xor     a12, a12, a8
    add     a12, a12, a2
    s32i    a12, a1, 116
    l32i    a9, a1, 92
    ssai    17
    src     a8, a7, a7
    ssai    19
    src     a15, a7, a7
    xor     a8, a8, a15
    srli    a15, a7, 10
    xor     a8, a8, a15
    add     a8, a8, a9
    l32r    a5, .Lsw_k2
    add     a8, a8, a5
    s32i    a8, a1, 120
    l32i    a5, a1, 96
    l32i    a15, a1, 64
    ssai    17
    src     a10, a12, a12
    ssai    19
    src     a13, a12, a12
    xor     a10, a10, a13
    srli    a13, a12, 10
    xor     a10, a10, a13
    ssai    7
    src     a11, a15, a15
    ssai    18
    src     a13, a15, a15
    xor     a11, a11, a13
    srli    a13, a15, 3
    xor     a11, a11, a13
    add     a10, a10, a11
    add     a10, a10, a5
    movi    a11, 640
    add     a10, a10, a11
    s32i    a10, a1, 124
    l32i    a11, a1, 100
    l32i    a13, a1, 68
    ssai    17
    src     a14, a8, a8
    ssai    19
    src     a3, a8, a8
    xor     a14, a14, a3
    srli    a3, a8, 10
    xor     a14, a14, a3
    ssai    7
    src     a6, a13, a13
    ssai    18
    src     a3, a13, a13
    xor     a6, a6, a3
    srli    a3, a13, 3
    xor     a6, a6, a3
    add     a14, a14, a6
    add     a14, a14, a11
    add     a14, a14, a15
    s32i    a14, a1, 128
    l32i    a6, a1, 104
    l32i    a3, a1, 72
    ssai    17
    src     a2, a10, a10
    ssai    19
    src     a9, a10, a10
    xor     a2, a2, a9
    srli    a9, a10, 10
    xor     a2, a2, a9
    ssai    7
    src     a7, a3, a3
    ssai    18
    src     a9, a3, a3
    xor     a7, a7, a9
    srli    a9, a3, 3
    xor     a7, a7, a9
    add     a2, a2, a7
    add     a2, a2, a6
    add     a2, a2, a13
    s32i    a2, a1, 132
    l32i    a7, a1, 108
    l32i    a9, a1, 76
    ssai    17
    src     a12, a14, a14
    ssai    19
    src     a8, a14, a14
    xor     a12, a12, a8
    srli    a8, a14, 10
    xor     a12, a12, a8
    ssai    7
    src     a5, a9, a9
    ssai    18
    src     a8, a9, a9
    xor     a5, a5, a8
    srli    a8, a9, 3
    xor     a5, a5, a8
    add     a12, a12, a5
    add     a12, a12, a7
    add     a12, a12, a3
    s32i    a12, a1, 136
    l32i    a5, a1, 112
    l32i    a8, a1, 80
    ssai    17
    src     a15, a2, a2
    ssai    19
    src     a10, a2, a2
    xor     a15, a15, a10
    srli    a10, a2, 10
    xor     a15, a15, a10
    ssai    7
    src     a11, a8, a8
    ssai    18
    src     a10, a8, a8
    xor     a11, a11, a10
    srli    a10, a8, 3
    xor     a11, a11, a10
    add     a15, a15, a11
    add     a15, a15, a5
    add     a15, a15, a9
    s32i    a15, a1, 140
    l32i    a11, a1, 116
    l32i    a10, a1, 84
    ssai    17
    src     a13, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a13, a13, a14
    srli    a14, a12, 10
    xor     a13, a13, a14
    ssai    7
    src     a6, a10, a10
    ssai    18
    src     a14, a10, a10
    xor     a6, a6, a14
    srli    a14, a10, 3
    xor     a6, a6, a14
    add     a13, a13, a6
    add     a13, a13, a11
    add     a13, a13, a8
    s32i    a13, a1, 144
    l32i    a6, a1, 120
    l32i    a14, a1, 88
    ssai    17
    src     a3, a15, a15
    ssai    19
    src     a2, a15, a15
    xor     a3, a3, a2
    srli    a2, a15, 10
    xor     a3, a3, a2
    ssai    7
    src     a7, a14, a14
    ssai    18
    src     a2, a14, a14
    xor     a7, a7, a2
    srli    a2, a14, 3
    xor     a7, a7, a2
    add     a3, a3, a7
    add     a3, a3, a6
    add     a3, a3, a10
    s32i    a3, a1, 148
    l32i    a7, a1, 124
    l32i    a2, a1, 92
    ssai    17
    src     a9, a13, a13
    ssai    19
    src     a12, a13, a13
    xor     a9, a9, a12
    srli    a12, a13, 10
    xor     a9, a9, a12
    ssai    7
    src     a5, a2, a2
    ssai    18
    src     a12, a2, a2
    xor     a5, a5, a12
    srli    a12, a2, 3
    xor     a5, a5, a12
    add     a9, a9, a5
    add     a9, a9, a7
    add     a9, a9, a14
    s32i    a9, a1, 152
    l32i    a5, a1, 128
    l32i    a12, a1, 96
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a15, a3, a3
    xor     a8, a8, a15
    srli    a15, a3, 10
    xor     a8, a8, a15
    ssai    7
    src     a11, a12, a12
    ssai    18
    src     a15, a12, a12
    xor     a11, a11, a15
    srli    a15, a12, 3
    xor     a11, a11, a15
    add     a8, a8, a11
    add     a8, a8, a5
    add     a8, a8, a2
    s32i    a8, a1, 156
    l32i    a11, a1, 132
    l32i    a15, a1, 100
    ssai    17
    src     a10, a9, a9
    ssai    19
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 10
    xor     a10, a10, a13
    ssai    7
    src     a6, a15, a15
    ssai    18
    src     a13, a15, a15
    xor     a6, a6, a13
    srli    a13, a15, 3
    xor     a6, a6, a13
    add     a10, a10, a6
    add     a10, a10, a11
    add     a10, a10, a12
    s32i    a10, a1, 160
    l32i    a6, a1, 136
    l32i    a13, a1, 104
    ssai    17
    src     a14, a8, a8
    ssai    19
    src     a3, a8, a8
    xor     a14, a14, a3
    srli    a3, a8, 10
    xor     a14, a14, a3
    ssai    7
    src     a7, a13, a13
    ssai    18
    src     a3, a13, a13
    xor     a7, a7, a3
    srli    a3, a13, 3
    xor     a7, a7, a3
    add     a14, a14, a7
    add     a14, a14, a6
    add     a14, a14, a15
    s32i    a14, a1, 164
    l32i    a7, a1, 140
    l32i    a3, a1, 108
    ssai    17
    src     a2, a10, a10
    ssai    19
    src     a9, a10, a10
    xor     a2, a2, a9
    srli    a9, a10, 10
    xor     a2, a2, a9
    ssai    7
    src     a5, a3, a3
    ssai    18
    src     a9, a3, a3
    xor     a5, a5, a9
    srli    a9, a3, 3
    xor     a5, a5, a9
    add     a2, a2, a5
    add     a2, a2, a7
    add     a2, a2, a13
    s32i    a2, a1, 168
    l32i    a5, a1, 144
    l32i    a9, a1, 112
    ssai    17
    src     a12, a14, a14
    ssai    19
    src     a8, a14, a14
    xor     a12, a12, a8
    srli    a8, a14, 10
    xor     a12, a12, a8
    ssai    7
    src     a11, a9, a9
    ssai    18
    src     a8, a9, a9
    xor     a11, a11, a8
    srli    a8, a9, 3
    xor     a11, a11, a8
    add     a12, a12, a11
    add     a12, a12, a5
    add     a12, a12, a3
    s32i    a12, a1, 172
    l32i    a11, a1, 148
    l32i    a8, a1, 116
    ssai    17
    src     a15, a2, a2
    ssai    19
    src     a10, a2, a2
    xor     a15, a15, a10
    srli    a10, a2, 10
    xor     a15, a15, a10
    ssai    7
    src     a6, a8, a8
    ssai    18
    src     a10, a8, a8
    xor     a6, a6, a10
    srli    a10, a8, 3
    xor     a6, a6, a10
    add     a15, a15, a6
    add     a15, a15, a11
    add     a15, a15, a9
    s32i    a15, a1, 176
    l32i    a6, a1, 152
    l32i    a10, a1, 120
    ssai    17
    src     a13, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a13, a13, a14
    srli    a14, a12, 10
    xor     a13, a13, a14
    ssai    7
    src     a7, a10, a10
    ssai    18
    src     a14, a10, a10
    xor     a7, a7, a14
    srli    a14, a10, 3
    xor     a7, a7, a14
    add     a13, a13, a7
    add     a13, a13, a6
    add     a13, a13, a8
    s32i    a13, a1, 180
    l32i    a7, a1, 156
    l32i    a14, a1, 124
    ssai    17
    src     a3, a15, a15
    ssai    19
    src     a2, a15, a15
    xor     a3, a3, a2
    srli    a2, a15, 10
    xor     a3, a3, a2
    ssai    7
    src     a5, a14, a14
    ssai    18
    src     a2, a14, a14
    xor     a5, a5, a2
    srli    a2, a14, 3
    xor     a5, a5, a2
    add     a3, a3, a5
    add     a3, a3, a7
    add     a3, a3, a10
    s32i    a3, a1, 184
    l32i    a5, a1, 160
    l32i    a2, a1, 128
    ssai    17
    src     a9, a13, a13
    ssai    19
    src     a12, a13, a13
    xor     a9, a9, a12
    srli    a12, a13, 10
    xor     a9, a9, a12
    ssai    7
    src     a11, a2, a2
    ssai    18
    src     a12, a2, a2
    xor     a11, a11, a12
    srli    a12, a2, 3
    xor     a11, a11, a12
    add     a9, a9, a11
    add     a9, a9, a5
    add     a9, a9, a14
    s32i    a9, a1, 188
    l32i    a11, a1, 164
    l32i    a12, a1, 132
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a15, a3, a3
    xor     a8, a8, a15
    srli    a15, a3, 10
    xor     a8, a8, a15
    ssai    7
    src     a6, a12, a12
    ssai    18
    src     a15, a12, a12
    xor     a6, a6, a15
    srli    a15, a12, 3
    xor     a6, a6, a15
    add     a8, a8, a6
    add     a8, a8, a11
    add     a8, a8, a2
    s32i    a8, a1, 192
    l32i    a6, a1, 168
    l32i    a15, a1, 136
    ssai    17
    src     a10, a9, a9
    ssai    19
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 10
    xor     a10, a10, a13
    ssai    7
    src     a7, a15, a15
    ssai    18
    src     a13, a15, a15
    xor     a7, a7, a13
    srli    a13, a15, 3
    xor     a7, a7, a13
    add     a10, a10, a7
    add     a10, a10, a6
    add     a10, a10, a12
    s32i    a10, a1, 196
    l32i    a7, a1, 172
    l32i    a13, a1, 140
    ssai    17
    src     a14, a8, a8
    ssai    19
    src     a3, a8, a8
    xor     a14, a14, a3
    srli    a3, a8, 10
    xor     a14, a14, a3
    ssai    7
    src     a5, a13, a13
    ssai    18
    src     a3, a13, a13
    xor     a5, a5, a3
    srli    a3, a13, 3
    xor     a5, a5, a3
    add     a14, a14, a5
    add     a14, a14, a7
    add     a14, a14, a15
    s32i    a14, a1, 200
    l32i    a5, a1, 176
    l32i    a3, a1, 144
    ssai    17
    src     a2, a10, a10
    ssai    19
    src     a9, a10, a10
    xor     a2, a2, a9
    srli    a9, a10, 10
    xor     a2, a2, a9
    ssai    7
    src     a11, a3, a3
    ssai    18
    src     a9, a3, a3
    xor     a11, a11, a9
    srli    a9, a3, 3
    xor     a11, a11, a9
    add     a2, a2, a11
    add     a2, a2, a5
    add     a2, a2, a13
    s32i    a2, a1, 204
    l32i    a11, a1, 180
    l32i    a9, a1, 148
    ssai    17
    src     a12, a14, a14
    ssai    19
    src     a8, a14, a14
    xor     a12, a12, a8
    srli    a8, a14, 10
    xor     a12, a12, a8
    ssai    7
    src     a6, a9, a9
    ssai    18
    src     a8, a9, a9
    xor     a6, a6, a8
    srli    a8, a9, 3
    xor     a6, a6, a8
    add     a12, a12, a6
    add     a12, a12, a11
    add     a12, a12, a3
    s32i    a12, a1, 208
    l32i    a6, a1, 184
    l32i    a8, a1, 152
    ssai    17
    src     a15, a2, a2
    ssai    19
    src     a10, a2, a2
    xor     a15, a15, a10
    srli    a10, a2, 10
    xor     a15, a15, a10
    ssai    7
    src     a7, a8, a8
    ssai    18
    src     a10, a8, a8
    xor     a7, a7, a10
    srli    a10, a8, 3
    xor     a7, a7, a10
    add     a15, a15, a7
    add     a15, a15, a6
    add     a15, a15, a9
    s32i    a15, a1, 212
    l32i    a7, a1, 188
    l32i    a10, a1, 156
    ssai    17
    src     a13, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a13, a13, a14
    srli    a14, a12, 10
    xor     a13, a13, a14
    ssai    7
    src     a5, a10, a10
    ssai    18
    src     a14, a10, a10
    xor     a5, a5, a14
    srli    a14, a10, 3
    xor     a5, a5, a14
    add     a13, a13, a5
    add     a13, a13, a7
    add     a13, a13, a8
    s32i    a13, a1, 216
    l32i    a5, a1, 192
    l32i    a14, a1, 160
    ssai    17
    src     a3, a15, a15
    ssai    19
    src     a2, a15, a15
    xor     a3, a3, a2
    srli    a2, a15, 10
    xor     a3, a3, a2
    ssai    7
    src     a11, a14, a14
    ssai    18
    src     a2, a14, a14
    xor     a11, a11, a2
    srli    a2, a14, 3
    xor     a11, a11, a2
    add     a3, a3, a11
    add     a3, a3, a5
    add     a3, a3, a10
    s32i    a3, a1, 220
    l32i    a11, a1, 196
    l32i    a2, a1, 164
    ssai    17
    src     a9, a13, a13
    ssai    19
    src     a12, a13, a13
    xor     a9, a9, a12
    srli    a12, a13, 10
    xor     a9, a9, a12
    ssai    7
    src     a6, a2, a2
    ssai    18
    src     a12, a2, a2
    xor     a6, a6, a12
    srli    a12, a2, 3
    xor     a6, a6, a12
    add     a9, a9, a6
    add     a9, a9, a11
    add     a9, a9, a14
    s32i    a9, a1, 224
    l32i    a6, a1, 200
    l32i    a12, a1, 168
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a15, a3, a3
    xor     a8, a8, a15
    srli    a15, a3, 10
    xor     a8, a8, a15
    ssai    7
    src     a7, a12, a12
    ssai    18
    src     a15, a12, a12
    xor     a7, a7, a15
    srli    a15, a12, 3
    xor     a7, a7, a15
    add     a8, a8, a7
    add     a8, a8, a6
    add     a8, a8, a2
    s32i    a8, a1, 228
    l32i    a7, a1, 204
    l32i    a15, a1, 172
    ssai    17
    src     a10, a9, a9
    ssai    19
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 10
    xor     a10, a10, a13
    ssai    7
    src     a5, a15, a15
    ssai    18
    src     a13, a15, a15
    xor     a5, a5, a13
    srli    a13, a15, 3
    xor     a5, a5, a13
    add     a10, a10, a5
    add     a10, a10, a7
    add     a10, a10, a12
    s32i    a10, a1, 232
    l32i    a5, a1, 208
    l32i    a13, a1, 176
    ssai    17
    src     a14, a8, a8
    ssai    19
    src     a3, a8, a8
    xor     a14, a14, a3
    srli    a3, a8, 10
    xor     a14, a14, a3
    ssai    7
    src     a11, a13, a13
    ssai    18
    src     a3, a13, a13
    xor     a11, a11, a3
    srli    a3, a13, 3
    xor     a11, a11, a3
    add     a14, a14, a11
    add     a14, a14, a5
    add     a14, a14, a15
    s32i    a14, a1, 236
    l32i    a11, a1, 212
    l32i    a3, a1, 180
    ssai    17
    src     a2, a10, a10
    ssai    19
    src     a9, a10, a10
    xor     a2, a2, a9
    srli    a9, a10, 10
    xor     a2, a2, a9
    ssai    7
    src     a6, a3, a3
    ssai    18
    src     a9, a3, a3
    xor     a6, a6, a9
    srli    a9, a3, 3
    xor     a6, a6, a9
    add     a2, a2, a6
    add     a2, a2, a11
    add     a2, a2, a13
    s32i    a2, a1, 240
    l32i    a6, a1, 216
    l32i    a9, a1, 184
    ssai    17
    src     a12, a14, a14
    ssai    19
    src     a8, a14, a14
    xor     a12, a12, a8
    srli    a8, a14, 10
    xor     a12, a12, a8
    ssai    7
    src     a7, a9, a9
    ssai    18
    src     a8, a9, a9
    xor     a7, a7, a8
    srli    a8, a9, 3
    xor     a7, a7, a8
    add     a12, a12, a7
    add     a12, a12, a6
    add     a12, a12, a3
    s32i    a12, a1, 244
    l32i    a7, a1, 220
    l32i    a8, a1, 188
    ssai    17
    src     a15, a2, a2
    ssai    19
    src     a10, a2, a2
    xor     a15, a15, a10
    srli    a10, a2, 10
    xor     a15, a15, a10
    ssai    7
    src     a5, a8, a8
    ssai    18
    src     a10, a8, a8
    xor     a5, a5, a10
    srli    a10, a8, 3
    xor     a5, a5, a10
    add     a15, a15, a5
    add     a15, a15, a7
    add     a15, a15, a9
    s32i    a15, a1, 248
    l32i    a5, a1, 224
    l32i    a10, a1, 192
    ssai    17
    src     a13, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a13, a13, a14
    srli    a14, a12, 10
    xor     a13, a13, a14
    ssai    7
    src     a11, a10, a10
    ssai    18
    src     a14, a10, a10
    xor     a11, a11, a14
    srli    a14, a10, 3
    xor     a11, a11, a14
    add     a13, a13, a11
    add     a13, a13, a5
    add     a13, a13, a8
    s32i    a13, a1, 252
    l32i    a2, a4, 20
    l32i    a3, a4, 24
    l32i    a5, a4, 28
    l32i    a6, a4, 32
    l32i    a7, a4, 36
    l32i    a8, a4, 40
    l32i    a9, a4, 44
    l32i    a10, a4, 48
    l32i    a11, a4, 52
    l32i    a12, a1, 12
    l32i    a13, a4, 56
    add     a11, a11, a12
    add     a2, a2, a11
    add     a7, a11, a13
    xor     a11, a8, a9
    l32r    a15, .Lsw_k3
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k4
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k5
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k6
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k7
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k8
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k9
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k10
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k11
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k12
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k13
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k14
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k15
    l32i    a4, a1, 64
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k16
    l32i    a4, a1, 68
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k17
    l32i    a4, a1, 72
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k18
    l32i    a4, a1, 76
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k19
    l32i    a4, a1, 80
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k20
    l32i    a4, a1, 84
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k21
    l32i    a4, a1, 88
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k22
    l32i    a4, a1, 92
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k23
    l32i    a4, a1, 96
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k24
    l32i    a4, a1, 100
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k25
    l32i    a4, a1, 104
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k26
    l32i    a4, a1, 108
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k27
    l32i    a4, a1, 112
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k28
    l32i    a4, a1, 116
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k29
    l32i    a4, a1, 120
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k30
    l32i    a4, a1, 124
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k31
    l32i    a4, a1, 128
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k32
    l32i    a4, a1, 132
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k33
    l32i    a4, a1, 136
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k34
    l32i    a4, a1, 140
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k35
    l32i    a4, a1, 144
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k36
    l32i    a4, a1, 148
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k37
    l32i    a4, a1, 152
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k38
    l32i    a4, a1, 156
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k39
    l32i    a4, a1, 160
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k40
    l32i    a4, a1, 164
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k41
    l32i    a4, a1, 168
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k42
    l32i    a4, a1, 172
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k43
    l32i    a4, a1, 176
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k44
    l32i    a4, a1, 180
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k45
    l32i    a4, a1, 184
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k46
    l32i    a4, a1, 188
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k47
    l32i    a4, a1, 192
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k48
    l32i    a4, a1, 196
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k49
    l32i    a4, a1, 200
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k50
    l32i    a4, a1, 204
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k51
    l32i    a4, a1, 208
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k52
    l32i    a4, a1, 212
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k53
    l32i    a4, a1, 216
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k54
    l32i    a4, a1, 220
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32r    a15, .Lsw_k55
    l32i    a4, a1, 224
    ssai    6
    src     a12, a7, a7
    ssai    11
    src     a13, a7, a7
    xor     a12, a12, a13
    ssai    25
    src     a13, a7, a7
    xor     a12, a12, a13
    add     a10, a10, a15
    add     a10, a10, a4
    add     a10, a10, a12
    xor     a13, a8, a9
    and     a13, a13, a7
    xor     a13, a13, a9
    add     a10, a10, a13
    add     a6, a6, a10
    xor     a13, a2, a3
    and     a12, a13, a11
    xor     a12, a12, a3
    add     a10, a10, a12
    ssai    2
    src     a4, a2, a2
    ssai    13
    src     a15, a2, a2
    xor     a4, a4, a15
    ssai    22
    src     a15, a2, a2
    xor     a4, a4, a15
    add     a10, a10, a4
    l32r    a15, .Lsw_k56
    l32i    a4, a1, 228
    ssai    6
    src     a12, a6, a6
    ssai    11
    src     a11, a6, a6
    xor     a12, a12, a11
    ssai    25
    src     a11, a6, a6
    xor     a12, a12, a11
    add     a9, a9, a15
    add     a9, a9, a4
    add     a9, a9, a12
    xor     a11, a7, a8
    and     a11, a11, a6
    xor     a11, a11, a8
    add     a9, a9, a11
    add     a5, a5, a9
    xor     a11, a10, a2
    and     a12, a11, a13
    xor     a12, a12, a2
    add     a9, a9, a12
    ssai    2
    src     a4, a10, a10
    ssai    13
    src     a15, a10, a10
    xor     a4, a4, a15
    ssai    22
    src     a15, a10, a10
    xor     a4, a4, a15
    add     a9, a9, a4
    l32r    a15, .Lsw_k57
    l32i    a4, a1, 232
    ssai    6
    src     a12, a5, a5
    ssai    11
    src     a13, a5, a5
    xor     a12, a12, a13
    ssai    25
    src     a13, a5, a5
    xor     a12, a12, a13
    add     a8, a8, a15
    add     a8, a8, a4
    add     a8, a8, a12
    xor     a13, a6, a7
    and     a13, a13, a5
    xor     a13, a13, a7
    add     a8, a8, a13
    add     a3, a3, a8
    xor     a13, a9, a10
    and     a12, a13, a11
    xor     a12, a12, a10
    add     a8, a8, a12
    ssai    2
    src     a4, a9, a9
    ssai    13
    src     a15, a9, a9
    xor     a4, a4, a15
    ssai    22
    src     a15, a9, a9
    xor     a4, a4, a15
    add     a8, a8, a4
    l32r    a15, .Lsw_k58
    l32i    a4, a1, 236
    ssai    6
    src     a12, a3, a3
    ssai    11
    src     a11, a3, a3
    xor     a12, a12, a11
    ssai    25
    src     a11, a3, a3
    xor     a12, a12, a11
    add     a7, a7, a15
    add     a7, a7, a4
    add     a7, a7, a12
    xor     a11, a5, a6
    and     a11, a11, a3
    xor     a11, a11, a6
    add     a7, a7, a11
    add     a2, a2, a7
    xor     a11, a8, a9
    and     a12, a11, a13
    xor     a12, a12, a9
    add     a7, a7, a12
    ssai    2
    src     a4, a8, a8
    ssai    13
    src     a15, a8, a8
    xor     a4, a4, a15
    ssai    22
    src     a15, a8, a8
    xor     a4, a4, a15
    add     a7, a7, a4
    l32r    a15, .Lsw_k59
    l32i    a4, a1, 240
    ssai    6
    src     a12, a2, a2
    ssai    11
    src     a13, a2, a2
    xor     a12, a12, a13
    ssai    25
    src     a13, a2, a2
    xor     a12, a12, a13
    add     a6, a6, a15
    add     a6, a6, a4
    add     a6, a6, a12
    xor     a13, a3, a5
    and     a13, a13, a2
    xor     a13, a13, a5
    add     a6, a6, a13
    add     a10, a10, a6
    xor     a13, a7, a8
    and     a12, a13, a11
    xor     a12, a12, a8
    add     a6, a6, a12
    ssai    2
    src     a4, a7, a7
    ssai    13
    src     a15, a7, a7
    xor     a4, a4, a15
    ssai    22
    src     a15, a7, a7
    xor     a4, a4, a15
    add     a6, a6, a4
    l32r    a15, .Lsw_k60
    l32i    a4, a1, 244
    ssai    6
    src     a12, a10, a10
    ssai    11
    src     a11, a10, a10
    xor     a12, a12, a11
    ssai    25
    src     a11, a10, a10
    xor     a12, a12, a11
    add     a5, a5, a15
    add     a5, a5, a4
    add     a5, a5, a12
    xor     a11, a2, a3
    and     a11, a11, a10
    xor     a11, a11, a3
    add     a5, a5, a11
    add     a9, a9, a5
    xor     a11, a6, a7
    and     a12, a11, a13
    xor     a12, a12, a7
    add     a5, a5, a12
    ssai    2
    src     a4, a6, a6
    ssai    13
    src     a15, a6, a6
    xor     a4, a4, a15
    ssai    22
    src     a15, a6, a6
    xor     a4, a4, a15
    add     a5, a5, a4
    l32r    a15, .Lsw_k61
    l32i    a4, a1, 248
    ssai    6
    src     a12, a9, a9
    ssai    11
    src     a13, a9, a9
    xor     a12, a12, a13
    ssai    25
    src     a13, a9, a9
    xor     a12, a12, a13
    add     a3, a3, a15
    add     a3, a3, a4
    add     a3, a3, a12
    xor     a13, a10, a2
    and     a13, a13, a9
    xor     a13, a13, a2
    add     a3, a3, a13
    add     a8, a8, a3
    xor     a13, a5, a6
    and     a12, a13, a11
    xor     a12, a12, a6
    add     a3, a3, a12
    ssai    2
    src     a4, a5, a5
    ssai    13
    src     a15, a5, a5
    xor     a4, a4, a15
    ssai    22
    src     a15, a5, a5
    xor     a4, a4, a15
    add     a3, a3, a4
    l32r    a15, .Lsw_k62
    l32i    a4, a1, 252
    ssai    6
    src     a12, a8, a8
    ssai    11
    src     a11, a8, a8
    xor     a12, a12, a11
    ssai    25
    src     a11, a8, a8
    xor     a12, a12, a11
    add     a2, a2, a15
    add     a2, a2, a4
    add     a2, a2, a12
    xor     a11, a9, a10
    and     a11, a11, a8
    xor     a11, a11, a10
    add     a2, a2, a11
    add     a7, a7, a2
    xor     a11, a3, a5
    and     a12, a11, a13
    xor     a12, a12, a5
    add     a2, a2, a12
    ssai    2
    src     a4, a3, a3
    ssai    13
    src     a15, a3, a3
    xor     a4, a4, a15
    ssai    22
    src     a15, a3, a3
    xor     a4, a4, a15
    add     a2, a2, a4
    l32i    a12, a1, 256
    l32i    a13, a12, 0
    add     a2, a2, a13
    s32i    a2, a1, 0
    l32i    a15, a12, 4
    add     a3, a3, a15
    s32i    a3, a1, 4
    l32i    a13, a12, 8
    add     a5, a5, a13
    s32i    a5, a1, 8
    l32i    a15, a12, 12
    add     a6, a6, a15
    s32i    a6, a1, 12
    l32i    a13, a12, 16
    add     a7, a7, a13
    s32i    a7, a1, 16
    l32i    a15, a12, 20
    add     a8, a8, a15
    s32i    a8, a1, 20
    l32i    a13, a12, 24
    add     a9, a9, a13
    s32i    a9, a1, 24
    l32i    a15, a12, 28
    add     a10, a10, a15
    s32i    a10, a1, 28
    ssai    7
    src     a4, a3, a3
    ssai    18
    src     a12, a3, a3
    xor     a4, a4, a12
    srli    a12, a3, 3
    xor     a4, a4, a12
    add     a4, a4, a2
    s32i    a4, a1, 64
    ssai    7
    src     a13, a5, a5
    ssai    18
    src     a15, a5, a5
    xor     a13, a13, a15
    srli    a15, a5, 3
    xor     a13, a13, a15
    add     a13, a13, a3
    l32r    a14, .Lsw_k63
    add     a13, a13, a14
    s32i    a13, a1, 68
    ssai    17
    src     a11, a4, a4
    ssai    19
    src     a14, a4, a4
    xor     a11, a11, a14
    srli    a14, a4, 10
    xor     a11, a11, a14
    ssai    7
    src     a12, a6, a6
    ssai    18
    src     a14, a6, a6
    xor     a12, a12, a14
    srli    a14, a6, 3
    xor     a12, a12, a14
    add     a11, a11, a12
    add     a11, a11, a5
    s32i    a11, a1, 72
    ssai    17
    src     a15, a13, a13
    ssai    19
    src     a14, a13, a13
    xor     a15, a15, a14
    srli    a14, a13, 10
    xor     a15, a15, a14
    ssai    7
    src     a12, a7, a7
    ssai    18
    src     a14, a7, a7
    xor     a12, a12, a14
    srli    a14, a7, 3
    xor     a12, a12, a14
    add     a15, a15, a12
    add     a15, a15, a6
    s32i    a15, a1, 76
    ssai    17
    src     a12, a11, a11
    ssai    19
    src     a9, a11, a11
    xor     a12, a12, a9
    srli    a9, a11, 10
    xor     a12, a12, a9
    ssai    7
    src     a14, a8, a8
    ssai    18
    src     a9, a8, a8
    xor     a14, a14, a9
    srli    a9, a8, 3
    xor     a14, a14, a9
    add     a12, a12, a14
    add     a12, a12, a7
    s32i    a12, a1, 80
    l32i    a14, a1, 24
    ssai    17
    src     a9, a15, a15
    ssai    19
    src     a2, a15, a15
    xor     a9, a9, a2
    srli    a2, a15, 10
    xor     a9, a9, a2
    ssai    7
    src     a10, a14, a14
    ssai    18
    src     a2, a14, a14
    xor     a10, a10, a2
    srli    a2, a14, 3
    xor     a10, a10, a2
    add     a9, a9, a10
    add     a9, a9, a8
    s32i    a9, a1, 84
    l32i    a10, a1, 28
    ssai    17
    src     a2, a12, a12
    ssai    19
    src     a4, a12, a12
    xor     a2, a2, a4
    srli    a4, a12, 10
    xor     a2, a2, a4
    ssai    7
    src     a3, a10, a10
    ssai    18
    src     a4, a10, a10
    xor     a3, a3, a4
    srli    a4, a10, 3
    xor     a3, a3, a4
    add     a2, a2, a3
    add     a2, a2, a14
    addmi   a2, a2, 256
    s32i    a2, a1, 88
    l32i    a3, a1, 64
    ssai    17
    src     a4, a9, a9
    ssai    19
    src     a13, a9, a9
    xor     a4, a4, a13
    srli    a13, a9, 10
    xor     a4, a4, a13
    add     a4, a4, a3
    add     a4, a4, a10
    l32r    a5, .Lsw_k0
    add     a4, a4, a5
    s32i    a4, a1, 92
    l32i    a5, a1, 68
    ssai    17
    src     a13, a2, a2
    ssai    19
    src     a11, a2, a2
    xor     a13, a13, a11
    srli    a11, a2, 10
    xor     a13, a13, a11
    add     a13, a13, a5
    l32r    a6, .Lsw_k1
    add     a13, a13, a6
    s32i    a13, a1, 96
    l32i    a6, a1, 72
    ssai    17
    src     a11, a4, a4
    ssai    19
    src     a15, a4, a4
    xor     a11, a11, a15
    srli    a15, a4, 10
    xor     a11, a11, a15
    add     a11, a11, a6
    s32i    a11, a1, 100
    l32i    a7, a1, 76
    ssai    17
    src     a15, a13, a13
    ssai    19
    src     a12, a13, a13
    xor     a15, a15, a12
    srli    a12, a13, 10
    xor     a15, a15, a12
    add     a15, a15, a7
    s32i    a15, a1, 104
    l32i    a8, a1, 80
    ssai    17
    src     a12, a11, a11
    ssai    19
    src     a9, a11, a11
    xor     a12, a12, a9
    srli    a9, a11, 10
    xor     a12, a12, a9
    add     a12, a12, a8
    s32i    a12, a1, 108
    l32i    a14, a1, 84
    ssai    17
    src     a9, a15, a15
    ssai    19
    src     a3, a15, a15
    xor     a9, a9, a3
    srli    a3, a15, 10
    xor     a9, a9, a3
    add     a9, a9, a14
    s32i    a9, a1, 112
    ssai    17
    src     a10, a12, a12
    ssai    19
    src     a5, a12, a12
    xor     a10, a10, a5
    srli    a5, a12, 10
    xor     a10, a10, a5
    add     a10, a10, a2
    s32i    a10, a1, 116
    ssai    17
    src     a3, a9, a9
    ssai    19
    src     a6, a9, a9
    xor     a3, a3, a6
    srli    a6, a9, 10
    xor     a3, a3, a6
    add     a3, a3, a4
    l32r    a5, .Lsw_k64
    add     a3, a3, a5
    s32i    a3, a1, 120
    l32i    a5, a1, 64
    ssai    17
    src     a6, a10, a10
    ssai    19
    src     a11, a10, a10
    xor     a6, a6, a11
    srli    a11, a10, 10
    xor     a6, a6, a11
    ssai    7
    src     a7, a5, a5
    ssai    18
    src     a11, a5, a5
    xor     a7, a7, a11
    srli    a11, a5, 3
    xor     a7, a7, a11
    add     a6, a6, a7
    add     a6, a6, a13
    addmi   a6, a6, 256
    s32i    a6, a1, 124
    l32i    a7, a1, 100
    l32i    a11, a1, 68
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a14, a3, a3
    xor     a8, a8, a14
    srli    a14, a3, 10
    xor     a8, a8, a14
    ssai    7
    src     a15, a11, a11
    ssai    18
    src     a14, a11, a11
    xor     a15, a15, a14
    srli    a14, a11, 3
    xor     a15, a15, a14
    add     a8, a8, a15
    add     a8, a8, a7
    add     a8, a8, a5
    s32i    a8, a1, 128
    l32i    a15, a1, 104
    l32i    a14, a1, 72
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a9, a6, a6
    xor     a12, a12, a9
    srli    a9, a6, 10
    xor     a12, a12, a9
    ssai    7
    src     a2, a14, a14
    ssai    18
    src     a9, a14, a14
    xor     a2, a2, a9
    srli    a9, a14, 3
    xor     a2, a2, a9
    add     a12, a12, a2
    add     a12, a12, a15
    add     a12, a12, a11
    s32i    a12, a1, 132
    l32i    a2, a1, 108
    l32i    a9, a1, 76
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a13, a8, a8
    xor     a4, a4, a13
    srli    a13, a8, 10
    xor     a4, a4, a13
    ssai    7
    src     a10, a9, a9
    ssai    18
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 3
    xor     a10, a10, a13
    add     a4, a4, a10
    add     a4, a4, a2
    add     a4, a4, a14
    s32i    a4, a1, 136
    l32i    a10, a1, 112
    l32i    a13, a1, 80
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a7, a12, a12
    xor     a3, a3, a7
    srli    a7, a12, 10
    xor     a3, a3, a7
    ssai    7
    src     a5, a13, a13
    ssai    18
    src     a7, a13, a13
    xor     a5, a5, a7
    srli    a7, a13, 3
    xor     a5, a5, a7
    add     a3, a3, a5
    add     a3, a3, a10
    add     a3, a3, a9
    s32i    a3, a1, 140
    l32i    a5, a1, 116
    l32i    a7, a1, 84
    ssai    17
    src     a6, a4, a4
    ssai    19
    src     a15, a4, a4
    xor     a6, a6, a15
    srli    a15, a4, 10
    xor     a6, a6, a15
    ssai    7
    src     a11, a7, a7
    ssai    18
    src     a15, a7, a7
    xor     a11, a11, a15
    srli    a15, a7, 3
    xor     a11, a11, a15
    add     a6, a6, a11
    add     a6, a6, a5
    add     a6, a6, a13
    s32i    a6, a1, 144
    l32i    a11, a1, 120
    l32i    a15, a1, 88
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a2, a3, a3
    xor     a8, a8, a2
    srli    a2, a3, 10
    xor     a8, a8, a2
    ssai    7
    src     a14, a15, a15
    ssai    18
    src     a2, a15, a15
    xor     a14, a14, a2
    srli    a2, a15, 3
    xor     a14, a14, a2
    add     a8, a8, a14
    add     a8, a8, a11
    add     a8, a8, a7
    s32i    a8, a1, 148
    l32i    a14, a1, 124
    l32i    a2, a1, 92
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a10, a6, a6
    xor     a12, a12, a10
    srli    a10, a6, 10
    xor     a12, a12, a10
    ssai    7
    src     a9, a2, a2
    ssai    18
    src     a10, a2, a2
    xor     a9, a9, a10
    srli    a10, a2, 3
    xor     a9, a9, a10
    add     a12, a12, a9
    add     a12, a12, a14
    add     a12, a12, a15
    s32i    a12, a1, 152
    l32i    a9, a1, 128
    l32i    a10, a1, 96
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a5, a8, a8
    xor     a4, a4, a5
    srli    a5, a8, 10
    xor     a4, a4, a5
    ssai    7
    src     a13, a10, a10
    ssai    18
    src     a5, a10, a10
    xor     a13, a13, a5
    srli    a5, a10, 3
    xor     a13, a13, a5
    add     a4, a4, a13
    add     a4, a4, a9
    add     a4, a4, a2
    s32i    a4, a1, 156
    l32i    a13, a1, 132
    l32i    a5, a1, 100
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a11, a12, a12
    xor     a3, a3, a11
    srli    a11, a12, 10
    xor     a3, a3, a11
    ssai    7
    src     a7, a5, a5
    ssai    18
    src     a11, a5, a5
    xor     a7, a7, a11
    srli    a11, a5, 3
    xor     a7, a7, a11
    add     a3, a3, a7
    add     a3, a3, a13
    add     a3, a3, a10
    s32i    a3, a1, 160
    l32i    a7, a1, 136
    l32i    a11, a1, 104
    ssai    17
    src     a6, a4, a4
    ssai    19
    src     a14, a4, a4
    xor     a6, a6, a14
    srli    a14, a4, 10
    xor     a6, a6, a14
    ssai    7
    src     a15, a11, a11
    ssai    18
    src     a14, a11, a11
    xor     a15, a15, a14
    srli    a14, a11, 3
    xor     a15, a15, a14
    add     a6, a6, a15
    add     a6, a6, a7
    add     a6, a6, a5
    s32i    a6, a1, 164
    l32i    a15, a1, 140
    l32i    a14, a1, 108
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a9, a3, a3
    xor     a8, a8, a9
    srli    a9, a3, 10
    xor     a8, a8, a9
    ssai    7
    src     a2, a14, a14
    ssai    18
    src     a9, a14, a14
    xor     a2, a2, a9
    srli    a9, a14, 3
    xor     a2, a2, a9
    add     a8, a8, a2
    add     a8, a8, a15
    add     a8, a8, a11
    s32i    a8, a1, 168
    l32i    a2, a1, 144
    l32i    a9, a1, 112
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a13, a6, a6
    xor     a12, a12, a13
    srli    a13, a6, 10
    xor     a12, a12, a13
    ssai    7
    src     a10, a9, a9
    ssai    18
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 3
    xor     a10, a10, a13
    add     a12, a12, a10
    add     a12, a12, a2
    add     a12, a12, a14
    s32i    a12, a1, 172
    l32i    a10, a1, 148
    l32i    a13, a1, 116
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a7, a8, a8
    xor     a4, a4, a7
    srli    a7, a8, 10
    xor     a4, a4, a7
    ssai    7
    src     a5, a13, a13
    ssai    18
    src     a7, a13, a13
    xor     a5, a5, a7
    srli    a7, a13, 3
    xor     a5, a5, a7
    add     a4, a4, a5
    add     a4, a4, a10
    add     a4, a4, a9
    s32i    a4, a1, 176
    l32i    a5, a1, 152
    l32i    a7, a1, 120
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a15, a12, a12
    xor     a3, a3, a15
    srli    a15, a12, 10
    xor     a3, a3, a15
    ssai    7
    src     a11, a7, a7
    ssai    18
    src     a15, a7, a7
    xor     a11, a11, a15
    srli    a15, a7, 3
    xor     a11, a11, a15
    add     a3, a3, a11
    add     a3, a3, a5
    add     a3, a3, a13
    s32i    a3, a1, 180
    l32i    a11, a1, 156
    l32i    a15, a1, 124
    ssai    17
    src     a6, a4, a4
    ssai    19
    src     a2, a4, a4
    xor     a6, a6, a2
    srli    a2, a4, 10
    xor     a6, a6, a2
    ssai    7
    src     a14, a15, a15
    ssai    18
    src     a2, a15, a15
    xor     a14, a14, a2
    srli    a2, a15, 3
    xor     a14, a14, a2
    add     a6, a6, a14
    add     a6, a6, a11
    add     a6, a6, a7
    s32i    a6, a1, 184
    l32i    a14, a1, 160
    l32i    a2, a1, 128
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a10, a3, a3
    xor     a8, a8, a10
    srli    a10, a3, 10
    xor     a8, a8, a10
    ssai    7
    src     a9, a2, a2
    ssai    18
    src     a10, a2, a2
    xor     a9, a9, a10
    srli    a10, a2, 3
    xor     a9, a9, a10
    add     a8, a8, a9
    add     a8, a8, a14
    add     a8, a8, a15
    s32i    a8, a1, 188
    l32i    a9, a1, 164
    l32i    a10, a1, 132
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a5, a6, a6
    xor     a12, a12, a5
    srli    a5, a6, 10
    xor     a12, a12, a5
    ssai    7
    src     a13, a10, a10
    ssai    18
    src     a5, a10, a10
    xor     a13, a13, a5
    srli    a5, a10, 3
    xor     a13, a13, a5
    add     a12, a12, a13
    add     a12, a12, a9
    add     a12, a12, a2
    s32i    a12, a1, 192
    l32i    a13, a1, 168
    l32i    a5, a1, 136
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a11, a8, a8
    xor     a4, a4, a11
    srli    a11, a8, 10
    xor     a4, a4, a11
    ssai    7
    src     a7, a5, a5
    ssai    18
    src     a11, a5, a5
    xor     a7, a7, a11
    srli    a11, a5, 3
    xor     a7, a7, a11
    add     a4, a4, a7
    add     a4, a4, a13
    add     a4, a4, a10
    s32i    a4, a1, 196
    l32i    a7, a1, 172
    l32i    a11, a1, 140
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a14, a12, a12
    xor     a3, a3, a14
    srli    a14, a12, 10
    xor     a3, a3, a14
    ssai    7
    src     a15, a11, a11
    ssai    18
    src     a14, a11, a11
    xor     a15, a15, a14
    srli    a14, a11, 3
    xor     a15, a15, a14
    add     a3, a3, a15
    add     a3, a3, a7
    add     a3, a3, a5
    s32i    a3, a1, 200
    l32i    a15, a1, 176
    l32i    a14, a1, 144
    ssai    17
    src     a6, a4, a4
    ssai    19
    src     a9, a4, a4
    xor     a6, a6, a9
    srli    a9, a4, 10
    xor     a6, a6, a9
    ssai    7
    src     a2, a14, a14
    ssai    18
    src     a9, a14, a14
    xor     a2, a2, a9
    srli    a9, a14, 3
    xor     a2, a2, a9
    add     a6, a6, a2
    add     a6, a6, a15
    add     a6, a6, a11
    s32i    a6, a1, 204
    l32i    a2, a1, 180
    l32i    a9, a1, 148
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a13, a3, a3
    xor     a8, a8, a13
    srli    a13, a3, 10
    xor     a8, a8, a13
    ssai    7
    src     a10, a9, a9
    ssai    18
    src     a13, a9, a9
    xor     a10, a10, a13
    srli    a13, a9, 3
    xor     a10, a10, a13
    add     a8, a8, a10
    add     a8, a8, a2
    add     a8, a8, a14
    s32i    a8, a1, 208
    l32i    a10, a1, 184
    l32i    a13, a1, 152
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a7, a6, a6
    xor     a12, a12, a7
    srli    a7, a6, 10
    xor     a12, a12, a7
    ssai    7
    src     a5, a13, a13
    ssai    18
    src     a7, a13, a13
    xor     a5, a5, a7
    srli    a7, a13, 3
    xor     a5, a5, a7
    add     a12, a12, a5
    add     a12, a12, a10
    add     a12, a12, a9
    s32i    a12, a1, 212
    l32i    a5, a1, 188
    l32i    a7, a1, 156
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a15, a8, a8
    xor     a4, a4, a15
    srli    a15, a8, 10
    xor     a4, a4, a15
    ssai    7
    src     a11, a7, a7
    ssai    18
    src     a15, a7, a7
    xor     a11, a11, a15
    srli    a15, a7, 3
    xor     a11, a11, a15
    add     a4, a4, a11
    add     a4, a4, a5
    add     a4, a4, a13
    s32i    a4, a1, 216
    l32i    a11, a1, 192
    l32i    a15, a1, 160
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a2, a12, a12
    xor     a3, a3, a2
    srli    a2, a12, 10
    xor     a3, a3, a2
    ssai    7
    src     a14, a15, a15
    ssai    18
    src     a2, a15, a15
    xor     a14, a14, a2
    srli    a2, a15, 3
    xor     a14, a14, a2
    add     a3, a3, a14
    add     a3, a3, a11
    add     a3, a3, a7
    s32i    a3, a1, 220
    l32i    a14, a1, 196
    l32i    a2, a1, 164
    ssai    17
    src     a6, a4, a4
    ssai    19
    src     a10, a4, a4
    xor     a6, a6, a10
    srli    a10, a4, 10
    xor     a6, a6, a10
    ssai    7
    src     a9, a2, a2
    ssai    18
    src     a10, a2, a2
    xor     a9, a9, a10
    srli    a10, a2, 3
    xor     a9, a9, a10
    add     a6, a6, a9
    add     a6, a6, a14
    add     a6, a6, a15
    s32i    a6, a1, 224
    l32i    a9, a1, 200
    l32i    a10, a1, 168
    ssai    17
    src     a8, a3, a3
    ssai    19
    src     a5, a3, a3
    xor     a8, a8, a5
    srli    a5, a3, 10
    xor     a8, a8, a5
    ssai    7
    src     a13, a10, a10
    ssai    18
    src     a5, a10, a10
    xor     a13, a13, a5
    srli    a5, a10, 3
    xor     a13, a13, a5
    add     a8, a8, a13
    add     a8, a8, a9
    add     a8, a8, a2
    s32i    a8, a1, 228
    l32i    a13, a1, 204
    l32i    a5, a1, 172
    ssai    17
    src     a12, a6, a6
    ssai    19
    src     a11, a6, a6
    xor     a12, a12, a11
    srli    a11, a6, 10
    xor     a12, a12, a11
    ssai    7
    src     a7, a5, a5
    ssai    18
    src     a11, a5, a5
    xor     a7, a7, a11
    srli    a11, a5, 3
    xor     a7, a7, a11
    add     a12, a12, a7
    add     a12, a12, a13
    add     a12, a12, a10
    s32i    a12, a1, 232
    l32i    a7, a1, 208
    l32i    a11, a1, 176
    ssai    17
    src     a4, a8, a8
    ssai    19
    src     a14, a8, a8
    xor     a4, a4, a14
    srli    a14, a8, 10
    xor     a4, a4, a14
    ssai    7
    src     a15, a11, a11
    ssai    18
    src     a14, a11, a11
    xor     a15, a15, a14
    srli    a14, a11, 3
    xor     a15, a15, a14
    add     a4, a4, a15
    add     a4, a4, a7
    add     a4, a4, a5
    s32i    a4, a1, 236
    l32i    a15, a1, 212
    l32i    a14, a1, 180
    ssai    17
    src     a3, a12, a12
    ssai    19
    src     a9, a12, a12
    xor     a3, a3, a9
    srli    a9, a12, 10
    xor     a3, a3, a9
    ssai    7
    src     a2, a14, a14
    ssai    18
    src     a9, a14, a14
    xor     a2, a2, a9
    srli    a9, a14, 3
    xor     a2, a2, a9
    add     a3, a3, a2
    add     a3, a3, a15
    add     a3, a3, a11
    s32i    a3, a1, 240
    l32i    a10, a1, 0
    l32r    a11, .Lsw_k65
    l32r    a12, .Lsw_k66
    add     a2, a10, a11
    add     a6, a10, a12
    l32r    a3, .Lsw_k67
    l32r    a4, .Lsw_k68
    l32r    a5, .Lsw_k69
    l32r    a7, .Lsw_k70
    l32r    a8, .Lsw_k71
    l32r    a9, .Lsw_k72
    l32r    a10, .Lsw_k73
    l32r    a14, .Lsw_k74
    l32i    a13, a1, 4
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k75
    l32i    a13, a1, 8
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k76
    l32i    a13, a1, 12
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k77
    l32i    a13, a1, 16
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k4
    l32i    a13, a1, 20
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k5
    l32i    a13, a1, 24
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k6
    l32i    a13, a1, 28
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k78
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k8
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k9
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k10
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k11
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k12
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k13
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k79
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k15
    l32i    a13, a1, 64
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k16
    l32i    a13, a1, 68
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k17
    l32i    a13, a1, 72
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k18
    l32i    a13, a1, 76
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k19
    l32i    a13, a1, 80
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k20
    l32i    a13, a1, 84
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k21
    l32i    a13, a1, 88
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k22
    l32i    a13, a1, 92
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k23
    l32i    a13, a1, 96
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k24
    l32i    a13, a1, 100
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k25
    l32i    a13, a1, 104
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k26
    l32i    a13, a1, 108
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k27
    l32i    a13, a1, 112
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k28
    l32i    a13, a1, 116
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k29
    l32i    a13, a1, 120
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k30
    l32i    a13, a1, 124
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k31
    l32i    a13, a1, 128
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k32
    l32i    a13, a1, 132
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k33
    l32i    a13, a1, 136
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k34
    l32i    a13, a1, 140
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k35
    l32i    a13, a1, 144
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k36
    l32i    a13, a1, 148
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k37
    l32i    a13, a1, 152
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k38
    l32i    a13, a1, 156
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k39
    l32i    a13, a1, 160
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k40
    l32i    a13, a1, 164
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k41
    l32i    a13, a1, 168
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k42
    l32i    a13, a1, 172
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k43
    l32i    a13, a1, 176
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k44
    l32i    a13, a1, 180
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k45
    l32i    a13, a1, 184
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k46
    l32i    a13, a1, 188
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k47
    l32i    a13, a1, 192
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k48
    l32i    a13, a1, 196
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    xor     a12, a2, a3
    and     a11, a12, a10
    xor     a11, a11, a3
    add     a9, a9, a11
    ssai    2
    src     a13, a2, a2
    ssai    13
    src     a14, a2, a2
    xor     a13, a13, a14
    ssai    22
    src     a14, a2, a2
    xor     a13, a13, a14
    add     a9, a9, a13
    l32r    a14, .Lsw_k49
    l32i    a13, a1, 200
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a10, a5, a5
    xor     a11, a11, a10
    ssai    25
    src     a10, a5, a5
    xor     a11, a11, a10
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a10, a6, a7
    and     a10, a10, a5
    xor     a10, a10, a7
    add     a8, a8, a10
    add     a4, a4, a8
    xor     a10, a9, a2
    and     a11, a10, a12
    xor     a11, a11, a2
    add     a8, a8, a11
    ssai    2
    src     a13, a9, a9
    ssai    13
    src     a14, a9, a9
    xor     a13, a13, a14
    ssai    22
    src     a14, a9, a9
    xor     a13, a13, a14
    add     a8, a8, a13
    l32r    a14, .Lsw_k50
    l32i    a13, a1, 204
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    xor     a12, a8, a9
    and     a11, a12, a10
    xor     a11, a11, a9
    add     a7, a7, a11
    ssai    2
    src     a13, a8, a8
    ssai    13
    src     a14, a8, a8
    xor     a13, a13, a14
    ssai    22
    src     a14, a8, a8
    xor     a13, a13, a14
    add     a7, a7, a13
    l32r    a14, .Lsw_k51
    l32i    a13, a1, 208
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a10, a3, a3
    xor     a11, a11, a10
    ssai    25
    src     a10, a3, a3
    xor     a11, a11, a10
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a10, a4, a5
    and     a10, a10, a3
    xor     a10, a10, a5
    add     a6, a6, a10
    add     a2, a2, a6
    xor     a10, a7, a8
    and     a11, a10, a12
    xor     a11, a11, a8
    add     a6, a6, a11
    ssai    2
    src     a13, a7, a7
    ssai    13
    src     a14, a7, a7
    xor     a13, a13, a14
    ssai    22
    src     a14, a7, a7
    xor     a13, a13, a14
    add     a6, a6, a13
    l32r    a14, .Lsw_k52
    l32i    a13, a1, 212
    ssai    6
    src     a11, a2, a2
    ssai    11
    src     a12, a2, a2
    xor     a11, a11, a12
    ssai    25
    src     a12, a2, a2
    xor     a11, a11, a12
    add     a5, a5, a14
    add     a5, a5, a13
    add     a5, a5, a11
    xor     a12, a3, a4
    and     a12, a12, a2
    xor     a12, a12, a4
    add     a5, a5, a12
    add     a9, a9, a5
    xor     a12, a6, a7
    and     a11, a12, a10
    xor     a11, a11, a7
    add     a5, a5, a11
    ssai    2
    src     a13, a6, a6
    ssai    13
    src     a14, a6, a6
    xor     a13, a13, a14
    ssai    22
    src     a14, a6, a6
    xor     a13, a13, a14
    add     a5, a5, a13
    l32r    a14, .Lsw_k53
    l32i    a13, a1, 216
    ssai    6
    src     a11, a9, a9
    ssai    11
    src     a10, a9, a9
    xor     a11, a11, a10
    ssai    25
    src     a10, a9, a9
    xor     a11, a11, a10
    add     a4, a4, a14
    add     a4, a4, a13
    add     a4, a4, a11
    xor     a10, a2, a3
    and     a10, a10, a9
    xor     a10, a10, a3
    add     a4, a4, a10
    add     a8, a8, a4
    xor     a10, a5, a6
    and     a11, a10, a12
    xor     a11, a11, a6
    add     a4, a4, a11
    ssai    2
    src     a13, a5, a5
    ssai    13
    src     a14, a5, a5
    xor     a13, a13, a14
    ssai    22
    src     a14, a5, a5
    xor     a13, a13, a14
    add     a4, a4, a13
    l32r    a14, .Lsw_k54
    l32i    a13, a1, 220
    ssai    6
    src     a11, a8, a8
    ssai    11
    src     a12, a8, a8
    xor     a11, a11, a12
    ssai    25
    src     a12, a8, a8
    xor     a11, a11, a12
    add     a3, a3, a14
    add     a3, a3, a13
    add     a3, a3, a11
    xor     a12, a9, a2
    and     a12, a12, a8
    xor     a12, a12, a2
    add     a3, a3, a12
    add     a7, a7, a3
    xor     a12, a4, a5
    and     a11, a12, a10
    xor     a11, a11, a5
    add     a3, a3, a11
    ssai    2
    src     a13, a4, a4
    ssai    13
    src     a14, a4, a4
    xor     a13, a13, a14
    ssai    22
    src     a14, a4, a4
    xor     a13, a13, a14
    add     a3, a3, a13
    l32r    a14, .Lsw_k55
    l32i    a13, a1, 224
    ssai    6
    src     a11, a7, a7
    ssai    11
    src     a10, a7, a7
    xor     a11, a11, a10
    ssai    25
    src     a10, a7, a7
    xor     a11, a11, a10
    add     a2, a2, a14
    add     a2, a2, a13
    add     a2, a2, a11
    xor     a10, a8, a9
    and     a10, a10, a7
    xor     a10, a10, a9
    add     a2, a2, a10
    add     a6, a6, a2
    xor     a10, a3, a4
    and     a11, a10, a12
    xor     a11, a11, a4
    add     a2, a2, a11
    ssai    2
    src     a13, a3, a3
    ssai    13
    src     a14, a3, a3
    xor     a13, a13, a14
    ssai    22
    src     a14, a3, a3
    xor     a13, a13, a14
    add     a2, a2, a13
    l32r    a14, .Lsw_k56
    l32i    a13, a1, 228
    ssai    6
    src     a11, a6, a6
    ssai    11
    src     a12, a6, a6
    xor     a11, a11, a12
    ssai    25
    src     a12, a6, a6
    xor     a11, a11, a12
    add     a9, a9, a14
    add     a9, a9, a13
    add     a9, a9, a11
    xor     a12, a7, a8
    and     a12, a12, a6
    xor     a12, a12, a8
    add     a9, a9, a12
    add     a5, a5, a9
    l32r    a14, .Lsw_k57
    l32i    a13, a1, 232
    ssai    6
    src     a11, a5, a5
    ssai    11
    src     a12, a5, a5
    xor     a11, a11, a12
    ssai    25
    src     a12, a5, a5
    xor     a11, a11, a12
    add     a8, a8, a14
    add     a8, a8, a13
    add     a8, a8, a11
    xor     a12, a6, a7
    and     a12, a12, a5
    xor     a12, a12, a7
    add     a8, a8, a12
    add     a4, a4, a8
    l32r    a14, .Lsw_k58
    l32i    a13, a1, 236
    ssai    6
    src     a11, a4, a4
    ssai    11
    src     a12, a4, a4
    xor     a11, a11, a12
    ssai    25
    src     a12, a4, a4
    xor     a11, a11, a12
    add     a7, a7, a14
    add     a7, a7, a13
    add     a7, a7, a11
    xor     a12, a5, a6
    and     a12, a12, a4
    xor     a12, a12, a6
    add     a7, a7, a12
    add     a3, a3, a7
    l32r    a14, .Lsw_k59
    l32i    a13, a1, 240
    ssai    6
    src     a11, a3, a3
    ssai    11
    src     a12, a3, a3
    xor     a11, a11, a12
    ssai    25
    src     a12, a3, a3
    xor     a11, a11, a12
    add     a6, a6, a14
    add     a6, a6, a13
    add     a6, a6, a11
    xor     a12, a4, a5
    and     a12, a12, a3
    xor     a12, a12, a5
    add     a6, a6, a12
    add     a2, a2, a6
    extui   a11, a2, 0, 16
    l32r    a12, .Lsw_k80
    movi.n  a2, 0
    bne     a11, a12, .Lsw_pf_out
    movi.n  a2, 1
.Lsw_pf_out:
    retw.n
    .size   nerd_sha256d_prefilter, .-nerd_sha256d_prefilter
)");

#endif  // CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S3
