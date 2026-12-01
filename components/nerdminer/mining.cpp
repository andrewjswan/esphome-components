#include "mining.h"
#include "monitor.h"
#include "nerdminer.h"
#include "stratum.h"
#include "timeconst.h"
#include "utils.h"

#include <atomic>
#include <cstring>
#include <deque>
#include <mutex>

#include <lwip/netdb.h>
#include <lwip/sockets.h>

#include <esp_random.h>

#include "sha256_plus.h"
#if defined(CONFIG_IDF_TARGET_ESP32)
#include <hal/efuse_hal.h>
#include <sha/sha_parallel_engine.h>
#include "sha256_classic.h"
#include "sha256_pipelined.h"
#elif defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3)
#include <hal/sha_hal.h>
#include <hal/sha_ll.h>
#include <sha/sha_dma.h>
#endif

#include "esphome/components/network/util.h"
#include "esphome/components/socket/socket.h"
#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::nerdminer {

namespace {

#if defined(CONFIG_IDF_TARGET_ESP32)
constexpr uint32_t HW_BATCH_SIZE = 65536U;
constexpr uint32_t HW_CLASSIC_BATCH_SIZE = 4096U;
constexpr uint32_t HW_CLASSIC_YIELD_BATCHES = 4U;
#else
constexpr uint32_t HW_BATCH_SIZE = 16384U;
#endif
constexpr uint32_t HW_YIELD_BATCHES = 16U;
constexpr uint32_t SW_BATCH_SIZE = 8192U;
constexpr uint32_t SW_YIELD_INTERVAL = 2048U;
constexpr double DEFAULT_DIFFICULTY = 0.00015;
constexpr uint32_t KEEPALIVE_TIME_MS = 30U * 60U * 1000U;

struct ActiveJob {
  uint32_t version{0};
  mining_subscribe worker{};
  mining_job job{};
  miner_data data{};
  double pool_difficulty{0.0};
};

struct ShareSubmission {
  mining_subscribe worker{};
  mining_job job{};
  uint32_t nonce{0};
  double diff{0.0};
  bool valid_block{false};
};

std::mutex s_job_mutex;
ActiveJob s_active_job{};
std::atomic<uint32_t> s_job_version{0};
std::atomic<uint32_t> s_next_nonce{0};
std::atomic<bool> s_mining_running{true};
volatile bool s_hw_mining_active{true};

std::mutex s_submit_mutex;
std::deque<ShareSubmission> s_submit_queue;

std::atomic<uint32_t> s_hashes{0};
std::atomic<uint32_t> s_shares{0};
std::atomic<uint32_t> s_valids{0};
std::atomic<double> s_best_diff{0.0};

void update_best_diff(double candidate_diff) {
  double prev = s_best_diff.load(std::memory_order_relaxed);
  while (candidate_diff > prev && !s_best_diff.compare_exchange_weak(prev, candidate_diff, std::memory_order_relaxed)) {
  }
}

void record_candidate(const ActiveJob &local_job, const uint8_t *hash) {
  if (!isSha256Valid(hash)) {
    return;
  }
  double diff_hash = diff_from_target(const_cast<uint8_t *>(hash));
  update_best_diff(diff_hash);

  if (diff_hash > local_job.pool_difficulty) {
    bool is_block = checkValid(const_cast<uint8_t *>(hash), const_cast<uint8_t *>(local_job.data.bytearray_target));

    ShareSubmission sub{};
    sub.worker = local_job.worker;
    sub.job = local_job.job;
    memcpy(&sub.nonce, local_job.data.bytearray_blockheader + 76, sizeof(uint32_t));
    sub.diff = diff_hash;
    sub.valid_block = is_block;

    std::lock_guard<std::mutex> lock(s_submit_mutex);
    if (s_submit_queue.size() < 16) {
      s_submit_queue.push_back(std::move(sub));
    }
  }
}

#if defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3)
inline void IRAM_ATTR nerd_sha_ll_write_digest(const void *digest_state) {
  uint32_t *digest_state_words = reinterpret_cast<uint32_t *>(const_cast<void *>(digest_state));
  uint32_t *reg_address_words = reinterpret_cast<uint32_t *>(SHA_H_BASE);
  for (int i = 0; i < 8; i++) {
    REG_WRITE(&reg_address_words[i], digest_state_words[i]);
  }
}

inline void IRAM_ATTR nerd_sha_hal_wait_idle() {
  while (REG_READ(SHA_BUSY_REG)) {
  }
}
#endif

}  // namespace

// Global counters read by monitor.cpp
uint32_t templates = 0;
uint32_t Mhashes = 0;
uint32_t totalKHashes = 0;
uint32_t elapsedKHs = 0;
uint64_t upTime = 0;

uint32_t shares = 0;
uint32_t valids = 0;
double best_diff = 0.0;

monitor_data mMonitor{};

void init_miner_sha() {
#if defined(CONFIG_IDF_TARGET_ESP32)
  static bool initialized = false;
  if (initialized) {
    return;
  }
  initialized = true;

  sha256_pipelined_init();

  // Claim all SHA engines permanently on classic ESP32 so mbedTLS uses software SHA
  // during TLS/HTTPS sessions and never collides with pipelined assembly on SHA_TEXT_BASE.
  const esp_sha_type sha_types[] = {SHA1, SHA2_256, SHA2_384, SHA2_512};
  for (esp_sha_type type : sha_types) {
    bool ok = esp_sha_try_lock_engine(type);
    ESP_LOGD(TAG, "HW SHA engine %d %s", static_cast<int>(type), ok ? "claimed for mining" : "already locked");
  }
#endif
}

void stopMining() {
  s_hw_mining_active = false;
  s_mining_running.store(false, std::memory_order_release);
}

void runMonitor(void *name) {
  ESP_LOGD(TAG, "Starting %s", static_cast<char *>(name));

  unsigned long m_last_update = millis();

  while (s_mining_running.load(std::memory_order_acquire)) {
    unsigned long now = millis();
    unsigned long m_elapsed = now - m_last_update;

    if (m_elapsed >= 1000) {
      m_last_update = now;

      uint32_t pending_hashes = s_hashes.load(std::memory_order_relaxed);
      uint32_t current_khashes = (Mhashes * 1000U) + (pending_hashes / 1000U);
      if (current_khashes >= totalKHashes) {
        elapsedKHs = current_khashes - totalKHashes;
        totalKHashes = current_khashes;
      } else {
        elapsedKHs = 0;
      }

      shares = s_shares.load(std::memory_order_relaxed);
      valids = s_valids.load(std::memory_order_relaxed);
      best_diff = s_best_diff.load(std::memory_order_relaxed);

      updateMiningData(m_elapsed);

      upTime += m_elapsed / 1000ULL;
    }
    vTaskDelay(250 / portTICK_PERIOD_MS);
  }
  vTaskDelete(nullptr);
}

void runStratumWorker(void *name) {
  ESP_LOGD(TAG, "Starting %s", static_cast<char *>(name));

  s_hw_mining_active = true;
  s_mining_running.store(true, std::memory_order_release);

  unsigned long submit_id = 0;
  uint32_t last_job_time = millis();
  double current_pool_difficulty = DEFAULT_DIFFICULTY;

  mMonitor.NerdStatus = NM_Connecting;

  std::unique_ptr<esphome::socket::Socket> client = nullptr;
  mining_subscribe m_worker = init_mining_subscribe();
  mining_job m_job{};
  miner_data m_miner_data{};
  bool is_subscribed = false;

  while (s_mining_running.load(std::memory_order_acquire)) {
    if (!esphome::network::is_connected()) {
      mMonitor.NerdStatus = NM_Connecting;
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    if (!pool_connected(client.get())) {
      ESP_LOGD(TAG, "Client not connected, trying to connect...");
      pool_close(client);
      is_subscribed = false;
      mMonitor.NerdStatus = NM_Connecting;

      client = esphome::socket::socket_ip_loop_monitored(SOCK_STREAM, 0);
      if (client == nullptr) {
        ESP_LOGE(TAG, "Failed to create socket");
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      client->setblocking(false);

      struct addrinfo hints{};
      hints.ai_family = AF_INET;
      hints.ai_socktype = SOCK_STREAM;
      struct addrinfo *res = nullptr;

      char port_str[16];
      snprintf(port_str, sizeof(port_str), "%d", NERDMINER_POOL_PORT);

      int err = getaddrinfo(NERDMINER_POOL, port_str, &hints, &res);
      if (err != 0 || res == nullptr) {
        ESP_LOGE(TAG, "DNS lookup failed for %s: %d", NERDMINER_POOL, err);
        if (res != nullptr) {
          freeaddrinfo(res);
        }
        pool_close(client);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      int conn_res = client->connect(res->ai_addr, res->ai_addrlen);
      freeaddrinfo(res);

      if (conn_res < 0 && errno != EINPROGRESS) {
        ESP_LOGE(TAG, "Unable to connect to %s:%d (errno %d)", NERDMINER_POOL, NERDMINER_POOL_PORT, errno);
        pool_close(client);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      bool connected = false;
      int fd = client->get_fd();
      if (fd >= 0) {
        fd_set write_fds;
        FD_ZERO(&write_fds);
        FD_SET(fd, &write_fds);

        struct timeval tv{};
        tv.tv_sec = 5;
        tv.tv_usec = 0;

        int sel = lwip_select(fd + 1, nullptr, &write_fds, nullptr, &tv);
        if (sel > 0 && FD_ISSET(fd, &write_fds)) {
          int sock_err = 0;
          socklen_t len = sizeof(sock_err);
          if (client->getsockopt(SOL_SOCKET, SO_ERROR, &sock_err, &len) == 0 && sock_err == 0) {
            connected = true;
          }
        }
      }

      if (!connected) {
        ESP_LOGE(TAG, "Connection timeout to %s:%d", NERDMINER_POOL, NERDMINER_POOL_PORT);
        pool_close(client);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      ESP_LOGD(TAG, "Connected to %s:%d", NERDMINER_POOL, NERDMINER_POOL_PORT);

      m_worker = init_mining_subscribe();
      if (!tx_mining_subscribe(client.get(), m_worker)) {
        ESP_LOGE(TAG, "Failed to subscribe");
        pool_close(client);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      strcpy(m_worker.wName, NERDMINER_POOL_WORKER);
      strcpy(m_worker.wPass, NERDMINER_POOL_PASS);

      if (!tx_mining_auth(client.get(), m_worker.wName, m_worker.wPass)) {
        ESP_LOGE(TAG, "Failed to authorize");
        pool_close(client);
        vTaskDelay(5000 / portTICK_PERIOD_MS);
        continue;
      }

      tx_suggest_difficulty(client.get(), DEFAULT_DIFFICULTY);
      is_subscribed = true;
      last_job_time = millis();
    }

    // Drain any pending share submissions from mining workers
    while (true) {
      ShareSubmission sub{};
      {
        std::lock_guard<std::mutex> lock(s_submit_mutex);
        if (s_submit_queue.empty()) {
          break;
        }
        sub = std::move(s_submit_queue.front());
        s_submit_queue.pop_front();
      }

      tx_mining_submit(client.get(), sub.worker, sub.job, sub.nonce, submit_id);
      ESP_LOGD(TAG, " - Current diff: %f", sub.diff);
      ESP_LOGD(TAG, " - Pool diff: %f", current_pool_difficulty);

      s_shares.fetch_add(1, std::memory_order_relaxed);
      if (sub.valid_block) {
        ESP_LOGD(TAG, "CONGRATULATIONS! Valid block found with diff: %f", sub.diff);
        s_valids.fetch_add(1, std::memory_order_relaxed);
        ESP_LOGD(TAG, "  - Valid blocks: %lu", static_cast<unsigned long>(s_valids.load(std::memory_order_relaxed)));
      }
    }

    if ((millis() - last_job_time) > KEEPALIVE_TIME_MS) {
      ESP_LOGD(TAG, "Keepalive timeout, reconnecting...");
      pool_close(client);
      is_subscribed = false;
      mMonitor.NerdStatus = NM_Connecting;
      continue;
    }

    while (pool_available(client.get())) {
      std::string line = pool_read_until(client.get(), '\n');
      if (line.empty()) {
        continue;
      }

      ESP_LOGD(TAG, "  Received: %s", line.c_str());
      stratum_method result = parse_mining_method(line);
      switch (result) {
        case STRATUM_PARSE_ERROR:
          ESP_LOGD(TAG, "  Parsed JSON: error on JSON");
          break;

        case MINING_NOTIFY:
          if (parse_mining_notify(line, m_job)) {
            static uint32_t hash_remainder = 0;
            uint32_t total_pending = hash_remainder + s_hashes.exchange(0, std::memory_order_relaxed);
            Mhashes += total_pending / 1000000U;
            hash_remainder = total_pending % 1000000U;

            m_miner_data = calculateMiningData(m_worker, m_job);
            m_job.coinb1.clear();
            m_job.coinb2.clear();
            m_job.merkle_branch.clear();

            {
              std::lock_guard<std::mutex> lock(s_job_mutex);
              s_active_job.version++;
              s_active_job.worker = m_worker;
              s_active_job.job = m_job;
              s_active_job.data = m_miner_data;
              s_active_job.pool_difficulty = current_pool_difficulty;
              s_next_nonce.store(esp_random(), std::memory_order_relaxed);
              s_job_version.store(s_active_job.version, std::memory_order_release);
            }

            templates++;
            last_job_time = millis();
            mMonitor.NerdStatus = NM_Hashing;
          }
          break;

        case MINING_SET_DIFFICULTY:
          parse_mining_set_difficulty(line, current_pool_difficulty);
          {
            std::lock_guard<std::mutex> lock(s_job_mutex);
            s_active_job.pool_difficulty = current_pool_difficulty;
          }
          break;

        case STRATUM_SUCCESS:
          ESP_LOGD(TAG, "  Parsed JSON: Success");
          break;

        default:
          ESP_LOGD(TAG, "  Parsed JSON: unknown");
          break;
      }
    }

    vTaskDelay(20 / portTICK_PERIOD_MS);
  }

  pool_close(client);
  vTaskDelete(nullptr);
}

void minerWorkerSw(void *task_id) {
  ESP_LOGD(TAG, "Starting %s on core %d", static_cast<char *>(task_id), xPortGetCoreID());

  ActiveJob local_job{};
  uint32_t cached_version = 0;
  uint32_t midstate[8];
  uint32_t bake[17];
  uint8_t hash[32];

  while (s_mining_running.load(std::memory_order_acquire)) {
    uint32_t global_ver = s_job_version.load(std::memory_order_acquire);
    if (global_ver == 0) {
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    if (global_ver != cached_version) {
      {
        std::lock_guard<std::mutex> lock(s_job_mutex);
        local_job = s_active_job;
        cached_version = local_job.version;
      }

      nerd_mids(midstate, local_job.data.bytearray_blockheader);
      nerd_sha256_bake(midstate, local_job.data.bytearray_blockheader + 64, bake);
    }

    // Reserve 2x span so SW worker only searches nonces with low byte < 0x80,
    // leaving low byte >= 0x80 exclusively to the pipelined HW cursor.
    uint32_t start_nonce = s_next_nonce.fetch_add(SW_BATCH_SIZE * 2U, std::memory_order_relaxed);
    uint32_t batch_hashes = 0;

    for (uint32_t i = 0; i < SW_BATCH_SIZE; ++i) {
      if (s_job_version.load(std::memory_order_relaxed) != cached_version ||
          !s_mining_running.load(std::memory_order_relaxed)) {
        break;
      }

      uint32_t n = start_nonce + ((i >> 7) << 8) + (i & 0x7FU);
      if (nerd_sha256d_baked_nonce(midstate, n, bake, hash)) {
        memcpy(local_job.data.bytearray_blockheader + 76, &n, sizeof(uint32_t));
        record_candidate(local_job, hash);
      }

      batch_hashes++;
      if ((batch_hashes % SW_YIELD_INTERVAL) == 0) {
        s_hashes.fetch_add(SW_YIELD_INTERVAL, std::memory_order_relaxed);
        batch_hashes = 0;
        vTaskDelay(1);
      }
    }

    if (batch_hashes > 0) {
      s_hashes.fetch_add(batch_hashes, std::memory_order_relaxed);
    }
  }

  vTaskDelete(nullptr);
}

#if defined(CONFIG_IDF_TARGET_ESP32)

void minerWorkerHw(void *task_id) {
  const uint32_t chip_rev = efuse_hal_get_major_chip_version();
  const bool use_pipelined = (chip_rev >= 3U);
  if (use_pipelined) {
    sha256_pipelined_select_loop();
  }
  ESP_LOGD(TAG, "Starting %s (%s, rev %lu) on core %d", static_cast<char *>(task_id),
           use_pipelined ? "Pipelined ASM" : "Safe DPORT", static_cast<unsigned long>(chip_rev), xPortGetCoreID());

  ActiveJob local_job{};
  uint32_t cached_version = 0;
  uint32_t header_swapped[20];
  uint32_t hw_midstate[8];
  uint32_t hw_bake[17];
  uint8_t verify_hash[32];
  uint32_t hw_swapped_cursor = 0;
  uint32_t yield_batches = 0;

  const uint32_t batch_size = use_pipelined ? (HW_BATCH_SIZE * 4U) : HW_CLASSIC_BATCH_SIZE;
  const uint32_t yield_interval = use_pipelined ? 2U : HW_CLASSIC_YIELD_BATCHES;

  while (s_mining_running.load(std::memory_order_acquire)) {
    uint32_t global_ver = s_job_version.load(std::memory_order_acquire);
    if (global_ver == 0) {
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    if (global_ver != cached_version) {
      {
        std::lock_guard<std::mutex> lock(s_job_mutex);
        local_job = s_active_job;
        cached_version = local_job.version;
      }

      const uint32_t *header_words = reinterpret_cast<const uint32_t *>(local_job.data.bytearray_blockheader);
      for (int i = 0; i < 20; i++) {
        header_swapped[i] = __builtin_bswap32(header_words[i]);
      }

      nerd_mids(hw_midstate, local_job.data.bytearray_blockheader);
      nerd_sha256_bake(hw_midstate, local_job.data.bytearray_blockheader + 64, hw_bake);

      // Top bit set in swapped space guarantees native low byte >= 0x80 (disjoint from SW worker)
      hw_swapped_cursor = __builtin_bswap32(esp_random()) | 0x80000000U;
    }

    uint32_t nonce_swapped =
        use_pipelined ? hw_swapped_cursor : s_next_nonce.fetch_add(batch_size, std::memory_order_relaxed);
    uint32_t remaining = batch_size;

    while (remaining > 0 && s_job_version.load(std::memory_order_relaxed) == cached_version &&
           s_mining_running.load(std::memory_order_relaxed)) {
      uint32_t done = 0;
      bool candidate =
          use_pipelined ? sha256_pipelined_mine(header_swapped, &nonce_swapped, remaining, &done, &s_hw_mining_active)
                        : sha256_classic_safe_mine(header_swapped, &nonce_swapped, remaining, &done, verify_hash,
                                                   &s_hw_mining_active);

      s_hashes.fetch_add(done, std::memory_order_relaxed);
      remaining = (done < remaining) ? (remaining - done) : 0;

      if (candidate) {
        uint32_t candidate_nonce = __builtin_bswap32(nonce_swapped - 1U);
        if (use_pipelined) {
          bool confirmed = nerd_sha256d_baked_nonce(hw_midstate, candidate_nonce, hw_bake, verify_hash);
          if (!confirmed) {
            // Probe adjacent offsets (-2 and 0) in case pipeline exit cursor shifted by 1
            uint32_t alt_m2 = __builtin_bswap32(nonce_swapped - 2U);
            uint32_t alt_0 = __builtin_bswap32(nonce_swapped);
            if (nerd_sha256d_baked_nonce(hw_midstate, alt_m2, hw_bake, verify_hash)) {
              ESP_LOGW(TAG, "HW candidate matched at offset -2 (n_swap=0x%08lx)",
                       static_cast<unsigned long>(nonce_swapped));
              candidate_nonce = alt_m2;
              confirmed = true;
            } else if (nerd_sha256d_baked_nonce(hw_midstate, alt_0, hw_bake, verify_hash)) {
              ESP_LOGW(TAG, "HW candidate matched at offset 0 (n_swap=0x%08lx)",
                       static_cast<unsigned long>(nonce_swapped));
              candidate_nonce = alt_0;
              confirmed = true;
            } else {
              static uint32_t dbg_miss = 0;
              if (dbg_miss++ < 5U) {
                ESP_LOGW(TAG, "HW candidate miss #%lu: n_swap=0x%08lx hdr0=0x%08lx hdr19=0x%08lx",
                         static_cast<unsigned long>(dbg_miss), static_cast<unsigned long>(nonce_swapped),
                         static_cast<unsigned long>(*(header_swapped + 0)),
                         static_cast<unsigned long>(*(header_swapped + 19)));
              }
            }
          }
          sha256_pipelined_health(confirmed);
          if (confirmed) {
            memcpy(local_job.data.bytearray_blockheader + 76, &candidate_nonce, sizeof(uint32_t));
            record_candidate(local_job, verify_hash);
          }
        } else {
          memcpy(local_job.data.bytearray_blockheader + 76, &candidate_nonce, sizeof(uint32_t));
          record_candidate(local_job, verify_hash);
        }
      }

      // Feed standard ESPHome IDLE WDT periodically without reconfiguring watchdog
      if (++yield_batches >= yield_interval) {
        yield_batches = 0;
        vTaskDelay(1);
      }
    }

    if (use_pipelined) {
      hw_swapped_cursor = nonce_swapped;
    }
  }

  vTaskDelete(nullptr);
}

#elif defined(CONFIG_IDF_TARGET_ESP32S2) || defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3)

void minerWorkerHw(void *task_id) {
  ESP_LOGD(TAG, "Starting %s (HW SHA) on core %d", static_cast<char *>(task_id), xPortGetCoreID());

  ActiveJob local_job{};
  uint32_t cached_version = 0;
  uint32_t midstate[8];
  uint8_t sha_buffer[64];
  uint8_t hash[32];

  memset(sha_buffer, 0, sizeof(sha_buffer));
  sha_buffer[16] = 0x80;
  sha_buffer[62] = 0x02;
  sha_buffer[63] = 0x80;

  while (s_mining_running.load(std::memory_order_acquire)) {
    uint32_t global_ver = s_job_version.load(std::memory_order_acquire);
    if (global_ver == 0) {
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    if (global_ver != cached_version) {
      std::lock_guard<std::mutex> lock(s_job_mutex);
      local_job = s_active_job;
      cached_version = local_job.version;
      esp_sha_acquire_hardware();
      sha_hal_hash_block(SHA2_256, local_job.data.bytearray_blockheader, 64 / 4, true);
      sha_hal_read_digest(SHA2_256, midstate);
      esp_sha_release_hardware();
      memcpy(sha_buffer, local_job.data.bytearray_blockheader + 64, 12);
    }

    uint32_t start_nonce = s_next_nonce.fetch_add(HW_BATCH_SIZE, std::memory_order_relaxed);
    uint32_t end_nonce = start_nonce + HW_BATCH_SIZE;
    uint32_t batch_hashes = 0;

    esp_sha_acquire_hardware();
    REG_WRITE(SHA_MODE_REG, SHA2_256);

    for (uint32_t n = start_nonce; n != end_nonce; ++n) {
      if (s_job_version.load(std::memory_order_relaxed) != cached_version ||
          !s_mining_running.load(std::memory_order_relaxed)) {
        break;
      }

      memcpy(sha_buffer + 12, &n, sizeof(uint32_t));

      nerd_sha_ll_write_digest(midstate);
      sha_ll_fill_text_block(sha_buffer, 16);
      sha_ll_continue_block(SHA2_256);
      nerd_sha_hal_wait_idle();
      sha_ll_load(SHA2_256);
      nerd_sha_hal_wait_idle();

      REG_WRITE(SHA_TEXT_BASE + 8 * 4, 0x00000080);
      REG_WRITE(SHA_TEXT_BASE + 15 * 4, 0x00010000);
      for (int i = 9; i < 15; i++) {
        REG_WRITE(SHA_TEXT_BASE + i * 4, 0);
      }

      sha_ll_start_block(SHA2_256);
      nerd_sha_hal_wait_idle();
      sha_ll_load(SHA2_256);
      nerd_sha_hal_wait_idle();

      batch_hashes++;

      uint32_t h0 = REG_READ(SHA_H_BASE + 0 * 4);
      if ((h0 >> 16) == 0) {
        auto *out_words = reinterpret_cast<uint32_t *>(hash);
        *(out_words + 7) = __builtin_bswap32(h0);
        *(out_words + 6) = __builtin_bswap32(REG_READ(SHA_H_BASE + 1 * 4));
        *(out_words + 5) = __builtin_bswap32(REG_READ(SHA_H_BASE + 2 * 4));
        *(out_words + 4) = __builtin_bswap32(REG_READ(SHA_H_BASE + 3 * 4));
        *(out_words + 3) = __builtin_bswap32(REG_READ(SHA_H_BASE + 4 * 4));
        *(out_words + 2) = __builtin_bswap32(REG_READ(SHA_H_BASE + 5 * 4));
        *(out_words + 1) = __builtin_bswap32(REG_READ(SHA_H_BASE + 6 * 4));
        *(out_words + 0) = __builtin_bswap32(REG_READ(SHA_H_BASE + 7 * 4));
        memcpy(local_job.data.bytearray_blockheader + 76, &n, sizeof(uint32_t));
        record_candidate(local_job, hash);
      }
    }

    esp_sha_release_hardware();
    s_hashes.fetch_add(batch_hashes, std::memory_order_relaxed);
    vTaskDelay(1);
  }

  vTaskDelete(nullptr);
}

#else

void minerWorkerHw(void *task_id) { minerWorkerSw(task_id); }

#endif

}  // namespace esphome::nerdminer
