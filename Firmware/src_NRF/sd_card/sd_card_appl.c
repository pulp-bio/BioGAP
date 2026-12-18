/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_appl.c
 *
 * Last edited: 10.09.2026
 *
 * Copyright (C) 2026, ETH Zurich
 *
 * Authors:
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
 *
 * ----------------------------------------------------------------------
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file sd_card_appl.c
 * @brief SD Card Application Interface
 *
 * Runtime shield-selection state, the streaming write queue/thread, and the
 * per-recording-session file lifecycle for the SD-direct-vs-WiFi/SD-relay
 * choice. See sd_card_appl.h for the rationale.
 */

#include "sd_card_appl.h"
#include "core/connectivity_commands.h"
#include <string.h>
#include <zephyr/sys/ring_buffer.h>
#if defined(CONFIG_SD_SESSION_VERIFY)
#include "sd_card/sd_session_verify.h"
#endif

LOG_MODULE_REGISTER(sd_card_appl, LOG_LEVEL_INF);

BUILD_ASSERT(SD_WRITE_BUFFER_SIZE % SD_SECTOR_SIZE == 0, "SD writes must be whole sectors");
/* The SD fill test queues one write buffer's worth per tick in one burst. */
BUILD_ASSERT(SD_SEND_QUEUE_BYTES >= SD_WRITE_BUFFER_SIZE, "SD queue smaller than one write");
static uint8_t sd_buffer[SD_WRITE_BUFFER_SIZE];
static size_t sd_buffer_pos;

/* Hardcoded to the compile-time choice for now -- see sd_card_appl.h. */
bool sd_shield_active = IS_ENABLED(CONFIG_NRF_SD);
/* Packets are queued as bytes: the session file is their plain
 * concatenation, so no framing is needed, and small packets (EXG, IMU) take
 * only their own size instead of a whole SD_PCKT_MAX_SIZE slot. Producers
 * (ISRs and threads) serialize on sd_queue_lock. The write thread is the
 * only reader and needs no lock: it only calls ring_buf_get(), which touches
 * the get_* indices, never the put_* ones the producers change. */
RING_BUF_DECLARE(sd_send_ring, SD_SEND_QUEUE_BYTES);
static struct k_spinlock sd_queue_lock;
K_SEM_DEFINE(sd_data_sem, 0, 1);

/* Session-stop handshake with the write thread: sd_card_session_stop()
 * gives sd_flush_request_sem and returns, so the thread that actually owns
 * session_file/sd_buffer is the only one that ever touches them, even though
 * the stop request comes from whatever thread is running
 * handle_connectivity_command(). sd_session_closing is true until the write
 * thread has closed the file and found the next file name; it is cleared
 * before sd_flush_done_sem is given, which only a new sd_card_session_start()
 * waits for. */
K_SEM_DEFINE(sd_flush_request_sem, 0, 1);
K_SEM_DEFINE(sd_flush_done_sem, 0, 1);
static volatile bool sd_session_closing = false;
/* The name search takes ~0.3 ms per session file on the card, so ~3 s at
 * SD_MAX_SESSIONS. */
#define SD_CLOSE_TIMEOUT K_SECONDS(5)

/* How many streaming commands are concurrently active. The session file
 * opens when this goes 0->1 and closes when it goes 1->0, so e.g.
 * EEG+MIC+IMU all streaming together doesn't open/close a file per sensor. */
static int sd_active_stream_count = 0;

/* Diagnostic: fs_write() latency and queue occupancy -- same rate-limited
 * cumulative-stats idiom used for the ESP-side SD write investigation
 * earlier this session. queue_high_water is in bytes; watch it under real
 * multi-sensor load to size SD_SEND_QUEUE_BYTES. */
#define SD_STATS_LOG_EVERY_N 20
static uint32_t sd_write_count = 0;
static uint64_t sd_write_sum_us = 0;
static uint32_t sd_write_max_us = 0;
static uint32_t sd_queue_high_water = 0;
static uint32_t sd_queue_drop_count = 0;

void sd_shield_set_active(bool active) {
  /* TODO(biogui-shield-select): unused until a BLE command handler for
   * BIOGUI's future shield-selection widget calls this. */
  sd_shield_active = active;
}

void sd_card_queue_data(uint8_t *data, uint16_t size) {
  if (!medium_has_sd(communication_medium)) {
    return;
  }
  if (!session_file_open) {
    return;
  }
  if (size > SD_PCKT_MAX_SIZE) {
    LOG_ERR("sd_card_queue_data(): size %u exceeds max %u, dropping", size, SD_PCKT_MAX_SIZE);
    return;
  }

  /* Copy now: data often points at a caller's stack-local buffer (e.g.
   * ads_spi_data.c calls this from the ADS SPI-completion ISR) that will be
   * reused on the very next call. A packet goes in whole or not at all. */
  bool dropped = false;
  k_spinlock_key_t key = k_spin_lock(&sd_queue_lock);
  if (ring_buf_space_get(&sd_send_ring) < size) {
    dropped = true;
    sd_queue_drop_count++;
  } else {
    ring_buf_put(&sd_send_ring, data, size);
    uint32_t used = ring_buf_size_get(&sd_send_ring);
    if (used > sd_queue_high_water) {
      sd_queue_high_water = used;
    }
  }
  k_spin_unlock(&sd_queue_lock, key);

  if (dropped) {
    if (sd_queue_drop_count % 50 == 1) {
      LOG_WRN("sd_card_queue_data(): queue full, dropped packet (total drops=%u)", sd_queue_drop_count);
    }
  } else {
    k_sem_give(&sd_data_sem);
  }
}

/* Writes out sd_buffer and resets it. Only ever called from
 * sd_card_write_thread() -- session_file/sd_buffer are single-owner, no
 * locking needed.
 *
 * Mid-session it is called only when sd_buffer is full, i.e. a whole number
 * of sectors: with the sector-sized session header, every write stays
 * sector-aligned, so FatFs's f_write() issues one continuous CMD25 instead
 * of peeling off a lone 1-sector CMD24 first (seen on a logic analyzer
 * capture on 2026-09-17 when flushes were not whole sectors). At session
 * close it writes the remaining tail. */
static void sd_flush_buffer(void) {
  size_t flush_len = sd_buffer_pos;
  if (flush_len == 0) {
    return;
  }

  uint32_t start_cycle = k_cycle_get_32();
  int ret = fs_write(&session_file, sd_buffer, flush_len);
  uint32_t write_us = k_cyc_to_us_floor32(k_cycle_get_32() - start_cycle);

  sd_write_count++;
  sd_write_sum_us += write_us;
  if (write_us > sd_write_max_us) {
    sd_write_max_us = write_us;
  }
  if (ret < 0) {
    LOG_ERR("fs_write failed: %d", ret);
  }
  if (sd_write_count % SD_STATS_LOG_EVERY_N == 0) {
    LOG_INF("SD write stats over %u writes: avg=%uus max=%uus queue_high_water=%u/%u drops=%u",
            sd_write_count, (unsigned)(sd_write_sum_us / sd_write_count), sd_write_max_us,
            sd_queue_high_water, SD_SEND_QUEUE_BYTES, sd_queue_drop_count);
  }

  sd_buffer_pos = 0;
}

/* Moves everything queued into sd_buffer, writing it out each time it is
 * full. With `keep` false the data is discarded instead (no session open). */
static void sd_drain_queue(bool keep) {
  uint32_t n;
  do {
    if (keep) {
      n = ring_buf_get(&sd_send_ring, &sd_buffer[sd_buffer_pos], sizeof(sd_buffer) - sd_buffer_pos);
      sd_buffer_pos += n;
      if (sd_buffer_pos == sizeof(sd_buffer)) {
        sd_flush_buffer();
      }
    } else {
      n = ring_buf_get(&sd_send_ring, NULL, SD_SEND_QUEUE_BYTES);
    }
  } while (n > 0);
}


static void sd_card_write_thread(void *arg1, void *arg2, void *arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  LOG_INF("SD card write thread started");
  /* Wait for sd_card_init() to confirm the card is mounted (core/medium.c,
   * on the first SD medium request). */
  k_sem_take(&sd_card_start_sem, K_FOREVER);

  while (1) {
    /* Bounded wait, not K_FOREVER: the flush-request check below still has
     * to run promptly even when no new packet has arrived. */
    k_sem_take(&sd_data_sem, K_MSEC(20));
    sd_drain_queue(session_file_open);

    if (k_sem_take(&sd_flush_request_sem, K_NO_WAIT) == 0) {
      sd_fs_lock();

      /* Drain whatever's still queued before closing -- packets enqueued
       * right before the stream stopped must not be lost. */
      sd_drain_queue(true);
      sd_flush_buffer();

      fs_close(&session_file);
      session_file_open = false;
      LOG_INF("SD session closed: %s", session_file_name);

#if defined(CONFIG_SD_SESSION_VERIFY)
      /* Copy before session_file_name is advanced to the next file. */
      static char closed_name[PATH_MAX_LEN + 1];
      strncpy(closed_name, session_file_name, sizeof(closed_name) - 1);
      closed_name[sizeof(closed_name) - 1] = '\0';
#endif

      int fret = sd_card_get_next_session_file(session_file_name, sizeof(session_file_name));
      if (fret != 0) {
        LOG_ERR("Failed to pre-compute next session filename: %d", fret);
      }

      sd_session_closing = false;
      k_sem_give(&sd_flush_done_sem);

#if defined(CONFIG_SD_SESSION_VERIFY)
      /* After the next name is ready and stop is acknowledged: a new
       * session can open normally; verify aborts itself if that happens. */
      sd_session_verify(closed_name);
#endif
      sd_fs_unlock();
    }
  }
}

K_THREAD_DEFINE(sd_card_thread_id, SD_CARD_THREAD_SIZE, sd_card_write_thread, NULL, NULL, NULL, SD_CARD_THREAD_PRIORITY,
                0, 0);

int sd_card_session_start(void) {
  if (sd_session_closing && k_sem_take(&sd_flush_done_sem, SD_CLOSE_TIMEOUT) != 0) {
    LOG_ERR("sd_card_session_start(): previous session not closed within 5s, not recording");
    return -EBUSY;
  }
  if (session_file_open) {
    return 0;
  }
  if (!sd_init_success) {
    LOG_ERR("sd_card_session_start(): SD card was never successfully mounted");
    return -ENODEV;
  }

  sd_fs_lock();
  fs_file_t_init(&session_file);
  int ret = fs_open(&session_file, session_file_name, FS_O_CREATE | FS_O_WRITE);
  if (ret) {
    LOG_ERR("Failed to open session file %s: %d", session_file_name, ret);
    sd_fs_unlock();
    return ret;
  }
  session_file_open = true;
  sd_buffer_pos = 0;

  static const char welcome_message[] = "SESSION START\n";
  static uint8_t header_sector[SD_SESSION_HEADER_SIZE];
  memset(header_sector, 0, sizeof(header_sector));
  memcpy(header_sector, welcome_message, sizeof(welcome_message) - 1);
  ret = fs_write(&session_file, header_sector, sizeof(header_sector));
  if (ret < 0) {
    LOG_ERR("Failed to write session header: %d", ret);
  }
  sd_fs_unlock();

  LOG_INF("SD session opened: %s", session_file_name);
  return 0;
}

void sd_card_session_stop(void) {
  /* A repeated stop must not leave a second request behind: it would close
   * the next session. */
  if (!session_file_open || sd_session_closing) {
    return;
  }

  k_sem_reset(&sd_flush_done_sem);
  sd_session_closing = true;
  k_sem_give(&sd_flush_request_sem);
}

#if defined(CONFIG_NRF_SD)
void sd_card_stream_started(void) {
  if (!medium_has_sd(communication_medium)) {
    return;
  }
  sd_active_stream_count++;
  if (sd_active_stream_count == 1) {
    sd_card_session_start();
  }
}

void sd_card_stream_stopped(void) {
  if (!medium_has_sd(communication_medium)) {
    return;
  }
  // we reduce the counter of active streams, to make sure that all sensors have received
  // the stop command.
  if (sd_active_stream_count > 0) {
    sd_active_stream_count--;
  }
  if (sd_active_stream_count == 0) {
    sd_card_session_stop();
  }
}
#endif

/* ----------------------------------------------------------------------
 * SD write-path isolation test (START/STOP_SD_FILL_TEST,
 * SET_SD_FILL_PERIOD_MS in connectivity_commands.h). Pushes
 * SD_FILL_TEST_CHUNK_SIZE bytes of dummy data through the exact same
 * sd_card_queue_data() pipeline real sensors use, on a runtime-adjustable
 * timer, independent of any sensor's own timing/handshake -- lets SD
 * throughput/reliability be characterized without WULPUS/EXG in the loop.
 * Content is a repeating incrementing byte pattern, not zeros/randomness:
 * irrelevant to the SD card, but makes a hex dump of the resulting session
 * file easy to sanity-check (each chunk is visibly a distinct fill value).
 * ---------------------------------------------------------------------- */
static void sd_fill_test_timer_expiry(struct k_timer *timer);
K_TIMER_DEFINE(sd_fill_test_timer, sd_fill_test_timer_expiry, NULL);
K_SEM_DEFINE(sd_fill_test_tick_sem, 0, 1);
static volatile bool sd_fill_test_running = false;
static uint32_t sd_fill_test_period_ms = SD_FILL_TEST_DEFAULT_PERIOD_MS;

static void sd_fill_test_timer_expiry(struct k_timer *timer) {
  ARG_UNUSED(timer);
  k_sem_give(&sd_fill_test_tick_sem);
}

static void sd_fill_test_thread(void *arg1, void *arg2, void *arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);
  static uint8_t fill_pattern[SD_PCKT_MAX_SIZE];
  uint8_t fill_value = 0;

  while (1) {
    k_sem_take(&sd_fill_test_tick_sem, K_FOREVER);
    if (!sd_fill_test_running) {
      continue;
    }
    memset(fill_pattern, fill_value++, sizeof(fill_pattern));
    size_t sent = 0;
    while (sent < SD_FILL_TEST_CHUNK_SIZE) {
      uint16_t piece = (uint16_t)MIN(SD_PCKT_MAX_SIZE, SD_FILL_TEST_CHUNK_SIZE - sent);
      sd_card_queue_data(fill_pattern, piece);
      sent += piece;
    }
  }
}

K_THREAD_DEFINE(sd_fill_test_thread_id, 1024, sd_fill_test_thread, NULL, NULL, NULL,
                SD_CARD_THREAD_PRIORITY, 0, 0);

int sd_fill_test_start(uint32_t period_ms) {
  if (period_ms < SD_FILL_TEST_MIN_PERIOD_MS) {
    LOG_ERR("sd_fill_test_start(): period_ms=%u below minimum %u", period_ms,
            SD_FILL_TEST_MIN_PERIOD_MS);
    return -EINVAL;
  }
  if (!medium_has_sd(communication_medium)) {
    LOG_WRN("sd_fill_test_start(): communication_medium is not SD/SD_AND_BLE -- "
            "chunks will be silently dropped by sd_card_queue_data()");
  }
  sd_fill_test_period_ms = period_ms;
  sd_card_stream_started();
  sd_fill_test_running = true;
  k_timer_start(&sd_fill_test_timer, K_MSEC(sd_fill_test_period_ms), K_MSEC(sd_fill_test_period_ms));
  LOG_INF("SD fill test started: %u bytes every %u ms", SD_FILL_TEST_CHUNK_SIZE, sd_fill_test_period_ms);
  return 0;
}

void sd_fill_test_stop(void) {
  sd_fill_test_running = false;
  k_timer_stop(&sd_fill_test_timer);
  sd_card_stream_stopped();
  LOG_INF("SD fill test stopped");
}

void sd_fill_test_set_period_ms(uint32_t period_ms) {
  if (period_ms < SD_FILL_TEST_MIN_PERIOD_MS) {
    LOG_ERR("sd_fill_test_set_period_ms(): period_ms=%u below minimum %u", period_ms,
            SD_FILL_TEST_MIN_PERIOD_MS);
    return;
  }
  sd_fill_test_period_ms = period_ms;
  if (sd_fill_test_running) {
    k_timer_start(&sd_fill_test_timer, K_MSEC(sd_fill_test_period_ms), K_MSEC(sd_fill_test_period_ms));
  }
  LOG_INF("SD fill test period set to %u ms", sd_fill_test_period_ms);
}

bool sd_fill_test_is_running(void) {
  return sd_fill_test_running;
}

