/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_appl.h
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
 * @file sd_card_appl.h
 * @brief SD Card Application Interface
 */

#ifndef SD_CARD_APPL_H
#define SD_CARD_APPL_H

#include "sd_card_functions.h"
#include <zephyr/kernel.h>

/* Define stack sizes and priorities */
/* 4096, not 2048: this thread's sd_flush_buffer() calls fs_write() (FAT
 * filesystem writes, same call depth as fs_mount()) under
 * CONFIG_DEBUG_OPTIMIZATIONS=y, which generates noticeably larger stack
 * frames per call than an optimized build -- matches the margin given to
 * the main thread for the same reason (see prj.conf's CONFIG_MAIN_STACK_SIZE
 * / CONFIG_HW_STACK_PROTECTION comments). */
#define SD_CARD_THREAD_SIZE 8192
#define SD_CARD_THREAD_PRIORITY 5    // same priority as BLE send thread
#define SD_PCKT_MAX_SIZE 850         // Maximum size of a packet (WULPUS is the largest)
#define SD_WRITE_BUFFER_SIZE 8192    // Accumulation buffer flushed to fs_write() once full

/* SD card sector size (confirmed via disk_access_ioctl(DISK_IOCTL_GET_SECTOR_SIZE)
 * at mount time). Every fs_write() call must land on a whole number of
 * sectors -- both the session header (below) and sd_card_appl.c's
 * sd_flush_buffer() are sized/rounded against this -- otherwise FatFs's
 * f_write() peels off a lone 1-sector CMD24 before the aligned CMD25
 * remainder on nearly every write, instead of one continuous multi-sector
 * CMD25. Confirmed via logic analyzer capture on 2026-09-17; padding the
 * header alone was NOT sufficient, since sd_accumulate() flushes as soon as
 * the next packet wouldn't fit (e.g. 8018B for pure EXG streaming, not the
 * full 8192B SD_WRITE_BUFFER_SIZE), which reshifts the alignment on nearly
 * every flush after the first. */
#define SD_SECTOR_SIZE 512

/* Session file header is padded to one SD sector so the first
 * SD_WRITE_BUFFER_SIZE flush starts sector-aligned. read_sd_file.ipynb must
 * strip this many bytes, not strlen(welcome message), when parsing session
 * files back. */
#define SD_SESSION_HEADER_SIZE SD_SECTOR_SIZE

/* Not yet profiled against real fs_write() latency -- start generous and
 * watch queue_high_water in sd_card_appl.c's periodic "SD write stats" log
 * under real multi-sensor load, then size this down once the actual worst
 * case (write stall vs. combined producer rate) is known. */
#define SD_SEND_QUEUE_SIZE 64

/**
 * @brief SD packet structure for variable-size packet support
 *
 * Allows receiving packets of different sizes through the same queue (different sensors).
 */
typedef struct {
  uint16_t size;                              // Actual size of data in this packet
  uint8_t data[SD_PCKT_MAX_SIZE];              // Packet data buffer
} sd_packet_t;

/**
 * @brief Runtime shield/transport selection: SD-direct vs. WiFi/SD relay.
*/
extern bool sd_shield_active;

/** @brief Placeholder setter for future BIOGUI-driven runtime shield selection. Unused for now. */
void sd_shield_set_active(bool active);

/**
 * @brief Queue a data/response packet for the direct-to-SD-card write path.
 *
 * Copies data into the queue (unlike a naive pointer-enqueue, this is safe
 * to call with a stack-local buffer, including from ISR context -- same
 * contract as add_data_to_send_buffer()/add_data_to_esp_send_buffer()).
 * Silently no-ops if communication_medium isn't SD/SD_AND_BLE or no session
 * is currently open; drops with a rate-limited warning if size exceeds
 * SD_PCKT_MAX_SIZE or the queue is full.
 *
 * @param data Packet bytes.
 * @param size Number of bytes in data.
 */
void sd_card_queue_data(uint8_t *data, uint16_t size);

/**
 * @brief Open a new session file (session_file_name, pre-computed by
 * sd_card_init() or the previous sd_card_session_stop()) and start
 * accepting data for it. Idempotent -- a no-op if a session is already
 * open. Normally called via sd_card_stream_started(), not directly.
 *
 * @return 0 on success, negative errno on failure.
 */
int sd_card_session_start(void);

/**
 * @brief Flush whatever's still buffered (including anything left in the
 * queue), close the session file, and pre-compute the next session's
 * filename so it's ready for the next sd_card_session_start(). Idempotent
 * -- a no-op if no session is open. Blocks (bounded, 2s) until the write
 * thread confirms the flush is done. Normally called via
 * sd_card_stream_stopped(), not directly.
 */
void sd_card_session_stop(void);

/* SD write-path isolation test (see connectivity_commands.h's
 * START/STOP_SD_FILL_TEST, SET_SD_FILL_PERIOD_MS): pushes fixed-size dummy
 * chunks into the same sd_card_queue_data() pipeline real sensors use, at
 * a runtime-adjustable period, independent of any sensor's own timing --
 * lets SD throughput/reliability be characterized in isolation from
 * WULPUS/EXG. */
#define SD_FILL_TEST_CHUNK_SIZE SD_WRITE_BUFFER_SIZE
#define SD_FILL_TEST_DEFAULT_PERIOD_MS 1000
#define SD_FILL_TEST_MIN_PERIOD_MS 1
/* Max representable by sd_fill_test_decode_period()'s encoding, see below. */
#define SD_FILL_TEST_MAX_PERIOD_MS 65025

/**
 * @brief Decode a period encoded as two NUL-free bytes (BioGUI's
 * connectivity_commands.py / interface_biogapultra_sdfilltest.py).
 *
 * Plain little-endian (low | high << 8) puts a 0x00 byte in the payload
 * for every period < 256 (the whole "how fast can we go" range this test
 * exists for) and periodically above it (e.g. 1024, 1280...) -- confirmed
 * on hardware 2026-09-17 to make the command vanish before it even reaches
 * this dispatcher (no "Received data from BLE" at all), consistent with
 * something in the BLE dongle's serial bridge treating 0x00 as a string
 * terminator/frame byte. Encoding the period as two bijective-base-255
 * digits (each in [1,255], never 0) avoids this for any value up to
 * SD_FILL_TEST_MAX_PERIOD_MS. Must match the BioGUI-side encoder exactly.
 */
static inline uint32_t sd_fill_test_decode_period(uint8_t d1, uint8_t d2) {
  return (uint32_t)(d1 - 1) * 255u + (uint32_t)d2;
}

/**
 * @brief Start the SD fill test: opens a session (like any other stream)
 * and begins pushing SD_FILL_TEST_CHUNK_SIZE bytes every period_ms.
 * @return 0 on success, -EINVAL if period_ms is below SD_FILL_TEST_MIN_PERIOD_MS.
 */
int sd_fill_test_start(uint32_t period_ms);

/** @brief Stop the SD fill test and close its session (like any other stream). */
void sd_fill_test_stop(void);

/** @brief Change the fill period while the test is running (or before starting it). */
void sd_fill_test_set_period_ms(uint32_t period_ms);

/** @brief True while the SD fill test runs (idle check, core/medium.c) */
bool sd_fill_test_is_running(void);

#if defined(CONFIG_NRF_SD)
/**
 * @brief Call from every streaming command's START handler, before the
 * sensor itself starts producing data -- regardless of communication_medium
 * (this no-ops unless SD/SD_AND_BLE is the active choice). Opens a session
 * file the first time any stream becomes active; a no-op for every
 * additional concurrent stream after the first.
 */
void sd_card_stream_started(void);

/**
 * @brief Call from every streaming command's STOP handler, after the
 * sensor itself has stopped producing data. Closes/flushes the session
 * file once the last concurrently-active stream stops.
 */
void sd_card_stream_stopped(void);
#else
/* No-op stubs so call sites in command_dispatcher.c don't need their own
 * #if defined(CONFIG_NRF_SD) guards. */
static inline void sd_card_stream_started(void) {}
static inline void sd_card_stream_stopped(void) {}
#endif

#endif // SD_CARD_APPL_H
