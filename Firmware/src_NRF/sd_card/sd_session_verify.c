/*
 * ----------------------------------------------------------------------
 *
 * File: sd_session_verify.c
 *
 * Last edited: 23.11.2026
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

#include "sd_card/sd_session_verify.h"

#include <string.h>
#include <zephyr/fs/fs.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "afe/ads_defs.h"
#include "sd_card/sd_card_appl.h"
#include "sd_card/sd_card_functions.h"
#include "sensors/imu/imu_appl.h"
#include "sensors/sense_trigger/sense_trigger_appl.h"

LOG_MODULE_REGISTER(sd_verify, LOG_LEVEL_INF);

/* WULPUS combined (SD) packet -- local #defines in wulpus_appl.c, mirrored
 * here: header 0xCC, tailer 0xDD, 4x201 B SPI + 11 B metadata = 815 B,
 * tx_rx_id = SPI payload byte 1 = packet byte 8. */
#define V_WULPUS_HEADER     0xCC
#define V_WULPUS_TAILER     0xDD
#define V_WULPUS_SIZE       815U
#define V_WULPUS_TXRX_OFF   8U

/* Common prefix: [0] header, [1..2] u16 LE counter, [3..6] u32 LE us ts
 * (sense-trigger: no ts, [3] = valid event count). */
#define V_CNT_OFF 1U
#define V_TS_OFF  3U

#define V_MAX_PKT  V_WULPUS_SIZE
#define V_CHUNK    4096U

/* Read buffer: one chunk + room for a packet straddling the chunk edge. */
static uint8_t vbuf[V_CHUNK + V_MAX_PKT];

typedef enum { V_EXG, V_WULPUS, V_IMU, V_SENSE, V_N_TYPES } v_type_id_t;

typedef struct {
  const char *name;
  uint8_t header;
  uint8_t tailer;
  uint16_t size;
  bool has_ts;
  /* stats */
  uint32_t packets;
  uint32_t gaps;
  uint32_t lost; /* sum of counter jumps (estimated missing packets) */
  uint16_t first_cnt;
  uint16_t last_cnt;
  uint32_t last_ts;
  uint32_t dt_min;
  uint32_t dt_max;
  uint64_t dt_sum;
  uint32_t dt_n;
  uint32_t aux; /* WULPUS: tx_rx_id bitmask; SENSE: total events */
} v_type_t;

static v_type_t types[V_N_TYPES];

static void v_types_init(void) {
  /* EXG also matches the dummy sensor (same 0x55/0xAA/211 B framing). */
  types[V_EXG] = (v_type_t){"EXG", BLE_PCK_HEADER, BLE_PCK_TAILER, EXG_PCK_LNGTH, true};
  types[V_WULPUS] = (v_type_t){"WULPUS", V_WULPUS_HEADER, V_WULPUS_TAILER, V_WULPUS_SIZE, true};
  types[V_IMU] = (v_type_t){"IMU", IMU_DATA_HEADER, IMU_DATA_TRAILER, IMU_PCKT_SIZE, true};
  types[V_SENSE] = (v_type_t){"SENSE", SENSE_PCKT_HEADER, SENSE_PCKT_TAILER, SENSE_PCKT_SIZE, false};
  for (int i = 0; i < V_N_TYPES; i++) {
    types[i].dt_min = UINT32_MAX;
  }
}

static void v_account(v_type_id_t id, const uint8_t *p) {
  v_type_t *t = &types[id];
  uint16_t cnt = sys_get_le16(&p[V_CNT_OFF]);

  if (t->packets == 0) {
    t->first_cnt = cnt;
  } else {
    uint16_t expected = (uint16_t)(t->last_cnt + 1U);
    if (cnt != expected) {
      t->gaps++;
      t->lost += (uint16_t)(cnt - expected);
    }
  }
  t->last_cnt = cnt;
  t->packets++;

  if (t->has_ts) {
    uint32_t ts = sys_get_le32(&p[V_TS_OFF]);
    if (t->packets > 1) {
      uint32_t dt = ts - t->last_ts;
      t->dt_min = MIN(t->dt_min, dt);
      t->dt_max = MAX(t->dt_max, dt);
      t->dt_sum += dt;
      t->dt_n++;
    }
    t->last_ts = ts;
  }

  if (id == V_WULPUS && p[V_WULPUS_TXRX_OFF] < 32U) {
    t->aux |= BIT(p[V_WULPUS_TXRX_OFF]);
  } else if (id == V_SENSE) {
    t->aux += p[SENSE_PCKT_COUNT_OFF];
  }
}

void sd_session_verify(const char *path) {
  struct fs_file_t f;
  struct fs_dirent st;
  uint32_t t0 = k_uptime_get_32();
  uint32_t unparsed = 0;
  bool header_ok = false;
  bool read_err = false;
  bool aborted = false;

  v_types_init();

  if (fs_stat(path, &st) != 0) {
    LOG_ERR("verify %s: fs_stat failed", path);
    return;
  }

  fs_file_t_init(&f);
  if (fs_open(&f, path, FS_O_READ) != 0) {
    LOG_ERR("verify %s: fs_open failed", path);
    return;
  }

  /* Session header: "SESSION START\n" zero-padded to one sector. */
  ssize_t r = fs_read(&f, vbuf, SD_SESSION_HEADER_SIZE);
  static const char welcome[] = "SESSION START\n";
  header_ok = (r == SD_SESSION_HEADER_SIZE) && memcmp(vbuf, welcome, sizeof(welcome) - 1) == 0;

  size_t len = 0;
  size_t pos = 0;
  bool eof = (r < (ssize_t)SD_SESSION_HEADER_SIZE);

  while (true) {
    /* Refill whenever less than one max-size packet is buffered. */
    if (!eof && (len - pos) < V_MAX_PKT) {
      /* The write thread holds the lock: let a waiting session start. A USB
       * host can delete this file here; the result is then wrong. */
      sd_fs_unlock();
      sd_fs_lock();
      if (session_file_open) {
        aborted = true;
        break;
      }
      memmove(vbuf, vbuf + pos, len - pos);
      len -= pos;
      pos = 0;
      r = fs_read(&f, vbuf + len, sizeof(vbuf) - len);
      if (r < 0) {
        read_err = true;
        break;
      }
      if (r == 0) {
        eof = true;
      }
      len += (size_t)r;
      continue;
    }
    if (pos >= len) {
      break;
    }

    bool matched = false;
    for (int i = 0; i < V_N_TYPES; i++) {
      const v_type_t *t = &types[i];
      if ((len - pos) >= t->size && vbuf[pos] == t->header && vbuf[pos + t->size - 1U] == t->tailer) {
        v_account((v_type_id_t)i, &vbuf[pos]);
        pos += t->size;
        matched = true;
        break;
      }
    }
    if (!matched) {
      unparsed++;
      pos++;
    }
  }

  fs_close(&f);

  uint32_t ms = k_uptime_get_32() - t0;

  if (aborted) {
    LOG_WRN("verify %s: ABORTED (new session opened)", path);
    return;
  }

  LOG_INF("verify %s: %u B, header %s, read in %u ms", path, (uint32_t)st.size,
          header_ok ? "OK" : "BAD", ms);

  bool gaps = false;
  for (int i = 0; i < V_N_TYPES; i++) {
    const v_type_t *t = &types[i];
    if (t->packets == 0) {
      continue;
    }
    gaps |= (t->gaps != 0);
    if (t->dt_n > 0) {
      LOG_INF("  %s: %u pkts, cnt %u..%u, gaps %u (lost ~%u), dt us min/avg/max %u/%u/%u", t->name,
              t->packets, t->first_cnt, t->last_cnt, t->gaps, t->lost, t->dt_min,
              (uint32_t)(t->dt_sum / t->dt_n), t->dt_max);
    } else {
      LOG_INF("  %s: %u pkts, cnt %u..%u, gaps %u (lost ~%u)", t->name, t->packets, t->first_cnt,
              t->last_cnt, t->gaps, t->lost);
    }
    if (i == V_WULPUS) {
      LOG_INF("  WULPUS tx_rx_id mask: 0x%08x", t->aux);
    } else if (i == V_SENSE) {
      LOG_INF("  SENSE events: %u", t->aux);
    }
  }
  LOG_INF("  unparsed bytes: %u", unparsed);

  bool pass = header_ok && !read_err && !gaps && unparsed == 0;
  if (pass) {
    LOG_INF("verify %s: PASS", path);
  } else {
    LOG_ERR("verify %s: FAIL (%s%s%s%s)", path, header_ok ? "" : "bad header ", read_err ? "read error " : "",
            gaps ? "counter gaps " : "", unparsed ? "unparsed bytes" : "");
  }
}
