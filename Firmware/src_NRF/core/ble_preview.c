/*
 * ----------------------------------------------------------------------
 *
 * File: ble_preview.c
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

#include "core/ble_preview.h"

#include <zephyr/kernel.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include "afe/ads_defs.h"

/* EXG: one packet = EXG_SAMPLES_PER_PACKET samples -> packet period at the
 * preview rate (500 Hz, 4 samples -> 8000 us). */
#define EXG_PREVIEW_PERIOD_US \
  ((uint32_t)EXG_SAMPLES_PER_PACKET * 1000000U / CONFIG_BLE_PREVIEW_EXG_HZ)

/* WULPUS: one frame per period (10 fps -> 100000 us). */
#define US_PREVIEW_PERIOD_US (1000000U / CONFIG_BLE_PREVIEW_US_FPS)

/* tx_rx_id values tracked for round-robin; ids >= this are not tracked
 * (passed whenever the gate is open). */
#define US_MAX_TRACKED_IDS 32U

/**
 * Rate gate on packet timestamps.
 * - due_us: earliest timestamp of the next packet to send
 * - Schedule advances by exactly one period per send -> no drift, the
 *   average rate stays at the target even if individual sends are late
 * - Resync (due = ts + period) on first use, after a long wait
 *   (ts > due + period, e.g. stop/restart) or on a backwards jump
 *   (ts < due - period, e.g. stopped > ~35 min, int32 wrap)
 */
typedef struct {
  uint32_t due_us;
  bool primed;
} rate_gate_t;

static bool rate_gate_needs_resync(const rate_gate_t *g, uint32_t ts_us, uint32_t period_us) {
  int32_t d = (int32_t)(ts_us - g->due_us);
  return !g->primed || d > (int32_t)period_us || d < -(int32_t)period_us;
}

/* Gate open? No side effects -- caller may still reject the packet.
 * - Early tolerance period/16: absorbs ~30 us timestamp jitter (32 kHz
 *   clock) so a packet landing just before due isn't pushed to the next one
 * - EXG: 500 us < shortest packet period (1 ms at 4 kSPS) -> never lets
 *   two consecutive packets through */
static bool rate_gate_open(const rate_gate_t *g, uint32_t ts_us, uint32_t period_us) {
  return rate_gate_needs_resync(g, ts_us, period_us) ||
         (int32_t)(ts_us - g->due_us) >= -(int32_t)(period_us / 16U);
}

/* Record a send at ts_us. */
static void rate_gate_commit(rate_gate_t *g, uint32_t ts_us, uint32_t period_us) {
  if (rate_gate_needs_resync(g, ts_us, period_us)) {
    g->due_us = ts_us + period_us;
    g->primed = true;
  } else {
    g->due_us += period_us;
  }
}

/*==============================================================================
 * EXG (dispatch_stream_data path, ISR context)
 *============================================================================*/

static rate_gate_t exg_gate;

bool ble_preview_pass_stream(const uint8_t *pkt, uint16_t size) {
  /* Only EXG is gated (dummy sensor shares the 0x55/211 B framing). */
  if (size != EXG_PCK_LNGTH || pkt[0] != BLE_PCK_HEADER) {
    return true;
  }

  uint32_t ts_us = sys_get_le32(&pkt[3]);

  if (!rate_gate_open(&exg_gate, ts_us, EXG_PREVIEW_PERIOD_US)) {
    return false;
  }
  rate_gate_commit(&exg_gate, ts_us, EXG_PREVIEW_PERIOD_US);
  return true;
}

/*==============================================================================
 * WULPUS (forward thread)
 *============================================================================*/

static rate_gate_t us_gate;
/* tx_rx_ids seen since the current round started */
static uint32_t us_seen_mask;
/* tx_rx_ids already sent in the current round */
static uint32_t us_sent_mask;

/**
 * Round-robin rule:
 * - Every frame marks its id as seen
 * - Gate open + id not yet sent this round -> send
 * - Gate open + id already sent:
 *   - other seen ids still pending -> skip, wait for one of them
 *   - all seen ids sent -> round complete, new round starts with this frame
 * - seen mask restarts every round -> ids from an old config disappear
 *   after one round (no stall after a config change)
 * - In a strict round-robin a repeated id arrives only after a full cycle,
 *   so by then every configured id has been seen
 */
bool ble_preview_pass_us_frame(uint8_t tx_rx_id, uint32_t ts_us) {
  uint32_t bit = (tx_rx_id < US_MAX_TRACKED_IDS) ? BIT(tx_rx_id) : 0U;

  us_seen_mask |= bit;

  if (!rate_gate_open(&us_gate, ts_us, US_PREVIEW_PERIOD_US)) {
    return false;
  }

  if (bit != 0U && (us_sent_mask & bit) != 0U) {
    if ((us_seen_mask & ~us_sent_mask) != 0U) {
      return false;
    }
    us_sent_mask = 0U;
    us_seen_mask = bit;
  }

  us_sent_mask |= bit;
  rate_gate_commit(&us_gate, ts_us, US_PREVIEW_PERIOD_US);
  return true;
}
