/*
 * ----------------------------------------------------------------------
 *
 * File: sense_trigger_appl.c
 *
 * Last edited: 21.10.2026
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
 * @file sense_trigger_appl.c
 * @brief Sense-Trigger Application Implementation (external sync I/O)
 *
 * Data path:
 * - sense_gpio_isr(): timestamps each SENSE edge (same µs clock as the
 *   ExG/WULPUS/IMU packets) and pushes it into sense_evt_msgq. Timestamping
 *   in the ISR keeps thread scheduling latency (BLE/SD/WULPUS load) out of
 *   the sync timestamp.
 * - sense_thread(): packs events into SENSE_PCKT_SIZE packets and hands them
 *   to dispatch_stream_data() (BLE / WiFi / SD per communication_medium).
 *
 * See sense_trigger_appl.h for the packet layout and command payloads.
 */

#include "sense_trigger_appl.h"

#include <errno.h>
#include <string.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

#include "core/command_dispatcher.h"

LOG_MODULE_REGISTER(sense_trigger, LOG_LEVEL_INF);

/*==============================================================================
 * Hardware (SENSEI_Sense_Trigger shield)
 *============================================================================*/

/** @brief TRIGGER output (P0.18, to the connector through the TS5A3153 mux) */
#define TRIGGER_GPIO_NODE DT_NODELABEL(trigger_pin)

/** @brief SENSE input (P0.17, direct to the connector) */
#define SENSE_GPIO_NODE DT_NODELABEL(sense_pin)

/** @brief TS5A3153 mux select (P0.19): active (physical high) = P0.18 to connector */
#define CS_ROUTE_GPIO_NODE DT_NODELABEL(sense_cs_route)

static const struct gpio_dt_spec trigger_gpio = GPIO_DT_SPEC_GET(TRIGGER_GPIO_NODE, gpios);
static const struct gpio_dt_spec sense_gpio = GPIO_DT_SPEC_GET(SENSE_GPIO_NODE, gpios);
static const struct gpio_dt_spec cs_route_gpio = GPIO_DT_SPEC_GET(CS_ROUTE_GPIO_NODE, gpios);
static struct gpio_callback sense_gpio_cb;

/*==============================================================================
 * State
 *============================================================================*/

/**
 * @brief One SENSE edge, ISR -> thread
 *
 * is_stop marks the sentinel queued by sense_stop_streaming(): every real
 * event was queued before it (interrupt already disarmed), so the thread
 * drains in order and flushes on the sentinel.
 */
typedef struct {
  uint32_t ts_us;
  uint8_t level;
  uint8_t is_stop;
} sense_evt_t;

K_MSGQ_DEFINE(sense_evt_msgq, sizeof(sense_evt_t), SENSE_EVT_QUEUE_LEN, 4);

/** @brief Wakes sense_thread() at session start */
static K_SEM_DEFINE(sense_start_sem, 0, 1);

/** @brief Given by sense_thread() once the final packet is dispatched */
static K_SEM_DEFINE(sense_stopped_sem, 0, 1);

static volatile sense_state_t sense_state = SENSE_STATE_ERROR;

/** @brief Edge selected for the current session (sets the ISR level byte) */
static volatile sense_edge_t sense_edge = SENSE_EDGE_RISING;

static atomic_t sense_drop_count = ATOMIC_INIT(0);

static uint8_t sense_tx_buf[SENSE_PCKT_SIZE];
static uint8_t sense_evt_count = 0;
static uint16_t sense_pkt_counter = 0;

/*==============================================================================
 * Packet helpers
 *============================================================================*/

/**
 * @brief Clear the event slots and write header, counter and trailer
 */
static void sense_packet_init(void) {
  memset(sense_tx_buf, 0, sizeof(sense_tx_buf));
  sense_tx_buf[0] = SENSE_PCKT_HEADER;
  sense_tx_buf[1] = (uint8_t)(sense_pkt_counter & 0xFF);
  sense_tx_buf[2] = (uint8_t)(sense_pkt_counter >> 8);
  sense_tx_buf[SENSE_PCKT_SIZE - 1] = SENSE_PCKT_TAILER;
  sense_evt_count = 0;
}

/**
 * @brief Append one event to the current packet
 *
 * @param evt Event to store; caller guarantees a free slot
 */
static void sense_packet_add(const sense_evt_t *evt) {
  uint8_t *slot = &sense_tx_buf[SENSE_PCKT_EVT_OFF + sense_evt_count * SENSE_EVT_SIZE];
  slot[0] = (uint8_t)(evt->ts_us);
  slot[1] = (uint8_t)(evt->ts_us >> 8);
  slot[2] = (uint8_t)(evt->ts_us >> 16);
  slot[3] = (uint8_t)(evt->ts_us >> 24);
  slot[4] = evt->level;
  sense_evt_count++;
}

/**
 * @brief Dispatch the current packet (if non-empty) and start a new one
 *
 * - Writes the valid-event count, then routes the packet through
 *   dispatch_stream_data() (copies the buffer, non-blocking)
 * - Increments the packet counter only for packets actually sent
 */
static void sense_packet_send(void) {
  if (sense_evt_count == 0) {
    return;
  }
  sense_tx_buf[SENSE_PCKT_COUNT_OFF] = sense_evt_count;
  dispatch_stream_data(sense_tx_buf, SENSE_PCKT_SIZE);
  sense_pkt_counter++;
  sense_packet_init();
}

/*==============================================================================
 * GPIO
 *============================================================================*/

/**
 * @brief SENSE edge ISR: timestamp the edge and queue it
 *
 * - Timestamp taken first, before any other work
 * - Level byte: fixed by the edge type for RISING/FALLING; read from the pin
 *   for BOTH (read a few µs after the edge -- valid for pulses longer than
 *   the ISR entry latency)
 * - Queue full: event dropped and counted (sense_get_drop_count())
 */
static void sense_gpio_isr(const struct device *dev, struct gpio_callback *cb,
                           gpio_port_pins_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  sense_evt_t evt = {
      .ts_us = k_cyc_to_us_floor32(k_cycle_get_32()),
      .is_stop = 0,
  };

  switch (sense_edge) {
  case SENSE_EDGE_RISING:
    evt.level = 1;
    break;
  case SENSE_EDGE_FALLING:
    evt.level = 0;
    break;
  default:
    evt.level = (uint8_t)(gpio_pin_get_dt(&sense_gpio) > 0);
    break;
  }

  if (k_msgq_put(&sense_evt_msgq, &evt, K_NO_WAIT) != 0) {
    atomic_inc(&sense_drop_count);
  }
}

/**
 * @brief Map a sense_edge_t wire value to GPIO interrupt flags
 *
 * @param edge Wire value
 * @param flags Output: GPIO_INT_EDGE_* flags
 * @return 0 on success, -EINVAL on an invalid wire value
 */
static int sense_edge_to_flags(uint8_t edge, gpio_flags_t *flags) {
  switch (edge) {
  case SENSE_EDGE_RISING:
    *flags = GPIO_INT_EDGE_RISING;
    return 0;
  case SENSE_EDGE_FALLING:
    *flags = GPIO_INT_EDGE_FALLING;
    return 0;
  case SENSE_EDGE_BOTH:
    *flags = GPIO_INT_EDGE_BOTH;
    return 0;
  default:
    return -EINVAL;
  }
}

/**
 * @brief Configure TRIGGER as an output driven low, routed to the connector
 *
 * - TRIGGER low first, then P0.19 high (TS5A3153 IN = H -> NO =
 *   nRF_QSPI_CS_CONN): the connector never sees a stale level from P0.18
 * - Explicit, instead of relying on the LED driver's boot state of the WiFi
 *   shield's gpio_nrf_qspi_cs_sel (same physical level, inverted flag)
 *
 * @return 0 on success, negative errno on failure
 */
static int trigger_gpio_init(void) {
  if (!gpio_is_ready_dt(&trigger_gpio) || !gpio_is_ready_dt(&cs_route_gpio)) {
    LOG_ERR("TRIGGER GPIO controller not ready");
    return -ENODEV;
  }

  int ret = gpio_pin_configure_dt(&trigger_gpio, GPIO_OUTPUT_INACTIVE);
  if (ret != 0) {
    LOG_ERR("Failed to configure TRIGGER GPIO (%d)", ret);
    return ret;
  }

  ret = gpio_pin_configure_dt(&cs_route_gpio, GPIO_OUTPUT_ACTIVE);
  if (ret != 0) {
    LOG_ERR("Failed to route TRIGGER to the connector (%d)", ret);
  }
  return ret;
}

/**
 * @brief Configure SENSE as an input and register its callback
 *
 * The interrupt stays disabled: sense_start_streaming() arms it.
 *
 * @return 0 on success, negative errno on failure
 */
static int sense_gpio_init(void) {
  if (!gpio_is_ready_dt(&sense_gpio)) {
    LOG_ERR("SENSE GPIO controller not ready");
    return -ENODEV;
  }

  int ret = gpio_pin_configure_dt(&sense_gpio, GPIO_INPUT);
  if (ret != 0) {
    LOG_ERR("Failed to configure SENSE GPIO (%d)", ret);
    return ret;
  }

  ret = gpio_pin_interrupt_configure_dt(&sense_gpio, GPIO_INT_DISABLE);
  if (ret != 0) {
    LOG_ERR("Failed to disable SENSE interrupt (%d)", ret);
    return ret;
  }

  gpio_init_callback(&sense_gpio_cb, sense_gpio_isr, BIT(sense_gpio.pin));
  ret = gpio_add_callback(sense_gpio.port, &sense_gpio_cb);
  if (ret != 0) {
    LOG_ERR("Failed to add SENSE GPIO callback (%d)", ret);
  }
  return ret;
}

/*==============================================================================
 * Public API
 *============================================================================*/

int sense_trigger_init(void) {
  int ret = trigger_gpio_init();
  if (ret == 0) {
    ret = sense_gpio_init();
  }

  sense_state = (ret == 0) ? SENSE_STATE_IDLE : SENSE_STATE_ERROR;
  return ret;
}

int sense_trigger_set(uint8_t level) {
  int value;

  switch (level) {
  case SENSE_TRIGGER_LOW:
    value = 0;
    break;
  case SENSE_TRIGGER_HIGH:
    value = 1;
    break;
  default:
    LOG_ERR("Invalid TRIGGER level %u", level);
    return -EINVAL;
  }

  int ret = gpio_pin_set_dt(&trigger_gpio, value);
  if (ret != 0) {
    LOG_ERR("Failed to set TRIGGER GPIO (%d)", ret);
    return ret;
  }
  LOG_INF("TRIGGER -> %d", value);
  return 0;
}

int sense_start_streaming(uint8_t edge) {
  gpio_flags_t flags;

  if (sense_state == SENSE_STATE_ERROR) {
    LOG_ERR("Sense-Trigger not initialized");
    return -ENODEV;
  }
  if (sense_state != SENSE_STATE_IDLE) {
    LOG_WRN("Sense already streaming (state %d)", sense_state);
    return -EBUSY;
  }
  if (sense_edge_to_flags(edge, &flags) != 0) {
    LOG_ERR("Invalid SENSE edge %u", edge);
    return -EINVAL;
  }

  /* Fresh session: no events from a previous one, counter from 0 */
  k_msgq_purge(&sense_evt_msgq);
  atomic_set(&sense_drop_count, 0);
  sense_pkt_counter = 0;
  sense_packet_init();
  sense_edge = (sense_edge_t)edge;
  sense_state = SENSE_STATE_STREAMING;

  int ret = gpio_pin_interrupt_configure_dt(&sense_gpio, flags);
  if (ret != 0) {
    LOG_ERR("Failed to arm SENSE interrupt (%d)", ret);
    sense_state = SENSE_STATE_IDLE;
    return ret;
  }

  k_sem_give(&sense_start_sem);
  LOG_INF("Sense streaming started (edge %u)", edge);
  return 0;
}

int sense_stop_streaming(void) {
  if (sense_state != SENSE_STATE_STREAMING) {
    LOG_WRN("Sense not streaming (state %d)", sense_state);
    return -EALREADY;
  }

  sense_state = SENSE_STATE_STOPPING;
  gpio_pin_interrupt_configure_dt(&sense_gpio, GPIO_INT_DISABLE);

  /* Sentinel after the last real event: wakes the thread immediately
   * instead of waiting out SENSE_FLUSH_TIMEOUT_MS */
  const sense_evt_t stop_evt = {.is_stop = 1};
  k_sem_reset(&sense_stopped_sem);
  if (k_msgq_put(&sense_evt_msgq, &stop_evt, K_MSEC(SENSE_STOP_TIMEOUT_MS)) != 0 ||
      k_sem_take(&sense_stopped_sem, K_MSEC(SENSE_STOP_TIMEOUT_MS)) != 0) {
    LOG_ERR("Sense final flush timed out");
    return -ETIMEDOUT;
  }

  LOG_INF("Sense streaming stopped: %u packets, %u events dropped", sense_pkt_counter,
          (uint32_t)atomic_get(&sense_drop_count));
  return 0;
}

uint32_t sense_get_drop_count(void) {
  return (uint32_t)atomic_get(&sense_drop_count);
}

bool sense_is_streaming(void) {
  return sense_state == SENSE_STATE_STREAMING || sense_state == SENSE_STATE_STOPPING;
}

/*==============================================================================
 * Thread
 *============================================================================*/

/**
 * @brief Sense packetizing thread
 *
 * Per session:
 * - Blocks on sense_start_sem while idle (no CPU use)
 * - Drains sense_evt_msgq into the packet; sends when full, or after
 *   SENSE_FLUSH_TIMEOUT_MS without new events if the packet is non-empty
 * - On the stop sentinel: sends the partial packet, returns to IDLE and
 *   signals sense_stopped_sem
 */
static void sense_thread(void *arg1, void *arg2, void *arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  sense_evt_t evt;

  while (1) {
    k_sem_take(&sense_start_sem, K_FOREVER);

    while (1) {
      if (k_msgq_get(&sense_evt_msgq, &evt, K_MSEC(SENSE_FLUSH_TIMEOUT_MS)) != 0) {
        sense_packet_send(); /* timeout: flush a non-empty packet */
        continue;
      }
      if (evt.is_stop) {
        break;
      }
      sense_packet_add(&evt);
      if (sense_evt_count == SENSE_EVTS_PER_PCKT) {
        sense_packet_send();
      }
    }

    sense_packet_send();
    sense_state = SENSE_STATE_IDLE;
    k_sem_give(&sense_stopped_sem);
  }
}

K_THREAD_DEFINE(sense_tid, SENSE_THREAD_STACK_SIZE, sense_thread, NULL, NULL, NULL,
                SENSE_THREAD_PRIORITY, 0, 0);
