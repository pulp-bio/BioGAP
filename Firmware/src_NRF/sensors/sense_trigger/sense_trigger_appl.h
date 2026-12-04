/*
 * ----------------------------------------------------------------------
 *
 * File: sense_trigger_appl.h
 *
 * Last edited: 21.10.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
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
 * @file sense_trigger_appl.h
 * @brief Sense-Trigger Application Interface (external sync I/O)
 *
 * Synchronizes BioGAP recordings with an external acquisition system (e.g.
 * OptiTrack eSync2) through two spare GPIOs of the SENSEI_Sense_Trigger
 * shield:
 * - TRIGGER (P0.18, output): starts/stops the external recording. Driven
 *   from the optional trigger byte of START/STOP_SENSE_STREAMING.
 * - SENSE (P0.17, input): every selected edge of the external sync signal
 *   is timestamped in the GPIO ISR and streamed as a sense packet.
 *
 * Timestamps use the same clock as the ExG/WULPUS/IMU packet timestamps
 * (k_cyc_to_us_floor32(k_cycle_get_32()), µs, uint32): sense events can be
 * placed directly on the EMG/US timeline offline.
 * - Resolution: one cycle of the 32.768 kHz system clock (~30.5 µs)
 * - Wraps every 2^32 µs (~71.6 min), like the other packet timestamps
 *
 * ## Sense packet (SENSE_PCKT_SIZE = 211 bytes)
 *
 * | Byte    | Field                                   | Type      |
 * |---------|-----------------------------------------|-----------|
 * | 0       | Header (SENSE_PCKT_HEADER, 0x58)        | uint8     |
 * | 1-2     | Packet counter                          | uint16 LE |
 * | 3       | Number of valid events N (0..40)        | uint8     |
 * | 4-203   | 40 event slots, 5 bytes each:           |           |
 * |         |   +0..3 edge timestamp (µs)             | uint32 LE |
 * |         |   +4    pin level after the edge (0/1)  | uint8     |
 * | 204-209 | Reserved, zero                          |           |
 * | 210     | Trailer (SENSE_PCKT_TAILER, 0x59)       | uint8     |
 *
 * - Same 211 B as ExG / WULPUS BLE chunks: BioGUI reads fixed-size packets,
 *   so a combined EMG+US+sense stream needs one packet size
 * - Only the first N slots are valid; the rest are zero. A packet is sent
 * when full, after SENSE_FLUSH_TIMEOUT_MS without filling, and once more on
 * stop for any remaining events, so no event is held back indefinitely.
 *
 * ## Commands (core/connectivity_commands.h)
 *
 * Payload bytes are 1-based (never 0x00): a zero byte was found to make the
 * whole command vanish in the BLE dongle's serial bridge.
 * - START_SENSE_STREAMING (57): [57, edge, (trigger)]
 *   - edge: sense_edge_t (1 rising, 2 falling, 3 both); rising if omitted
 *   - trigger (optional): sense_trigger_level_t, applied after the SENSE
 *     input is armed, so the first external sync edge is not missed
 * - STOP_SENSE_STREAMING (58): [58, (trigger)]
 *   - trigger (optional): applied before the last events are flushed
 */

#ifndef SENSE_TRIGGER_APPL_H
#define SENSE_TRIGGER_APPL_H

#include <stdbool.h>
#include <stdint.h>

/*==============================================================================
 * Configuration
 *============================================================================*/

/** @brief Sense packet header byte (unique among streaming packet headers) */
#define SENSE_PCKT_HEADER 0x58

/** @brief Sense packet trailer byte */
#define SENSE_PCKT_TAILER 0x59

/** @brief Bytes per event slot: uint32 timestamp (µs) + uint8 pin level */
#define SENSE_EVT_SIZE 5

/** @brief Event slots per packet (fits the 244-byte BLE payload limit) */
#define SENSE_EVTS_PER_PCKT 40

/** @brief Offset of the valid-event count byte */
#define SENSE_PCKT_COUNT_OFF 3

/** @brief Offset of the first event slot */
#define SENSE_PCKT_EVT_OFF 4

/** @brief Zero padding before the trailer (pads the packet to 211 B) */
#define SENSE_PCKT_RESERVED 6

/** @brief Total sense packet size: header + counter + count + slots + reserved + trailer
 *  - 211 B = EXG_PCK_LNGTH = WULPUS BLE chunk size */
#define SENSE_PCKT_SIZE \
  (SENSE_PCKT_EVT_OFF + SENSE_EVTS_PER_PCKT * SENSE_EVT_SIZE + SENSE_PCKT_RESERVED + 1)

/**
 * @brief Max time a non-full packet is held before being sent (ms)
 *
 * Bounds the delivery latency of sparse events (e.g. a 120 Hz camera sync
 * fills a packet only every ~330 ms).
 */
#define SENSE_FLUSH_TIMEOUT_MS 100

/** @brief ISR -> thread event queue depth (events) */
#define SENSE_EVT_QUEUE_LEN 64

/** @brief Max time sense_stop_streaming() waits for the final flush (ms) */
#define SENSE_STOP_TIMEOUT_MS 500

#define SENSE_THREAD_STACK_SIZE 1536
#define SENSE_THREAD_PRIORITY 5

/*==============================================================================
 * Type Definitions
 *============================================================================*/

/**
 * @enum sense_edge_t
 * @brief SENSE input edge selection (wire values of START_SENSE_STREAMING)
 *
 * 1-based on purpose: payload bytes must never be 0x00 (see file header).
 */
typedef enum {
  SENSE_EDGE_RISING = 1,  /**< Timestamp rising edges only (level byte = 1) */
  SENSE_EDGE_FALLING = 2, /**< Timestamp falling edges only (level byte = 0) */
  SENSE_EDGE_BOTH = 3,    /**< Timestamp both edges (level byte read in ISR) */
} sense_edge_t;

/**
 * @enum sense_trigger_level_t
 * @brief TRIGGER output level (wire values of the optional trigger byte)
 *
 * 1-based on purpose: payload bytes must never be 0x00 (see file header).
 */
typedef enum {
  SENSE_TRIGGER_LOW = 1,  /**< Drive TRIGGER low */
  SENSE_TRIGGER_HIGH = 2, /**< Drive TRIGGER high */
} sense_trigger_level_t;

/**
 * @enum sense_state_t
 * @brief Sense-Trigger streaming state
 */
typedef enum {
  SENSE_STATE_IDLE,      /**< SENSE interrupt disarmed, thread waiting for start */
  SENSE_STATE_STREAMING, /**< SENSE interrupt armed, events being packetized */
  SENSE_STATE_STOPPING,  /**< Interrupt disarmed, flushing remaining events */
  SENSE_STATE_ERROR      /**< Initialization failed, streaming unavailable */
} sense_state_t;

/*==============================================================================
 * Function Declarations
 *============================================================================*/

/**
 * @brief Initialize the TRIGGER and SENSE GPIOs
 *
 * - TRIGGER: output, driven low
 * - SENSE: input, callback registered, interrupt left disarmed until
 *   sense_start_streaming() (no stale edges are queued while idle)
 *
 * Call once at boot.
 *
 * @return 0 on success, negative errno on failure (state -> SENSE_STATE_ERROR)
 */
int sense_trigger_init(void);

/**
 * @brief Start timestamping SENSE edges
 *
 * Discards any queued events, resets the packet counter, arms the SENSE
 * interrupt on @p edge and wakes the sense thread.
 *
 * @param edge Edge selection (wire value, see sense_edge_t)
 * @return 0 on success
 * @return -EINVAL if @p edge is not a valid sense_edge_t
 * @return -EBUSY if already streaming
 * @return -ENODEV if sense_trigger_init() failed or was not called
 */
int sense_start_streaming(uint8_t edge);

/**
 * @brief Stop timestamping SENSE edges and flush the remaining events
 *
 * Disarms the SENSE interrupt, then blocks (up to SENSE_STOP_TIMEOUT_MS)
 * until the sense thread has sent every queued event, so the final packet
 * is dispatched before the caller closes the SD session.
 *
 * @return 0 on success
 * @return -EALREADY if not streaming
 * @return -ETIMEDOUT if the final flush did not complete in time
 */
int sense_stop_streaming(void);

/**
 * @brief Drive the TRIGGER output from a command's trigger byte
 *
 * @param level Wire value (see sense_trigger_level_t)
 * @return 0 on success, -EINVAL on an invalid wire value, negative errno
 *         from the GPIO driver otherwise
 */
int sense_trigger_set(uint8_t level);

/**
 * @brief Number of SENSE events dropped because the ISR queue was full
 *
 * Reset by sense_start_streaming(). Non-zero means the edge rate exceeded
 * what the sense thread could drain.
 *
 * @return Dropped event count for the current/last session
 */
uint32_t sense_get_drop_count(void);

/** @brief True while SENSE is armed or flushing (idle check, core/medium.c) */
bool sense_is_streaming(void);

#endif /* SENSE_TRIGGER_APPL_H */
