/*
 * ----------------------------------------------------------------------
 *
 * File: ble_preview.h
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

#ifndef BLE_PREVIEW_H
#define BLE_PREVIEW_H

/**
 * @file ble_preview.h
 * @brief BLE preview filter for communication_medium == SD_AND_BLE_PREVIEW
 *
 * - SD gets every packet; only the BLE copy is thinned (sanity-check stream)
 * - Packets are forwarded unmodified (original counter/timestamp kept), so
 *   BLE packets map 1:1 onto SD packets
 * - EXG: rate-gated to CONFIG_BLE_PREVIEW_EXG_HZ samples/s (any ADS rate)
 * - WULPUS: rate-gated to CONFIG_BLE_PREVIEW_US_FPS frames/s, round-robin
 *   over tx_rx_id so every configuration is refreshed in turn
 * - All other stream types (IMU, mic, sense-trigger, ...) pass through
 * - No reset needed: a timestamp jump (stop/restart) resyncs the gate;
 *   round-robin bookkeeping is rebuilt every round
 */

#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Decide whether a dispatch_stream_data() packet goes to BLE.
 *
 * - ISR-safe (called from the ADS DRDY path): arithmetic only, no locking
 * - Only EXG packets (header 0x55, 211 B) are gated; everything else -> true
 *
 * @param pkt  Packet bytes (header at [0], u32 LE timestamp at [3..6]).
 * @param size Packet length in bytes.
 * @return true to send over BLE, false to skip BLE (SD still gets it).
 */
bool ble_preview_pass_stream(const uint8_t *pkt, uint16_t size);

/**
 * @brief Decide whether a WULPUS frame (all 4 BLE chunks) goes to BLE.
 *
 * - Call once per frame, from the WULPUS forward thread only
 * - Frame is atomic: caller sends all 4 chunks or none
 *
 * @param tx_rx_id Frame's TX/RX configuration index (SPI payload byte 1).
 * @param ts_us    Frame acquisition timestamp in microseconds.
 * @return true to send this frame over BLE.
 */
bool ble_preview_pass_us_frame(uint8_t tx_rx_id, uint32_t ts_us);

#endif // BLE_PREVIEW_H
