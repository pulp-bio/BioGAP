/*
 * ----------------------------------------------------------------------
 *
 * File: command_dispatcher.h
 *
 * Last edited: 07.05.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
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



#ifndef COMMAND_DISPATCHER_H
#define COMMAND_DISPATCHER_H

#include "connectivity_commands.h"
#include "core/common.h"
#include "afe/ads_appl.h"
#include "bsp/system_status/system_status.h"
#include "core/sync_streaming.h"
#include "wifi_sd_shield/wifi_sd_shield_defs.h"
#include <stdbool.h>
#include <stdint.h>

/**
 * @brief Process a command received from either transport (BLE or WiFi/SD)
 *
 * @param data Full received payload; data[0] is the command byte. Commands
 *             that need configuration bytes beyond the opcode (PPG_NEW,
 *             WULPUS) read them from data[1..size-1] -- callers that can
 *             only supply the opcode (e.g. the WiFi shield's fixed 4-byte
 *             command transaction) should still pass size >= 1, and those
 *             commands will fall back to their documented defaults.
 * @param size Number of valid bytes in data (>= 1).
 */
void handle_connectivity_command(const uint8_t *data, uint16_t size);

/**
 * @brief Send a command reply on the channel the command came from.
 * - from the BLE receive thread -> BLE, in every medium
 * - otherwise: ESP relay in WIFI mode, BLE in all other media
 * - never to SD (only stream data follows the medium)
 *
 * @param data Packet bytes to send.
 * @param size Number of bytes in data.
 */
void dispatch_data(uint8_t *data, uint16_t size);

/**
 * @brief Queue a streaming sensor packet for whichever transport(s) the GUI
 * selected via SET_BOARD_CONFIG (communication_medium, connectivity_commands.h).
 *
 * Replaces the old #if CONFIG_WI_FI / #else compile-time choice between
 * add_data_to_send_buffer() (BLE) and add_data_to_esp_send_buffer() (ESP
 * relay) at sensor streaming call sites (afe/ads_spi_data.c,
 * sensors/mic/mic_appl.c, etc.). Unlike dispatch_data(), both underlying
 * functions here are non-blocking queue-puts (K_NO_WAIT) -- safe to call
 * from ISR context (ads_spi_data.c does), which send_data_ble() is not
 * documented to be. Do not use dispatch_data() at a streaming call site.
 *
 * SD*: sd_card_queue_data(); SD_AND_BLE(_PREVIEW) also BLE, skipped while
 * BLE is disconnected (the SD recording continues).
 *
 * @param data Packet bytes to send.
 * @param size Number of bytes in data.
 */
void dispatch_stream_data(uint8_t *data, uint16_t size);

#endif // COMMAND_DISPATCHER_H