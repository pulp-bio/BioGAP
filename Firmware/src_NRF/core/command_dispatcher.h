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
 * @brief Send a data/response packet over whichever transport(s) the GUI
 * selected via SET_BOARD_CONFIG (communication_medium, connectivity_commands.h).
 *
 * Replaces the old #ifndef CONFIG_WI_FI / #else compile-time choice between
 * send_data_ble() and add_data_to_esp_send_buffer() with a runtime one, so
 * a single firmware image can serve either transport without a reflash.
 *
 * SD / SD_AND_BLE: routes to sd_card_queue_data() (sd_card/sd_card_appl.h),
 * currently a stub -- see its doc comment. SD_AND_BLE also sends over BLE.
 * Only compiled when CONFIG_NRF_SD is enabled.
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
 * SD / SD_AND_BLE: see dispatch_data() -- same sd_card_queue_data() routing.
 *
 * @param data Packet bytes to send.
 * @param size Number of bytes in data.
 */
void dispatch_stream_data(uint8_t *data, uint16_t size);

typedef struct {
    bool emg_enabled;
    bool eeg_enabled;
    bool ppg_enabled;
    bool mmwave_enabled;
    bool wulpus_enabled;
    bool wifi_enabled;
    bool sd_enabled;
} nrf_shield_state_t;

/* Defined in command_dispatcher.c, set by the SET_BOARD_CONFIG handler after
 * the GUI's first post-connection command; read by main.c to decide which
 * shield(s) to power up and initialize. */
extern nrf_shield_state_t nrf_shield_state;

#endif // COMMAND_DISPATCHER_H