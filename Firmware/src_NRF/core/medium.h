/*
 * ----------------------------------------------------------------------
 *
 * File: medium.h
 *
 * Last edited: 02.12.2026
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

#ifndef MEDIUM_H
#define MEDIUM_H

#include <stdbool.h>
#include <stdint.h>

#include "core/connectivity_commands.h"

/**
 * @brief True if no stream of any subsystem is running.
 * - EMG/EEG (ADS), IMU, mic, WULPUS, PPG, mmWave, Sense, dummy, SD fill
 *   test, open SD session
 * - every new sensor must be added here (point of failure)
 */
bool medium_streams_idle(void);

/**
 * @brief SET_BOARD_CONFIG (52): switch the communication medium.
 * - busy -> BOARD_CFG_RESULT_BUSY, nothing changed
 * - SD*: mounts the card on demand (3 s settle + sd_card_init(), blocking)
 * - WIFI: wifi_bringup_once(exg) (ExG rails + ESP handshake, blocking)
 * - WIFI refused while SD is active/mounted and vice versa (shared pins)
 * - same medium again -> OK at once
 * @param medium data_save_medium wire value (1..5)
 * @param exg    BOARD_CFG_EXG_* (WiFi power sequencing)
 * @return BOARD_CFG_RESULT_*; communication_medium holds the active medium
 */
uint8_t medium_set(uint8_t medium, uint8_t exg);

#endif // MEDIUM_H
