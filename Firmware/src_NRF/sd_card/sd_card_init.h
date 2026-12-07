/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_init.h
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
 * @file sd_card_init.h
 * @brief SD Card Initialization Functions
 */

#ifndef SD_CARD_INIT_H
#define SD_CARD_INIT_H

#include "sd_card_functions.h"

/**
 * @brief One-time SD card + filesystem bring-up.
 *
 * Mounts the FAT filesystem over the SPI3-attached SD card (see
 * SENSEI_SD_Shield.overlay's zephyr,sdhc-spi-slot/zephyr,sdmmc-disk nodes --
 * this file never touches SPI directly, Zephyr's disk/fs subsystem does)
 * and pre-computes the first session filename. Called on the first SD
 * medium request (core/medium.c, SET_BOARD_CONFIG), until it succeeds --
 * NOT per recording session. Per-session file open/close is
 * sd_card_session_start()/sd_card_session_stop() (sd_card_appl.h).
 *
 * @return 0 on success, negative errno on failure (no card, mount error).
 */
int sd_card_init(void);

/**
 * @brief sd_card_init() for the USB file access (CONFIG_BIOGAP_USB_FILES): a
 * card without a FAT/exFAT file system is refused (-ENODEV) instead of
 * formatted. Later sd_card_init() calls are not affected.
 */
int sd_card_init_no_format(void);

#endif // SD_CARD_INIT_H
