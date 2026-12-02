/*
 * ----------------------------------------------------------------------
 *
 * File: board_init.h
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

#ifndef BOARD_INIT_H
#define BOARD_INIT_H

/**
 * @brief Board bring-up: PMIC/power thread, USB CDC, charger, GAP9.
 * @return 0 on success, non-zero -> main() returns (as before the split).
 */
int board_init(void);

/** @brief Start BLE advertising (BLE = control channel). */
void ble_start(void);

/**
 * @brief Debug GPIO (P0.12) init, then driven high: "main thread started".
 * @return 0 on success, negative on error.
 */
int board_debug_gpio_start(void);

/** @brief PMIC soft-reset button handling, called from the idle loop. */
void board_handle_soft_reset(void);

#endif // BOARD_INIT_H
