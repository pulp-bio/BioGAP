/*
 * ----------------------------------------------------------------------
 *
 * File: main.c
 *
 * Last edited: 02.12.2026
 *
 * Copyright (c) 2026 ETH Zurich and University of Bologna
 *
 * Authors:
 * - Philip Wiese (wiesep@iis.ee.ethz.ch), ETH Zurich
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
 * - Giovanni Pollo (giovanni.pollo@polito.it), Politecnico di Torino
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

/* Boot sequence only; the work lives in:
 * - core/board_init.c   PMIC/power, USB, GAP9, BLE start, debug GPIO, soft reset
 * - core/sensors_init.c nRF-side init of all compiled-in sensors
 * - core/medium.c       communication medium (SET_BOARD_CONFIG, on demand) */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>

#include "core/board_init.h"
#include "core/sensors_init.h"

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

void z_fatal_error(unsigned int reason, const z_arch_esf_t *esf) {
  LOG_INF("Fatal error occurred: %d", reason);
  while (1) {
    // Halt here for debugging
  }
}

int main(void) {
  int ret;

  LOG_INIT();

  ret = board_init();
  if (ret != 0) {
    return ret;
  }

  ret = sensors_init();
  if (ret != 0) {
    return ret;
  }

  ble_start();

  ret = board_debug_gpio_start();
  if (ret != 0) {
    return ret;
  }

  /* Medium: BLE at boot; SD/WiFi on demand via SET_BOARD_CONFIG (core/medium.c) */

  LOG_INF("Main thread started");
  while (1) {
    k_msleep(1000); // Main thread can sleep now, all the work is handeled by other threads
    board_handle_soft_reset();
  }
  return 0;
}
