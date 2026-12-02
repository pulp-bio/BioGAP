/*
 * ----------------------------------------------------------------------
 *
 * File: medium.c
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

/* Communication medium state + bring-up, moved out of main.c (no
 * behaviour change). */

#include "core/medium.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "bsp/power/power.h"
#include "core/command_dispatcher.h"
#if defined(CONFIG_WI_FI)
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#include "wifi_sd_shield/wifi_sd_shield_inits.h"
#endif
#if defined(CONFIG_NRF_SD)
#include "sd_card/sd_card_init.h"
#endif

LOG_MODULE_REGISTER(medium, LOG_LEVEL_INF);

// Selection of desired communication medium
data_save_medium communication_medium = NONE;

int medium_boot_bringup(void) {
  int ret = 0;

  while (communication_medium == NONE) {
    // stay here until we decide what type of communication medium we want to use (BLE, WiFi/SD, SD-only, BLE + SD)
    // this is controlled by the command dispatcher
    k_msleep(1);

    // just for now hard coded
    communication_medium = SD_AND_BLE_PREVIEW; // hard-coded until biogui sends SET_BOARD_CONFIG (52)
    nrf_shield_state.emg_enabled = true;
    nrf_shield_state.eeg_enabled = false;
  }

  switch (communication_medium) {
  case BLE:
    LOG_INF("Communication medium: BLE");
    break;
  case WIFI:

    LOG_INF("Communication medium: WiFi/SD shield");
    // Important, we need to power up the ExG shield before we can use the WiFi/SD shiled

    // ensure that either EMG or EEG shield is powered up (power sequencing is different)
    if (nrf_shield_state.eeg_enabled && !nrf_shield_state.emg_enabled) {
      LOG_INF("Powering EEG rails (VA1/VD1)");
      ret = power_exg_on(0);
      if (ret != 0) {
        LOG_ERR("Failed to power EEG rails: %d", ret);
        return ret;
      }
    }
    if (nrf_shield_state.emg_enabled && !nrf_shield_state.eeg_enabled) {
      LOG_INF("Powering EMG rails (VA0/VD0)");
      ret = power_exg_on(1);
      if (ret != 0) {
        LOG_ERR("Failed to power EMG rails: %d", ret);
        return ret;
      }
    }
#if defined(CONFIG_WI_FI)
    LOG_INF("Initializing Wi-Fi/SD shield...");
    ret = wifi_sd_shield_cs_init();
    if (ret != 0) {
      LOG_ERR("Wi-Fi/SD shield initialization failed: %d", ret);
      return ret;
    }

    ret = initial_handshake_nrf_esp();
    if (ret != 0) {
      LOG_ERR("Initial handshake with ESP32 failed: %d", ret);
      return ret;
    }

    LOG_INF("Wi-Fi/SD shield initialized");
#else
    LOG_ERR("communication_medium=WIFI selected, but CONFIG_WI_FI is not compiled into this firmware");
    return -ENOTSUP;
#endif

    break;

  case SD:
  case SD_AND_BLE:
  case SD_AND_BLE_PREVIEW:
    LOG_INF("Communication medium: %s",
            communication_medium == SD         ? "SD shield" :
            communication_medium == SD_AND_BLE ? "SD shield + BLE" :
                                                 "SD shield + BLE preview");
    k_msleep(3000); // wait a second to let the SD card settle after power-up

    /* One-time mount + first-session-filename bring-up (sd_card_init.c).
     * Per-recording-session file open/close is handled separately, on
     * each streaming START/STOP command (sd_card_stream_started()/
     * sd_card_stream_stopped(), sd_card_appl.c). */
    LOG_INF("Initializing SD card...");
#if defined(CONFIG_NRF_SD)

    ret = sd_card_init();
    if (ret != 0) {
      LOG_ERR("SD card init failed: %d", ret);
      //return ret;
    }
    /* Let the write thread's main loop start; it still won't do anything
     * until the first session file is actually opened. */

    k_sem_give(&sd_card_start_sem);
#endif
    break;

  default:
    LOG_ERR("Invalid communication medium selected");
    return -1;
  }

  return 0;
}
