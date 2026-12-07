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

/* Runtime communication medium (SET_BOARD_CONFIG, 52).
 * - BLE at every boot; BLE stays the control channel for BLE and SD media
 * - SD / WiFi brought up on demand, from the BLE receive thread (blocking:
 *   commands sent meanwhile stay queued in nus_rx_msgq)
 * - streams pick up the medium per packet via dispatch_stream_data() */

#include "core/medium.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "afe/ads_appl.h"
#include "bsp/power/power.h"
#include "sd_card/sd_card_appl.h"
#include "sensors/eeg/eeg_appl.h"
#include "sensors/emg/emg_appl.h"
#include "sensors/imu/imu_appl.h"
#include "sensors/mic/mic_appl.h"
#if defined(CONFIG_SENSOR_WULPUS)
#include "sensors/wulpus/wulpus_appl.h"
#endif
#if defined(CONFIG_SENSOR_PPG_NEW)
#include "sensors/ppg_new/ppg_new_appl.h"
#endif
#if defined(CONFIG_SENSOR_MMWAVE)
#include "sensors/mmWave/mmWave_appl.h"
#endif
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
#include "sensors/sense_trigger/sense_trigger_appl.h"
#endif
#if defined(CONFIG_DUMMY_SENSOR)
#include "sensors/dummy_sensor/dummy_sensor_appl.h"
#endif
#if defined(CONFIG_WI_FI)
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#include "wifi_sd_shield/wifi_sd_shield_inits.h"
#endif
#if defined(CONFIG_NRF_SD)
#include "sd_card/sd_card_init.h"
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/init.h>
#endif

LOG_MODULE_REGISTER(medium, LOG_LEVEL_INF);

/* BLE at boot, not persisted */
data_save_medium communication_medium = BLE;

/* Bring-up done this boot (pins stay claimed until reboot) */
static bool sd_mounted;
static bool wifi_up;

bool medium_streams_idle(void) {
  /* EMG/EEG: state flag + ADS read mode (covers STARTING/STOPPING) */
  if (emg_is_streaming() || eeg_is_streaming() || ads_get_function() == ADS_READ) {
    return false;
  }
  if (imu_is_streaming() || mic_is_streaming()) {
    return false;
  }
#if defined(CONFIG_SENSOR_WULPUS)
  if (wulpus_is_streaming()) {
    return false;
  }
#endif
#if defined(CONFIG_SENSOR_PPG_NEW)
  if (ppg_new_is_streaming()) {
    return false;
  }
#endif
#if defined(CONFIG_SENSOR_MMWAVE)
  if (mmWave_is_streaming()) {
    return false;
  }
#endif
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
  if (sense_is_streaming()) {
    return false;
  }
#endif
#if defined(CONFIG_DUMMY_SENSOR)
  if (dummy_sensor_is_streaming()) {
    return false;
  }
#endif
#if defined(CONFIG_NRF_SD)
  /* fill test + catch-all: any stream that opened an SD session */
  if (sd_fill_test_is_running() || session_file_open) {
    return false;
  }
#endif
  return true;
}

#if defined(CONFIG_NRF_SD)
/* SD chip select (SENSEI_SD_Shield: spi3 cs-gpios, P0.13). Zephyr's SPI
 * driver configures it as an output (high, inactive) at boot. P0.13 is also
 * QSPI IO0 to the base board's PSRAM, whose supply is off at idle, and a
 * driven level there costs about 0.8 mA. Until an SD mount is requested the
 * pin is an input with pull-up (card deselected, no measurable cost). The
 * SPI driver only sets the pin's level per transfer, so it is made an output
 * again right before the mount. Not done with CONFIG_WI_FI: there the QSPI
 * link to the ESP32 uses the same pins. */
#define SD_CS_RELEASE !IS_ENABLED(CONFIG_WI_FI) && DT_NODE_HAS_PROP(DT_NODELABEL(spi3), cs_gpios)
#if SD_CS_RELEASE
static const struct gpio_dt_spec sd_spi_cs = GPIO_DT_SPEC_GET_BY_IDX(DT_NODELABEL(spi3), cs_gpios, 0);

static int sd_cs_set(gpio_flags_t flags) {
  if (!gpio_is_ready_dt(&sd_spi_cs)) {
    return -ENODEV;
  }
  return gpio_pin_configure_dt(&sd_spi_cs, flags);
}

/* APPLICATION level: after the SPI driver (POST_KERNEL) has set the pin up */
static int sd_cs_release_at_boot(void) {
  int ret = sd_cs_set(GPIO_INPUT | GPIO_PULL_UP);
  if (ret != 0) {
    LOG_WRN("SD CS release failed: %d", ret);
  }
  return 0;
}
SYS_INIT(sd_cs_release_at_boot, APPLICATION, 99);
#endif

/* Mount once per boot; retried on the next request if it failed (card
 * inserted later). init: sd_card_init() or sd_card_init_no_format(). */
static int sd_ensure_mounted(int (*init)(void)) {
  if (sd_mounted) {
    return 0;
  }

  /* Card settle after power-up: the shield 3V3 comes up with the board
   * (S1, not fw-switched) -> only wait until 3 s after boot, not 3 s per
   * request (52 reply must stay below the host's 10 s timeout). */
  int64_t settle_ms = 3000 - k_uptime_get();
  if (settle_ms > 0) {
    k_msleep((int32_t)settle_ms);
  }

  /* One-time mount + first-session-filename bring-up (sd_card_init.c).
   * Per-recording-session file open/close is handled separately, on
   * each streaming START/STOP command (sd_card_stream_started()/
   * sd_card_stream_stopped(), sd_card_appl.c). */
  int ret;
#if SD_CS_RELEASE
  ret = sd_cs_set(GPIO_OUTPUT_INACTIVE);
  if (ret != 0) {
    LOG_ERR("SD CS configure failed: %d", ret);
    return ret;
  }
#endif

  LOG_INF("Initializing SD card...");
  ret = init();
  if (ret != 0) {
    LOG_ERR("SD card init failed: %d", ret);
#if SD_CS_RELEASE
    (void)sd_cs_set(GPIO_INPUT | GPIO_PULL_UP); /* idle again until the next try */
#endif
    return ret;
  }

  /* Let the write thread's main loop start; it still won't do anything
   * until the first session file is actually opened. */
  k_sem_give(&sd_card_start_sem);
  sd_mounted = true;
  return 0;
}

#if defined(CONFIG_BIOGAP_USB_FILES)
int medium_sd_mount_no_format(void) {
  if (communication_medium == WIFI || wifi_up) {
    return -EACCES; /* shared pins, see medium_set() */
  }
  return sd_ensure_mounted(sd_card_init_no_format);
}
#endif
#endif

#if defined(CONFIG_WI_FI)
/* Former boot-time WiFi bring-up (main.c), unchanged; once per boot. */
static int wifi_bringup_once(uint8_t exg) {
  int ret;

  if (wifi_up) {
    return 0;
  }

  LOG_INF("Communication medium: WiFi/SD shield");
  // Important, we need to power up the ExG shield before we can use the WiFi/SD shiled

  // ensure that either EMG or EEG shield is powered up (power sequencing is different)
  if (exg == BOARD_CFG_EXG_EEG) {
    LOG_INF("Powering EEG rails (VA1/VD1)");
    ret = power_exg_on(0);
    if (ret != 0) {
      LOG_ERR("Failed to power EEG rails: %d", ret);
      return ret;
    }
  }
  if (exg == BOARD_CFG_EXG_EMG) {
    LOG_INF("Powering EMG rails (VA0/VD0)");
    ret = power_exg_on(1);
    if (ret != 0) {
      LOG_ERR("Failed to power EMG rails: %d", ret);
      return ret;
    }
  }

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
  wifi_up = true;
  return 0;
}
#endif

uint8_t medium_set(uint8_t medium, uint8_t exg) {
  if (!medium_streams_idle()) {
    LOG_WRN("SET_BOARD_CONFIG refused: a stream is running");
    return BOARD_CFG_RESULT_BUSY;
  }
  if (exg < BOARD_CFG_EXG_EMG || exg > BOARD_CFG_EXG_NONE) {
    LOG_ERR("SET_BOARD_CONFIG: invalid exg %u", exg);
    return BOARD_CFG_RESULT_NOT_COMPILED;
  }

  switch (medium) {
  case BLE:
    break;

  case WIFI:
#if defined(CONFIG_WI_FI)
    /* P0.14-16: SD SPIM3 vs ESP CS/DRDY/SD CS (shared pins) */
    sd_fs_lock(); /* the USB file access must not mount the card meanwhile */
    if (medium_has_sd(communication_medium) || sd_mounted) {
      LOG_ERR("WiFi refused: SD shield active this boot (shared pins), reboot first");
      sd_fs_unlock();
      return BOARD_CFG_RESULT_HW_FAIL;
    }
    if (wifi_bringup_once(exg) != 0) {
      sd_fs_unlock();
      return BOARD_CFG_RESULT_HW_FAIL;
    }
    sd_fs_unlock();
    break;
#else
    LOG_ERR("WiFi requested, but CONFIG_WI_FI is not compiled into this firmware");
    return BOARD_CFG_RESULT_NOT_COMPILED;
#endif

  case SD:
  case SD_AND_BLE:
  case SD_AND_BLE_PREVIEW:
#if defined(CONFIG_NRF_SD)
    if (communication_medium == WIFI || wifi_up) {
      LOG_ERR("SD refused: WiFi shield active this boot (shared pins), reboot first");
      return BOARD_CFG_RESULT_HW_FAIL;
    }
    {
      sd_fs_lock();
      int ret = sd_ensure_mounted(sd_card_init);
      sd_fs_unlock();
      if (ret != 0) {
        return BOARD_CFG_RESULT_HW_FAIL;
      }
    }
    break;
#else
    LOG_ERR("SD requested, but CONFIG_NRF_SD is not compiled into this firmware");
    return BOARD_CFG_RESULT_NOT_COMPILED;
#endif

  default:
    LOG_ERR("SET_BOARD_CONFIG: invalid medium %u", medium);
    return BOARD_CFG_RESULT_NOT_COMPILED;
  }

  communication_medium = (data_save_medium)medium;
  LOG_INF("Communication medium: %s",
          medium == BLE        ? "BLE" :
          medium == WIFI       ? "WiFi/SD shield" :
          medium == SD         ? "SD shield" :
          medium == SD_AND_BLE ? "SD shield + BLE" :
                                 "SD shield + BLE preview");
  return BOARD_CFG_RESULT_OK;
}
