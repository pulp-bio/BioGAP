/*
 * ----------------------------------------------------------------------
 *
 * File: sensors_init.c
 *
 * Last edited: 02.12.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Philip Wiese (wiesep@iis.ee.ethz.ch), ETH Zurich
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
 * - Giovanni Pollo (giovanni.pollo@polito.it), Politecnico di Torino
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

/* Sensor init, moved out of main.c (no behaviour change). */

#include "core/sensors_init.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "afe/ads_appl.h"
#include "afe/ads_spi.h"
#include "core/board_sync.h"
#include "sensors/imu/imu_appl.h"
#include "sensors/mic/mic_appl.h"
#include "spi/spi_a.h"
#if defined(CONFIG_SENSOR_PPG_NEW)
#include "sensors/ppg_new/ppg_new_appl.h"
#endif
#if defined(CONFIG_SENSOR_WULPUS)
#include "sensors/wulpus/wulpus_appl.h"
#endif
#if defined(CONFIG_SENSOR_MMWAVE)
#include "sensors/mmWave/mmWave_appl.h"
#endif
#if defined(CONFIG_DUMMY_SENSOR)
#include "sensors/dummy_sensor/dummy_sensor_appl.h"
#endif
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
#include "sensors/sense_trigger/sense_trigger_appl.h"
#endif

LOG_MODULE_REGISTER(sensors_init, LOG_LEVEL_INF);

int sensors_init(void) {
  int ret = 0;

  // Initialize SPIA bus (SPIM4)
  if (init_spi_a_bus() != 0) {
    LOG_ERR("SPI_A bus init failed");
    return -1;
  }

  /* Initialize the shared ADS1298 interface. */
#if IS_ENABLED(CONFIG_SENSOR_EEG) || IS_ENABLED(CONFIG_SENSOR_EMG)
  LOG_INF("Initializing ADS DRDY GPIOs...");
  ret = ads_dr_init();
  if (ret != 0) {
    LOG_ERR("ADS DRDY GPIO initialization failed: %d", ret);
    return ret;
  }

  LOG_INF("Initializing ADS SPI pins...");
  ret = init_ads_spi_pins();
  if (ret != 0) {
    LOG_ERR("ADS SPI pin initialization failed: %d", ret);
    return ret;
  }
#endif

#if defined(CONFIG_DUMMY_SENSOR)
  LOG_INF("Initializing Dummy Sensor...");
  if (dummy_sensor_init() != 0) {
    LOG_ERR("Dummy sensor initialization failed");
  } else {
    LOG_INF("Dummy sensor initialized");
  }
#endif

  // Initialize microphone
  LOG_INF("Initializing microphone...");
  if (mic_init() != 0) {
    LOG_WRN("Microphone initialization failed - mic streaming disabled");
  } else {
    LOG_INF("Microphone initialized");
  }

  // Initialize IMU (LSM6DSV16BX accelerometer + gyroscope)
  LOG_INF("Initializing IMU...");
  if (imu_init() != 0) {
    LOG_WRN("IMU initialization failed - IMU streaming disabled");
  } else {
    LOG_INF("IMU initialized");
  }

#if defined(CONFIG_SENSOR_PPG_NEW)
  // Initialize multi-PPG subsystem (MAXM86161 × N via TCA9548A MUX)
  LOG_INF("Initializing PPG subsystem...");
  if (ppg_new_init() != 0) {
    LOG_WRN("PPG init failed - PPG streaming disabled");
  } else {
    LOG_INF("PPG subsystem initialized");
  }
#endif

#if defined(CONFIG_SENSOR_WULPUS)
  // Initialize WULPUS ultrasound sensor interface (MSP430 SPI bridge).
  // Only nRF-side GPIOs/SPI are set up here; the shield rails (VA0/VD0/VD2,
  // incl. the 5 V boost) are powered on demand when the first WULPUS config
  // arrives via BLE (see wulpus_set_msp_config), so they stay off during
  // EEG/EMG-only sessions.
  LOG_INF("Initializing WULPUS...");
  wulpus_init();
  LOG_INF("WULPUS initialized");
#endif

  // Initialize inter-board synchronization
  LOG_INF("Initializing board sync...");
  if (board_sync_init() != 0) {
    LOG_WRN("Board sync initialization failed - inter-board sync disabled");
  } else {
    LOG_INF("Board sync initialized");
  }

#if defined(CONFIG_SENSOR_MMWAVE)
  // Initialize the mmWave radar interface (BGT60TR13C on the shared SPI_A
  // bus). Only the nRF-side GPIOs and the SPI transport come up here; the
  // shield's power rail stays off until TURN_ON_MMWAVE arrives, so the
  // battery-monitor ADC keeps the shared P0.07 pin during other sessions.
  LOG_INF("Initializing mmWave radar...");
  if (mmWave_HW_init() != 0) {
    LOG_WRN("mmWave initialization failed - mmWave streaming disabled");
  } else {
    LOG_INF("mmWave radar initialized");
  }
#endif

#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
  // Initialize the Sense-Trigger GPIOs (TRIGGER out driven low, SENSE in
  // with its interrupt disarmed until START_SENSE_STREAMING)
  LOG_INF("Initializing Sense-Trigger...");
  if (sense_trigger_init() != 0) {
    LOG_WRN("Sense-Trigger initialization failed - sense streaming disabled");
  } else {
    LOG_INF("Sense-Trigger initialized");
  }
#endif

  return ret;
}
