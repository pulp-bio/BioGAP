/*
 * ----------------------------------------------------------------------
 *
 * File: board_init.c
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

/* Board bring-up, moved out of main.c (no behaviour change):
 * - PMIC/power thread + measurement gates, USB CDC, charger, GAP9
 * - BLE advertising start
 * - debug GPIO, PMIC soft-reset handling for the idle loop */

#include "core/board_init.h"

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/usb/usb_device.h>

#include "bsp/power/power.h"
#include "bsp/pwr_bsp.h"
#include "pwr/pwr.h"
#include "pwr/pwr_common.h"
#include "max77654.h"

#include "afe/ads_appl.h"
#include "ble/ble_appl.h"
#include "ble/bluetooth.h"
#if defined(CONFIG_SENSOR_MMWAVE)
#include "sensors/mmWave/mmWave_appl.h"
#endif
#if defined(CONFIG_BIOGAP_USB_FILES)
#include "usb/usb_files.h"
#endif

LOG_MODULE_REGISTER(board_init, LOG_LEVEL_INF);

static const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

/** @brief ExG acquisition is disturbed by I2C READ transactions from the PMIC
 * (measured with the CONFIG_PMIC_NOISE_TEST sweep: reads inject noise
 * bursts into EEG/EMG - the PMIC sinks the SDA pull-up current through its
 * die ground - while writes and AMUX/SAADC measurements are clean). While
 * the ADS streams, the power thread therefore runs read-free quiet cycles:
 * battery voltage/SoC/currents stay live, status flags and charger
 * operations are frozen until the stream stops. */
/* The mmWave shield's power-enable pin is also the battery-monitor ADC input
 * (P0.07 / SAADC AIN3), so while the radar is powered a measurement would
 * sample its enable level instead of the battery. Gating the measurement is
 * what makes the pin sharing safe: Zephyr's SAADC driver re-applies the channel
 * input on every read, so simply disconnecting the input once would not hold. */
static bool pmic_measurements_allowed(void) {
  if (ads_get_function() == ADS_READ) {
    return false;
  }
#if defined(CONFIG_SENSOR_MMWAVE)
  if (mmWave_is_powered()) {
    return false;
  }
#endif
  return true;
}

/* The measurement gate above only suppresses the power thread's *full* cycles;
 * while it vetoes, the thread still runs reduced "quiet" cycles that keep
 * measuring, on the reasoning that AMUX/SAADC measurements are electrically
 * clean. That reasoning does not hold when the ADC pin is not the ADC's to use:
 * a quiet cycle 120 s into a radar session re-applied the channel input, which
 * switched P0.07 to analog mode, dropped the GPIO drive holding the shield on,
 * and powered the radar off mid-stream.
 *
 * Deliberately independent of the ADS check: ExG streaming has no claim on this
 * pin, so quiet-cycle telemetry stays live through ExG sessions. */
static bool battery_adc_available(void) {
#if defined(CONFIG_SENSOR_MMWAVE)
  return !mmWave_is_powered();
#else
  return true;
#endif
}

#define DEBUG_GPIO 12

static const struct device *gpio0_dev = DEVICE_DT_GET(DT_NODELABEL(gpio0));

static int debug_gpio_init(void) {
  if (!device_is_ready(gpio0_dev)) {
    return -ENODEV;
  }

  return gpio_pin_configure(gpio0_dev, DEBUG_GPIO, GPIO_OUTPUT_INACTIVE);
}

int board_init(void) {
  LOG_INF("LED Test on %s", CONFIG_BOARD);

  if (pwr_init()) {
    LOG_ERR("PWR Init failed!");
  }

#if defined(CONFIG_MMWAVE_ZEPHYR_SPI)
  /* Radar-only image: configure the full PMIC rail set at boot, as the
   * standalone BGT60TR13C firmware does. BioGAP normally never calls this --
   * it leaves VD0/VD1/VD2/VA0 at whatever the PMIC powers up with and only
   * brings up what a given shield needs -- but the radar was validated against
   * this complete configuration (VD0 3.3 V, VD1 2.8 V, VD2 3.3 V, VA0 3.3 V,
   * 1 A peak), and VD2 in particular is its digital supply.
   *
   * Deliberately not done in the shared-bus build, where it would change the
   * rails the ExG path runs on. */
  LOG_INF("Configuring PMIC rails for the radar...");
  if (pwr_bsp_start()) {
    LOG_ERR("PWR BSP Start failed!");
  }
#endif

  if (!device_is_ready(uart_dev)) {
    LOG_ERR("CDC ACM device not ready");
    return 1;
  }

  if (usb_enable(NULL)) {
    return 1;
  }
#if defined(CONFIG_BIOGAP_USB_FILES) && !defined(CONFIG_BIOGAP_USB_STREAM)
  usb_files_port_init();
#endif
  LOG_INF("USB enabled");

  pwr_charge_enable();

  pwr_set_measurement_gate(pmic_measurements_allowed);
  pwr_set_adc_gate(battery_adc_available);
  if (pwr_start()) {
    LOG_ERR("PWR Start failed!");
  }

#if defined(CONFIG_GAP9)
  LOG_INF("Powering GAP9...");
  gap9_pwr(true);
  LOG_INF("GAP9 powered up");
#endif

  return 0;
}

void ble_start(void) {
  /* Default: BLE advertising starts after all shields have been initialized */
  LOG_INF("Starting BLE advertisements...");
  start_bluetooth_adverts();
}

int board_debug_gpio_start(void) {
  LOG_INF("Initilizing debug GPIO...");
  if (debug_gpio_init() != 0) {
    LOG_ERR("Debug GPIO initialization failed");
    return -1;
  }

  gpio_pin_set(gpio0_dev, DEBUG_GPIO, 1); // Set debug GPIO high to indicate that the main thread has started
  return 0;
}

void board_handle_soft_reset(void) {
  if (flag_isr_soft_reset) {
    // Soft reset the device
    // Put PMIC into factory reset
    // do a nop in a busy for loop for 100ms to allow the PMIC to process the command
    volatile int i;
    for (i = 0; i < 10000000; i++) {
      __asm__ volatile("nop");
    }

    int ret = max77654_factory_ship_mode(&pmic_h);
    if (ret != 0) {
      LOG_ERR("Failed to soft reset PMIC (error %d)", ret);
    } else {
      LOG_INF("PMIC soft reset triggered");
    }
    flag_isr_soft_reset = 0;
    for (i = 0; i < 10000000; i++) {
      __asm__ volatile("nop");
    }
  }
}
