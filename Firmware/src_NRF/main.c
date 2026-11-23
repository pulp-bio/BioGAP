/*
 * ----------------------------------------------------------------------
 *
 * File: main.c
 *
 * Last edited: 29.07.2026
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

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/logging/log_ctrl.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/usbd.h>

#include "bsp/power/power.h"
#include "bsp/pwr_bsp.h"
#include "pwr/pwr.h"
#include "pwr/pwr_common.h"
#include "max77654.h"

#include "afe/ads_appl.h"
#include "afe/ads_spi.h"
#include "ble/ble_appl.h"
#include "core/command_dispatcher.h"
#include "core/common.h"
#include "sensors/imu/imu_appl.h"
#include "sensors/mic/mic_appl.h"
#include "sensors/eeg/eeg_appl.h"
#include "sensors/emg/emg_appl.h"
#if defined(CONFIG_SENSOR_PPG_NEW)
  #include "sensors/ppg_new/ppg_new_appl.h"
#endif
#if defined(CONFIG_SENSOR_WULPUS)
  #include "sensors/wulpus/wulpus_appl.h"
#endif
#if defined(CONFIG_SENSOR_MMWAVE)
#include "sensors/mmWave/mmWave_appl.h"
#endif
#if defined(CONFIG_WI_FI)
  #include "wifi_sd_shield/wifi_sd_shield_inits.h"
  #include "wifi_sd_shield/wifi_sd_shield_appl.h"
#endif
#if defined(CONFIG_DUMMY_SENSOR)
  #include "sensors/dummy_sensor/dummy_sensor_appl.h"
#endif
#if defined(CONFIG_NRF_SD)
  #include "sd_card/sd_card_init.h"
#endif
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
  #include "sensors/sense_trigger/sense_trigger_appl.h"
#endif

// Selection of desired communication medium
data_save_medium communication_medium = NONE;
// Inter-board hardware synchronization
#include "core/board_sync.h"

static const struct device *const uart_dev = DEVICE_DT_GET_ONE(zephyr_cdc_acm_uart);

LOG_MODULE_REGISTER(main, LOG_LEVEL_INF);

#define UART_BUF_SIZE 40
#define MINIMAL_STACK_SIZE 1024

struct uart_data_t {
  void *fifo_reserved;
  uint8_t data[UART_BUF_SIZE];
  uint16_t len;
};

void z_fatal_error(unsigned int reason, const z_arch_esf_t *esf) {
  LOG_INF("Fatal error occurred: %d", reason);
  while (1) {
    // Halt here for debugging
  }
}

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

int debug_gpio_init(void)
{
    if (!device_is_ready(gpio0_dev)) {
        return -ENODEV;
    }

    return gpio_pin_configure(gpio0_dev, DEBUG_GPIO, GPIO_OUTPUT_INACTIVE);
}






int main(void) {
  int ret = 0;

  LOG_INIT();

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
    return 0;
  }

  if (usb_enable(NULL)) {
    return 0;
  }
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
    } 
    else {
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

  
  /* Default: BLE advertising starts after all shields have been initialized */
  struct uart_data_t *buf = k_malloc(sizeof(*buf));
  if (buf == NULL) {
      LOG_ERR("Failed to allocate UART data buffer");
      return -ENOMEM;
  }

  LOG_INF("Starting BLE advertisements...");
  start_bluetooth_adverts();


  LOG_INF("Initilizing debug GPIO...");
  if (debug_gpio_init() != 0) {
      LOG_ERR("Debug GPIO initialization failed");
      return -1;
  }

  gpio_pin_set(gpio0_dev, DEBUG_GPIO, 1); // Set debug GPIO high to indicate that the main thread has started
  while(communication_medium == NONE) {
    // stay here until we decide what type of communication medium we want to use (BLE, WiFi/SD, SD-only, BLE + SD)
    // this is controlled by the command dispatcher 
    k_msleep(1);

    // just for now hard coded
    communication_medium = SD_AND_BLE_PREVIEW; // hard-coded until biogui sends SET_BOARD_CONFIG (52)
    nrf_shield_state.emg_enabled = true;
    nrf_shield_state.eeg_enabled = false;
  }

  /* TO-DO: have a dedicated file for this, otherwise the code explodes. maybe in core folder*/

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
      //k_sem_give(&sd_card_start_sem);
    
    default:
      LOG_ERR("Invalid communication medium selected");
      return -1;
  }

  LOG_INF("Main thread started");
  while (1) {
    k_msleep(1000); // Main thread can sleep now, all the work is handeled by other threads
    //gpio_pin_set_dt(&ppg_sync_gpio, 1);
    //k_msleep(1000);
    //gpio_pin_set_dt(&ppg_sync_gpio, 0);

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
  return 0;
}
