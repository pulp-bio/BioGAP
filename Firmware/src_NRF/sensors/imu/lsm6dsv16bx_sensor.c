/*
 * ----------------------------------------------------------------------
 *
 * File: lsm6dsv16bx_sensor.c
 *
 * Last edited: 08.07.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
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
 * @file lsm6dsv16bx_sensor.c
 * @brief LSM6DSV16BX Low-Level Driver Implementation
 *
 * This module provides low-level driver functions for the LSM6DSV16BX
 * 6-axis IMU (accelerometer + gyroscope). For high-level streaming
 * control, use the imu_appl.h API instead.
 */

#include "sensors/imu/lsm6dsv16bx_sensor.h"

#include "core/i2c_helpers.h"
#include "sensors/imu/driver/lsm6dsv16bx_reg.h"

#include <errno.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>

#include <zephyr/logging/log.h>

#include "core/common.h"

LOG_MODULE_DECLARE(sensors, LOG_LEVEL_INF);

/*==============================================================================
 * Private Definitions
 *============================================================================*/

#define LSM6DSV16BX_INT_NODE DT_NODELABEL(gpio_imu_int1)

/*==============================================================================
 * Private Variables
 *============================================================================*/

/** @brief GPIO spec for LSM6DSV16BX INT1 pin */
static const struct gpio_dt_spec lsm6dsv16bx_int_gpio = GPIO_DT_SPEC_GET(LSM6DSV16BX_INT_NODE, gpios);

/** @brief GPIO callback data */
static struct gpio_callback lsm6dsv16bx_cb_data;

/** @brief Semaphore signaled on INT1 interrupt (data ready) */
K_SEM_DEFINE(lsm6dsv16bx_drdy_sem, 0, 1);

/** @brief LSM6DSV16BX driver context */
static stmdev_ctx_t lsm6dsv16bx_ctx;

/** @brief I2C context for the sensor */
static i2c_ctx_t i2c_ctx;

/** @brief I2C device handle */
static const struct device *const i2c_dev = DEVICE_DT_GET(DT_ALIAS(i2ca));

/** @brief Flag indicating if sensor has been initialized */
static bool sensor_initialized = false;

/**
 * @brief FIFO entries waiting for their partner (accel <-> gyro)
 *
 * Accel and gyro of one time slot are separate FIFO entries with the same
 * tag counter; a drain can end between the two, so the first one is kept
 * here until the next drain.
 */
static lsm6dsv16bx_fifo_out_raw_t pending_xl;
static lsm6dsv16bx_fifo_out_raw_t pending_gy;
static bool pending_xl_valid = false;
static bool pending_gy_valid = false;

/** @brief Bytes per FIFO word: tag + 3 axes x 2 bytes */
#define FIFO_WORD_BYTES 7

/** @brief One IMU packet's FIFO words (the watermark), read in one I2C burst */
#define FIFO_BURST_BYTES (LSM6DSV16BX_FIFO_WTM_ENTRIES * FIFO_WORD_BYTES)

static uint8_t fifo_burst_buf[FIFO_BURST_BYTES];

/** @brief Actual 480 Hz ODR of this chip (mHz), from FREQ_FINE at start */
static uint32_t actual_odr_mhz = 480000U;

/*==============================================================================
 * Private Functions
 *============================================================================*/

/**
 * @brief GPIO interrupt callback for LSM6DSV16BX INT1 pin
 *
 * Called when the sensor signals data ready via INT1 pin.
 */
static void lsm6dsv16bx_irq_callback(const struct device *dev, struct gpio_callback *cb,
                                     uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  k_sem_give(&lsm6dsv16bx_drdy_sem);
}

/**
 * @brief Millisecond delay hook for the ST register driver
 */
static void lsm6dsv16bx_mdelay(uint32_t millisec) {
  k_msleep(millisec);
}

/** @brief Drop any half-paired FIFO entry (new session / after a flush) */
static void fifo_pairing_reset(void) {
  pending_xl_valid = false;
  pending_gy_valid = false;
}

/** @brief Unpack 3 little-endian int16 axes from a FIFO data block */
static void unpack_axes(const uint8_t data[6], int16_t out[3]) {
  for (int axis = 0; axis < 3; axis++) {
    out[axis] = (int16_t)((uint16_t)data[2 * axis] | ((uint16_t)data[2 * axis + 1] << 8));
  }
}

/**
 * @brief Read the FIFO level (entries) and the overrun flag
 *
 * Reads FIFO_STATUS1/2 directly: the ST driver's lsm6dsv16bx_fifo_status_get()
 * masks the level to 5 bits (max 31), while DIFF_FIFO is 9 bits (max 511).
 */
static int fifo_status_read(uint16_t *level, bool *overrun) {
  uint8_t buf[2];

  if (lsm6dsv16bx_ctx.read_reg(lsm6dsv16bx_ctx.handle, LSM6DSV16BX_FIFO_STATUS1, buf, 2) != 0) {
    return -EIO;
  }

  /* FIFO_STATUS2: bit0 = DIFF_FIFO[8], bit3 = FIFO_OVR_LATCHED, bit6 = FIFO_OVR_IA */
  *level = (uint16_t)buf[0] | ((uint16_t)(buf[1] & 0x01U) << 8);
  *overrun = (buf[1] & 0x48U) != 0U;
  return 0;
}

/*==============================================================================
 * Public Functions - Initialization & Configuration
 *============================================================================*/

int lsm6dsv16bx_sensor_init(void) {
  int ret;
  int32_t error;

  if (sensor_initialized) {
    LOG_DBG("LSM6DSV16BX already initialized");
    return 0;
  }

  LOG_INF("Starting LSM6DSV16BX initialization...");

  /* Configure the interrupt pin */
  if (!device_is_ready(lsm6dsv16bx_int_gpio.port)) {
    LOG_ERR("GPIO device %s is not ready", lsm6dsv16bx_int_gpio.port->name);
    return -ENODEV;
  }

  LOG_INF("Configuring LSM6DSV16BX interrupt pin %d...", lsm6dsv16bx_int_gpio.pin);

  ret = gpio_pin_configure_dt(&lsm6dsv16bx_int_gpio, GPIO_INPUT);
  if (ret < 0) {
    LOG_ERR("Failed to configure GPIO pin %d (error %d)", lsm6dsv16bx_int_gpio.pin, ret);
    return ret;
  }

  ret = gpio_pin_interrupt_configure_dt(&lsm6dsv16bx_int_gpio, GPIO_INT_EDGE_TO_ACTIVE);
  if (ret < 0) {
    LOG_ERR("Failed to configure interrupt on GPIO pin %d (error %d)",
            lsm6dsv16bx_int_gpio.pin, ret);
    return ret;
  }

  gpio_init_callback(&lsm6dsv16bx_cb_data, lsm6dsv16bx_irq_callback,
                     BIT(lsm6dsv16bx_int_gpio.pin));
  gpio_add_callback(lsm6dsv16bx_int_gpio.port, &lsm6dsv16bx_cb_data);

  LOG_INF("Interrupt configured on %s pin %d",
          lsm6dsv16bx_int_gpio.port->name, lsm6dsv16bx_int_gpio.pin);

  /* Create an I2C context and sensor context */
  i2c_ctx.i2c_handle = i2c_dev;
  i2c_ctx.i2c_addr = LSM6DSV16BX_I2C_ADDR;

  lsm6dsv16bx_ctx.write_reg = i2c_write_reg;
  lsm6dsv16bx_ctx.read_reg = i2c_read_reg;
  lsm6dsv16bx_ctx.mdelay = lsm6dsv16bx_mdelay;
  lsm6dsv16bx_ctx.handle = &i2c_ctx;

  /* Read device ID to verify communication */
  uint8_t sensor_id;
  error = lsm6dsv16bx_device_id_get(&lsm6dsv16bx_ctx, &sensor_id);
  if (error != 0) {
    LOG_ERR("Error getting sensor ID: %d", error);
    return -EIO;
  }
  if (sensor_id != LSM6DSV16BX_ID) {
    LOG_ERR("Unexpected sensor ID: 0x%02X (expected 0x%02X)", sensor_id, LSM6DSV16BX_ID);
    return -ENODEV;
  }
  LOG_INF("LSM6DSV16BX ID: 0x%02X", sensor_id);

  /* Reset sensor to default configuration */
  LOG_INF("Resetting LSM6DSV16BX to default configuration...");
  error = lsm6dsv16bx_reset_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_RESTORE_CTRL_REGS);
  if (error != 0) {
    LOG_ERR("Error during reset: %d", error);
    return -EIO;
  }

  /* Wait for reset to complete */
  lsm6dsv16bx_reset_t rst;
  do {
    lsm6dsv16bx_reset_get(&lsm6dsv16bx_ctx, &rst);
  } while (rst != LSM6DSV16BX_READY);

  LOG_INF("LSM6DSV16BX reset complete.");
  sensor_initialized = true;

  return 0;
}

int lsm6dsv16bx_start_sampling(void) {
  int32_t error;

  if (!sensor_initialized) {
    LOG_ERR("LSM6DSV16BX not initialized");
    return -ENODEV;
  }

  /* Enable block data update (no mixed-sample reads) */
  error = lsm6dsv16bx_block_data_update_set(&lsm6dsv16bx_ctx, PROPERTY_ENABLE);
  if (error != 0) {
    LOG_ERR("Error enabling block data update: %d", error);
    return -EIO;
  }

  /* Set full scales: +/-8 g accelerometer, +/-2000 dps gyroscope */
  error = lsm6dsv16bx_xl_full_scale_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_8g);
  if (error != 0) {
    LOG_ERR("Error setting accelerometer full scale: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_gy_full_scale_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_2000dps);
  if (error != 0) {
    LOG_ERR("Error setting gyroscope full scale: %d", error);
    return -EIO;
  }

  /* FIFO instead of one DRDY interrupt per sample: the sensor buffers
   * samples, so a reader delayed by other threads (BLE, SD, WULPUS) only
   * reads later instead of losing samples. Bypass first to flush stale
   * entries from a previous session. */
  error = lsm6dsv16bx_fifo_mode_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_BYPASS_MODE);
  if (error != 0) {
    LOG_ERR("Error flushing FIFO: %d", error);
    return -EIO;
  }

  /* Watermark register is 8 bit */
  BUILD_ASSERT(LSM6DSV16BX_FIFO_WTM_ENTRIES <= 255, "IMU_SAMPLES_PER_PACKET too large for FIFO watermark");
  error = lsm6dsv16bx_fifo_watermark_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_FIFO_WTM_ENTRIES);
  if (error != 0) {
    LOG_ERR("Error setting FIFO watermark: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_fifo_xl_batch_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_XL_BATCHED_AT_480Hz);
  if (error != 0) {
    LOG_ERR("Error setting accelerometer FIFO batch rate: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_fifo_gy_batch_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_GY_BATCHED_AT_480Hz);
  if (error != 0) {
    LOG_ERR("Error setting gyroscope FIFO batch rate: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_fifo_mode_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_STREAM_MODE);
  if (error != 0) {
    LOG_ERR("Error setting FIFO stream mode: %d", error);
    return -EIO;
  }

  /* INT1 = FIFO watermark only (no per-sample DRDY) */
  lsm6dsv16bx_pin_int_route_t int_route = {0};
  int_route.fifo_th = 1;
  error = lsm6dsv16bx_pin_int1_route_set(&lsm6dsv16bx_ctx, int_route);
  if (error != 0) {
    LOG_ERR("Error routing FIFO watermark to INT1: %d", error);
    return -EIO;
  }

  /* Clear any pending semaphore and half-paired entries */
  k_sem_reset(&lsm6dsv16bx_drdy_sem);
  fifo_pairing_reset();

  /* Set ODRs last: this powers on both sensors and starts sampling */
  error = lsm6dsv16bx_xl_data_rate_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_XL_ODR_AT_480Hz);
  if (error != 0) {
    LOG_ERR("Error setting accelerometer ODR: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_gy_data_rate_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_GY_ODR_AT_480Hz);
  if (error != 0) {
    LOG_ERR("Error setting gyroscope ODR: %d", error);
    return -EIO;
  }

  /* The internal oscillator deviates from nominal per chip: FREQ_FINE gives
   * the deviation in steps of 0.13 % (two's complement). Used for sample
   * spacing in timestamps; e.g. -24 -> ~465 Hz instead of 480 Hz. */
  int8_t freq_fine = 0;
  if (lsm6dsv16bx_odr_cal_reg_get(&lsm6dsv16bx_ctx, &freq_fine) == 0) {
    actual_odr_mhz = (uint32_t)((int32_t)480000 + (int32_t)624 * freq_fine); /* 480000 * 0.0013 = 624 */
  } else {
    LOG_WRN("Could not read FREQ_FINE, assuming nominal 480 Hz");
    actual_odr_mhz = 480000U;
  }

  LOG_INF("LSM6DSV16BX sampling started at 480 Hz via FIFO (XL +/-8 g, GY +/-2000 dps, "
          "watermark %d entries)", LSM6DSV16BX_FIFO_WTM_ENTRIES);
  LOG_INF("LSM6DSV16BX FREQ_FINE=%d -> actual ODR %u.%03u Hz", freq_fine,
          actual_odr_mhz / 1000U, actual_odr_mhz % 1000U);
  return 0;
}

uint32_t lsm6dsv16bx_actual_odr_mhz(void) {
  return actual_odr_mhz;
}

int lsm6dsv16bx_stop_sampling(void) {
  int32_t error;

  if (!sensor_initialized) {
    LOG_ERR("LSM6DSV16BX not initialized");
    return -ENODEV;
  }

  /* Put both sensors into power-down mode */
  error = lsm6dsv16bx_xl_data_rate_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_XL_ODR_OFF);
  if (error != 0) {
    LOG_ERR("Error powering down accelerometer: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_gy_data_rate_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_GY_ODR_OFF);
  if (error != 0) {
    LOG_ERR("Error powering down gyroscope: %d", error);
    return -EIO;
  }

  /* Flush the FIFO so the next session does not start with old samples */
  error = lsm6dsv16bx_fifo_mode_set(&lsm6dsv16bx_ctx, LSM6DSV16BX_BYPASS_MODE);
  if (error != 0) {
    LOG_ERR("Error flushing FIFO: %d", error);
    return -EIO;
  }
  fifo_pairing_reset();

  LOG_INF("LSM6DSV16BX sampling stopped");
  return 0;
}

/*==============================================================================
 * Public Functions - Data Reading
 *============================================================================*/

int lsm6dsv16bx_wait_data_ready(uint32_t timeout_ms) {
  int ret;

  if (!sensor_initialized) {
    return -ENODEV;
  }

  if (timeout_ms == 0) {
    ret = k_sem_take(&lsm6dsv16bx_drdy_sem, K_NO_WAIT);
  } else {
    ret = k_sem_take(&lsm6dsv16bx_drdy_sem, K_MSEC(timeout_ms));
  }

  if (ret == -EBUSY || ret == -EAGAIN) {
    return -EAGAIN; /* Timeout or not ready */
  }

  return ret;
}

int lsm6dsv16bx_fifo_read(lsm6dsv16bx_sample_t *out, uint16_t want, uint16_t *n_samples,
                          uint16_t *samples_after, uint16_t *level_after, uint32_t *t_read_us,
                          bool *overrun) {
  uint16_t level;
  uint16_t consumed = 0;
  int ret;

  if (!sensor_initialized) {
    return -ENODEV;
  }

  if (out == NULL || n_samples == NULL || samples_after == NULL || level_after == NULL ||
      t_read_us == NULL || overrun == NULL) {
    return -EINVAL;
  }

  *n_samples = 0;
  *t_read_us = k_cyc_to_us_floor32(k_cycle_get_32());

  ret = fifo_status_read(&level, overrun);
  if (ret != 0) {
    LOG_ERR("Error reading FIFO status: %d", ret);
    return ret;
  }

  /* Entries queued at t_read_us: in the FIFO + an unpaired one held here */
  uint16_t queued = level + (pending_xl_valid ? 1U : 0U) + (pending_gy_valid ? 1U : 0U);

  /* All or nothing: a partial block would split an IMU packet over two
   * reads (e.g. a read after a timeout, below the watermark) */
  if (queued < 2U * want) {
    *samples_after = queued / 2U;
    *level_after = level;
    return 0;
  }

  /* Read only entries present at t_read_us (keeps the caller's timestamp
   * anchor valid), and stop once @p want samples are complete: the rest
   * stays in the FIFO for the next read */
  uint16_t buffered = 0;
  uint16_t next = 0;

  for (; consumed < level && *n_samples < want; consumed++) {
    lsm6dsv16bx_fifo_out_raw_t entry;

    if (next == buffered) {
      /* One I2C burst for the words this packet still needs (a held half
       * pair counts): the output address wraps from FIFO_DATA_OUT_Z_H back
       * to FIFO_DATA_OUT_TAG, so a multi-word read pops several words */
      uint16_t held = (pending_xl_valid ? 1U : 0U) + (pending_gy_valid ? 1U : 0U);

      buffered = MIN((uint16_t)(2U * (want - *n_samples) - held), (uint16_t)(level - consumed));
      next = 0;
      if (lsm6dsv16bx_ctx.read_reg(lsm6dsv16bx_ctx.handle, LSM6DSV16BX_FIFO_DATA_OUT_TAG,
                                   fifo_burst_buf, buffered * FIFO_WORD_BYTES) != 0) {
        LOG_ERR("Error reading %u FIFO words at %u/%u", buffered, consumed, level);
        return -EIO;
      }
    }

    /* Decoded as lsm6dsv16bx_fifo_out_raw_get() does: TAG_SENSOR = bits 7..3
     * (0x01 gyro, 0x02 accel), TAG_CNT = bits 2..1, then 6 data bytes */
    const uint8_t *word = &fifo_burst_buf[next++ * FIFO_WORD_BYTES];
    uint8_t tag_sensor = word[0] >> 3;

    entry.tag = (tag_sensor == 0x01U)   ? LSM6DSV16BX_GY_NC_TAG
                : (tag_sensor == 0x02U) ? LSM6DSV16BX_XL_NC_TAG
                                        : LSM6DSV16BX_FIFO_EMPTY;
    entry.cnt = (word[0] >> 1) & 0x03U;
    memcpy(entry.data, &word[1], 6);

    if (entry.tag == LSM6DSV16BX_GY_NC_TAG) {
      pending_gy = entry;
      pending_gy_valid = true;
    } else if (entry.tag == LSM6DSV16BX_XL_NC_TAG) {
      pending_xl = entry;
      pending_xl_valid = true;
    } else {
      continue; /* nothing else is batched */
    }

    if (!(pending_gy_valid && pending_xl_valid)) {
      continue;
    }

    if (pending_gy.cnt != pending_xl.cnt) {
      /* Partner of the older entry is missing (e.g. FIFO overrun):
       * keep only the newest entry and wait for its partner */
      if (entry.tag == LSM6DSV16BX_GY_NC_TAG) {
        pending_xl_valid = false;
      } else {
        pending_gy_valid = false;
      }
      continue;
    }

    unpack_axes(pending_xl.data, out[*n_samples].accel);
    unpack_axes(pending_gy.data, out[*n_samples].gyro);
    (*n_samples)++;
    pending_gy_valid = false;
    pending_xl_valid = false;
  }

  /* Samples behind the returned ones: unread entries + a held half pair */
  *samples_after = (uint16_t)((level - consumed + (pending_xl_valid ? 1U : 0U) +
                               (pending_gy_valid ? 1U : 0U)) / 2U);

  /* Level now (incl. entries that arrived during the read): INT1 stays high
   * while level >= watermark and the GPIO interrupt is edge-triggered, so
   * the caller must keep reading until it drops below, or no new edge comes */
  bool overrun_now = false;
  ret = fifo_status_read(level_after, &overrun_now);
  if (ret != 0) {
    LOG_ERR("Error reading FIFO status: %d", ret);
    return ret;
  }
  *overrun = *overrun || overrun_now;
  return 0;
}

int lsm6dsv16bx_read_accel_gyro(int16_t accel[3], int16_t gyro[3]) {
  int32_t error;

  if (!sensor_initialized) {
    return -ENODEV;
  }

  if (accel == NULL || gyro == NULL) {
    return -EINVAL;
  }

  error = lsm6dsv16bx_acceleration_raw_get(&lsm6dsv16bx_ctx, accel);
  if (error != 0) {
    LOG_ERR("Error getting accelerometer data: %d", error);
    return -EIO;
  }

  error = lsm6dsv16bx_angular_rate_raw_get(&lsm6dsv16bx_ctx, gyro);
  if (error != 0) {
    LOG_ERR("Error getting gyroscope data: %d", error);
    return -EIO;
  }

  return 0;
}

int lsm6dsv16bx_read_temperature(float *temp_celsius) {
  int32_t error;
  int16_t raw_temp;

  if (!sensor_initialized) {
    return -ENODEV;
  }

  if (temp_celsius == NULL) {
    return -EINVAL;
  }

  error = lsm6dsv16bx_temperature_raw_get(&lsm6dsv16bx_ctx, &raw_temp);
  if (error != 0) {
    LOG_ERR("Error getting temperature data: %d", error);
    return -EIO;
  }

  *temp_celsius = lsm6dsv16bx_from_lsb_to_celsius(raw_temp);
  return 0;
}
