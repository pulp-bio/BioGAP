/*
 * ----------------------------------------------------------------------
 *
 * File: lsm6dsv16bx_sensor.h
 *
 * Last edited: 08.07.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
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
 * @file lsm6dsv16bx_sensor.h
 * @brief LSM6DSV16BX Low-Level Driver Interface
 *
 * This module provides low-level driver functions for the LSM6DSV16BX
 * 6-axis IMU (3-axis accelerometer + 3-axis gyroscope). It handles:
 * - Sensor initialization and configuration
 * - Data acquisition through the on-chip FIFO (watermark interrupt on INT1)
 * - Temperature sensor reading
 *
 * Hardware (BioGAP-Ultra mainboard):
 * - Bus: I2C_A (i2ca alias), 7-bit address 0x6A (SA0 tied to GND)
 * - INT1: nRF P0.23 (devicetree node gpio_imu_int1)
 * - INT2, QVAR and the TDM audio channel are not wired to the nRF5340
 *
 * For high-level streaming control, use the imu_appl.h API instead.
 */

#ifndef LSM6DSV16BX_SENSOR_H
#define LSM6DSV16BX_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "sensors/imu/driver/lsm6dsv16bx_reg.h"
#include "sensors/imu/imu_appl.h" /* IMU_SAMPLES_PER_PACKET */

/*==============================================================================
 * Configuration
 *============================================================================*/

/** @brief 7-bit I2C address (SDO/SA0 pin tied to GND on the mainboard) */
#define LSM6DSV16BX_I2C_ADDR 0x6A

/**
 * @brief FIFO watermark in FIFO entries (1 entry = tag + one 3-axis sample)
 *
 * - Accel and gyro are batched separately -> 2 entries per 6-axis sample
 * - 2 * IMU_SAMPLES_PER_PACKET entries = one IMU BLE packet: each
 *   watermark read fills exactly one packet (19 samples = 38 entries,
 *   ~41 ms at the actual ~465 Hz between INT1 interrupts)
 * - FIFO holds up to 511 entries (~255 samples, ~0.5 s at 480 Hz), so a
 *   reader delayed by other threads loses nothing up to that point
 */
#define LSM6DSV16BX_FIFO_WTM_ENTRIES (2 * IMU_SAMPLES_PER_PACKET)

/** @brief Max 6-axis samples the FIFO can hold (511 entries / 2, rounded up) */
#define LSM6DSV16BX_FIFO_MAX_SAMPLES 256

/** @brief One 6-axis sample (raw sensor units) */
typedef struct {
  int16_t accel[3]; /**< Acceleration X, Y, Z (+/-8 g, 0.244 mg/LSB) */
  int16_t gyro[3];  /**< Angular rate X, Y, Z (+/-2000 dps, 70 mdps/LSB) */
} lsm6dsv16bx_sample_t;

/*==============================================================================
 * Initialization & Configuration
 *============================================================================*/

/**
 * @brief Initialize the LSM6DSV16BX sensor
 *
 * Performs full sensor initialization:
 * - Configures the INT1 GPIO interrupt pin
 * - Initializes I2C communication
 * - Reads and verifies the device ID (WHO_AM_I = 0x71)
 * - Resets the sensor to its default configuration
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_sensor_init(void);

/**
 * @brief Start accelerometer + gyroscope sampling at 480 Hz
 *
 * Configures the sensor for continuous 6-axis sampling:
 * - Enables block data update (BDU)
 * - Sets accelerometer full scale to +/-8 g
 * - Sets gyroscope full scale to +/-2000 dps
 * - Flushes the FIFO, batches accel + gyro into it at 480 Hz (stream mode)
 * - Routes the FIFO watermark interrupt to INT1
 * - Sets both ODRs to 480 Hz (high-performance mode)
 *
 * After calling this function, use lsm6dsv16bx_wait_data_ready() to wait
 * for the watermark, then lsm6dsv16bx_fifo_read() to read the samples.
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_start_sampling(void);

/**
 * @brief Stop accelerometer + gyroscope sampling
 *
 * Puts both sensors into power-down mode to conserve energy and flushes
 * the FIFO (bypass mode), so the next session starts empty.
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_stop_sampling(void);

/**
 * @brief Actual output data rate of this chip, in mHz
 *
 * - Nominal 480 Hz corrected by the chip's FREQ_FINE register (deviation of
 *   the internal oscillator, 0.13 % per step), read in
 *   lsm6dsv16bx_start_sampling()
 * - E.g. 465024 for FREQ_FINE = -24 (measured board); 480000 before the
 *   first start
 *
 * @return Actual ODR in millihertz
 */
uint32_t lsm6dsv16bx_actual_odr_mhz(void);

/*==============================================================================
 * Data Reading
 *============================================================================*/

/**
 * @brief Wait for the FIFO watermark interrupt
 *
 * Blocks until the FIFO reaches LSM6DSV16BX_FIFO_WTM_ENTRIES (INT1), or
 * until the timeout expires. Read with lsm6dsv16bx_fifo_read() in both
 * cases: a timeout read also recovers if a watermark edge was missed.
 *
 * @param timeout_ms Maximum time to wait in milliseconds
 *                   - 0: Return immediately if no data ready
 *                   - >0: Wait up to timeout_ms for data
 *
 * @return 0 on success (data ready)
 * @return -EAGAIN on timeout
 * @return negative error code on other failures
 */
int lsm6dsv16bx_wait_data_ready(uint32_t timeout_ms);

/**
 * @brief Read a block of complete 6-axis samples from the FIFO
 *
 * - All or nothing: reads only if the FIFO holds at least @p want samples
 *   (2 * @p want entries), else reads nothing and returns @p n_samples = 0
 * - Reads entries only until @p want samples are complete: later entries
 *   (e.g. the 39th, half of the next sample) stay in the FIFO for the next
 *   call, since an entry read from the FIFO cannot be put back
 * - Those entries are read in one I2C burst (the FIFO output address wraps
 *   from FIFO_DATA_OUT_Z_H back to FIFO_DATA_OUT_TAG), not one transfer each
 * - Pairs each accel entry with the gyro entry of the same time slot (FIFO
 *   tag counter); an unpaired entry is kept for the next call
 * - Fewer than @p want samples only if pairs were dropped (FIFO overrun)
 * - Samples are returned oldest first
 * - Timestamping is up to the caller: returned sample i was taken
 *   (n_samples - 1 - i + samples_after + 0.5) periods before @p t_read_us
 *
 * @param[out] out           Sample buffer, capacity >= @p want
 * @param[in]  want          Samples to read (one IMU packet, or the rest of it)
 * @param[out] n_samples     Number of samples written to @p out
 * @param[out] samples_after Complete samples still queued behind the returned
 *                           ones at @p t_read_us (left in the FIFO)
 * @param[out] level_after   FIFO level (entries) at the end of the read, incl.
 *                           entries that arrived meanwhile. INT1 stays high
 *                           while this is >= LSM6DSV16BX_FIFO_WTM_ENTRIES and
 *                           only its rising edge is seen: keep reading until
 *                           it drops below, else the next watermark is missed
 * @param[out] t_read_us     Time the FIFO level was read (us, same clock as
 *                           k_cyc_to_us_floor32(k_cycle_get_32()))
 * @param[out] overrun       True if the FIFO overflowed since the last read
 *                           (samples were lost)
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_fifo_read(lsm6dsv16bx_sample_t *out, uint16_t want, uint16_t *n_samples,
                          uint16_t *samples_after, uint16_t *level_after, uint32_t *t_read_us,
                          bool *overrun);

/**
 * @brief Read one raw 6-axis sample
 *
 * Reads the latest accelerometer and gyroscope sample from the output
 * registers (bypasses the FIFO; streaming uses lsm6dsv16bx_fifo_read()).
 *
 * @param[out] accel Array of 3 int16_t for acceleration X, Y, Z
 *                   (+/-8 g full scale, 0.244 mg/LSB)
 * @param[out] gyro  Array of 3 int16_t for angular rate X, Y, Z
 *                   (+/-2000 dps full scale, 70 mdps/LSB)
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_read_accel_gyro(int16_t accel[3], int16_t gyro[3]);

/**
 * @brief Read temperature from on-chip sensor
 *
 * Reads the temperature from the LSM6DSV16BX's internal temperature
 * sensor. The value is only refreshed while the accelerometer is
 * running; in power-down the last converted value is returned.
 *
 * @param[out] temp_celsius Pointer to store temperature in degrees Celsius
 *
 * @return 0 on success, negative error code on failure
 */
int lsm6dsv16bx_read_temperature(float *temp_celsius);

#endif /* LSM6DSV16BX_SENSOR_H */
