/*
 * ----------------------------------------------------------------------
 *
 * File: imu_appl.c
 *
 * Last edited: 08.12.2025
 *
 * Copyright (C) 2025, ETH Zurich and University of Bologna
 *
 * Authors:
 * - Philip Wiese (wiesep@iis.ee.ethz.ch), ETH Zurich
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
 * @file imu_appl.c
 * @brief IMU Application Layer Implementation
 *
 * Implements the application-level control for the LSM6DSV16BX 6-axis IMU
 * including accelerometer + gyroscope data acquisition and BLE streaming.
 */

#include "sensors/imu/imu_appl.h"
#include "ble/ble_appl.h"
#include "sensors/imu/lsm6dsv16bx_sensor.h"
#if defined(CONFIG_WI_FI)
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#endif
#include "core/sync_streaming.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

/* Initialize the logging module */
LOG_MODULE_REGISTER(imu_appl, LOG_LEVEL_INF);

/*==============================================================================
 * Private Definitions
 *============================================================================*/

/** @brief Thread stack size */
#define IMU_THREAD_STACK_SIZE 2048

/** @brief Thread priority */
#define IMU_THREAD_PRIORITY 6

/*==============================================================================
 * Private Variables
 *============================================================================*/

/** @brief Current IMU state */
static volatile imu_state_t imu_state = IMU_STATE_IDLE;

/** @brief Flag to signal streaming thread to stop */
static volatile bool imu_keep_running = false;

/** @brief Semaphore to signal start of streaming */
static K_SEM_DEFINE(imu_start_sem, 0, 1);

/** @brief IMU BLE packet buffer */
static uint8_t imu_tx_buf[IMU_PCKT_SIZE];

/** @brief Current index in IMU packet buffer */
static uint8_t imu_buf_idx = 0;

/** @brief IMU packet counter (uint16, wraps at 65536) */
static uint16_t imu_pkt_counter = 0;

/** @brief Timestamp of first sample in current packet */
static uint32_t imu_packet_timestamp = 0;

/** @brief Number of samples accumulated in current packet */
static uint8_t imu_sample_count = 0;

/** @brief Flag indicating if IMU has been initialized */
static bool imu_initialized = false;

/** @brief Samples read from the sensor FIFO in one read (one IMU packet) */
static lsm6dsv16bx_sample_t imu_fifo_buf[IMU_SAMPLES_PER_PACKET];

/** @brief FIFO overruns in the current session (samples lost) */
static uint32_t imu_fifo_overruns = 0;

/*==============================================================================
 * Private Functions
 *============================================================================*/

/**
 * @brief Age of a FIFO sample relative to the FIFO read time (us)
 *
 * - @p k = samples between this one and the newest one in the FIFO at the
 *   read (0 = newest), including samples left in the FIFO for the next read
 * - Newest sample: on average half a period before the read (it was taken
 *   anywhere within the last period)
 * - Older samples: one period earlier each, using the chip's actual ODR
 *   (nominal IMU_SAMPLE_RATE corrected by FREQ_FINE)
 *
 * @param k Position counted back from the newest sample
 * @return Age in microseconds
 */
static uint32_t imu_sample_age_us(uint32_t k) {
  /* period_us = 1e9 / odr_mHz; age = (k + 0.5) * period */
  return (uint32_t)(((uint64_t)(2U * k + 1U) * 1000000000ULL) /
                    (2ULL * lsm6dsv16bx_actual_odr_mhz()));
}

/**
 * @brief Initialize IMU packet buffer for new packet
 *
 * Resets buffer index and prepares header bytes. The timestamp is filled
 * in when the first sample is added.
 */
static void imu_packet_init(void) {
  imu_buf_idx = 0;
  imu_tx_buf[imu_buf_idx++] = IMU_DATA_HEADER;
  /* Packet counter (uint16, little-endian) — harmonized with ExG/MIC/PPG */
  imu_tx_buf[imu_buf_idx++] = (uint8_t)(imu_pkt_counter);
  imu_tx_buf[imu_buf_idx++] = (uint8_t)(imu_pkt_counter >> 8);
  imu_pkt_counter++;
  /* Reserve 4 bytes for timestamp (filled when first sample arrives) */
  imu_buf_idx += 4;
  imu_sample_count = 0;
}

/**
 * @brief Add a sample to the IMU packet buffer and send if full
 *
 * Adds one 6-axis sample (accelerometer X/Y/Z + gyroscope X/Y/Z) to the
 * packet. When the packet contains IMU_SAMPLES_PER_PACKET samples, it is
 * sent via BLE.
 *
 * @param accel Acceleration X, Y, Z (raw int16_t)
 * @param gyro  Angular rate X, Y, Z (raw int16_t)
 * @param ts_us Estimated sample time (us); the packet timestamp is the one
 *              of its first sample
 */
static void imu_packet_add_sample(const int16_t accel[3], const int16_t gyro[3], uint32_t ts_us) {
  /* Packet timestamp = time of its first sample */
  if (imu_sample_count == 0) {
    imu_packet_timestamp = ts_us;
    /* Fill in timestamp bytes (little-endian) */
    imu_tx_buf[3] = (uint8_t)(imu_packet_timestamp & 0xFF);
    imu_tx_buf[4] = (uint8_t)((imu_packet_timestamp >> 8) & 0xFF);
    imu_tx_buf[5] = (uint8_t)((imu_packet_timestamp >> 16) & 0xFF);
    imu_tx_buf[6] = (uint8_t)((imu_packet_timestamp >> 24) & 0xFF);
  }

  /* Add accelerometer X, Y, Z followed by gyroscope X, Y, Z (big-endian) */
  for (int axis = 0; axis < 3; axis++) {
    imu_tx_buf[imu_buf_idx++] = (uint8_t)(accel[axis] >> 8);
    imu_tx_buf[imu_buf_idx++] = (uint8_t)(accel[axis] & 0xFF);
  }
  for (int axis = 0; axis < 3; axis++) {
    imu_tx_buf[imu_buf_idx++] = (uint8_t)(gyro[axis] >> 8);
    imu_tx_buf[imu_buf_idx++] = (uint8_t)(gyro[axis] & 0xFF);
  }

  imu_sample_count++;

  /* Check if packet is full */
  if (imu_sample_count >= IMU_SAMPLES_PER_PACKET) {
    /* Add trailer */
    imu_tx_buf[imu_buf_idx++] = IMU_DATA_TRAILER;

    /* Send packet via BLE or WiFi/SD shield queue */
#if defined(CONFIG_WI_FI)
    add_data_to_esp_send_buffer(imu_tx_buf, IMU_PCKT_SIZE);
#else
    add_data_to_send_buffer(imu_tx_buf, IMU_PCKT_SIZE);
#endif

    /* Reset for next packet */
    imu_packet_init();
  }
}

/**
 * @brief IMU streaming thread
 *
 * Main thread for IMU data acquisition. Waits for start signal, initializes
 * sensor, then continuously reads accelerometer + gyroscope data and sends
 * it over BLE.
 */
static void imu_streaming_thread(void *arg1, void *arg2, void *arg3) {
  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  int ret;
  uint16_t n_samples;
  uint16_t samples_after;
  uint16_t level_after;
  uint32_t t_read_us;
  bool overrun;

  LOG_INF("IMU streaming thread started");

  while (1) {
    /* Wait for start signal */
    k_sem_take(&imu_start_sem, K_FOREVER);

    LOG_INF("Starting IMU capture");
    imu_state = IMU_STATE_STARTING;

    /* Initialize the sensor if not already done */
    if (!imu_initialized) {
      ret = lsm6dsv16bx_sensor_init();
      if (ret != 0) {
        LOG_ERR("Failed to initialize LSM6DSV16BX: %d", ret);
        imu_state = IMU_STATE_ERROR;
        continue;
      }
      imu_initialized = true;
    }

    /* Start accelerometer + gyroscope sampling at 480Hz */
    ret = lsm6dsv16bx_start_sampling();
    if (ret != 0) {
      LOG_ERR("Failed to start LSM6DSV16BX sampling: %d", ret);
      imu_state = IMU_STATE_ERROR;
      continue;
    }

    /* Wait at sync barrier if synchronized streaming is active */
    if (sync_is_active()) {
      LOG_INF("IMU ready, waiting at sync barrier...");
      ret = sync_wait(SYNC_SUBSYSTEM_IMU, 5000);
      if (ret != 0) {
        LOG_ERR("Sync wait failed: %d", ret);
        lsm6dsv16bx_stop_sampling();
        imu_state = IMU_STATE_ERROR;
        continue;
      }
    }

    imu_state = IMU_STATE_STREAMING;
    imu_pkt_counter = 0;
    imu_fifo_overruns = 0;
    imu_packet_init();

    LOG_INF("IMU streaming active at %u Hz", IMU_SAMPLE_RATE);

    /* Streaming loop: one FIFO read per IMU packet. The watermark is
     * 2 * IMU_SAMPLES_PER_PACKET entries, so each INT1 = one full packet:
     * - every packet timestamp comes from its own read (no extrapolation
     *   from an earlier read)
     * - thread delays only postpone the read; samples wait in the FIFO
     *   (up to ~0.27 s) instead of being overwritten */
    while (imu_keep_running) {
      ret = lsm6dsv16bx_wait_data_ready(IMU_READ_TIMEOUT);
      if (ret != 0 && ret != -EAGAIN) {
        LOG_ERR("Wait for FIFO watermark failed: %d", ret);
        break;
      }

      /* Read also on timeout (recovers a missed watermark edge; reads
       * nothing if less than a packet is queued). Repeat while the FIFO is
       * still at/above the watermark after a read: INT1 stays high there
       * and the GPIO interrupt is edge-triggered, so stopping earlier means
       * no new interrupt until IMU_READ_TIMEOUT (100 ms) and a standing
       * backlog of 1-2 packets (seen as +80..180 ms IMU latency). */
      do {
        /* Normally a whole packet; only the rest of it if a previous read
         * came up short (pairs dropped after an overrun), which realigns
         * packets with reads */
        uint16_t want = (uint16_t)(IMU_SAMPLES_PER_PACKET - imu_sample_count);

        ret = lsm6dsv16bx_fifo_read(imu_fifo_buf, want, &n_samples, &samples_after,
                                    &level_after, &t_read_us, &overrun);
        if (ret != 0) {
          LOG_ERR("Failed to read IMU FIFO: %d", ret);
          break;
        }

        if (overrun) {
          imu_fifo_overruns++;
          LOG_WRN("IMU FIFO overrun, samples lost (%u this session)", imu_fifo_overruns);
        }

        /* Oldest first; each sample gets its own estimated time, counted
         * back from the newest sample queued at the read */
        for (uint16_t i = 0; i < n_samples; i++) {
          uint32_t k = (uint32_t)(n_samples - 1U - i) + samples_after;
          uint32_t ts_us = t_read_us - imu_sample_age_us(k);
          imu_packet_add_sample(imu_fifo_buf[i].accel, imu_fifo_buf[i].gyro, ts_us);
        }
      } while (imu_keep_running && n_samples > 0 && level_after >= LSM6DSV16BX_FIFO_WTM_ENTRIES);
    }

    /* Stop accelerometer + gyroscope sampling */
    imu_state = IMU_STATE_STOPPING;
    ret = lsm6dsv16bx_stop_sampling();
    if (ret != 0) {
      LOG_ERR("Failed to stop LSM6DSV16BX: %d", ret);
    }

    imu_state = IMU_STATE_IDLE;
    LOG_INF("IMU streaming stopped (%u FIFO overruns)", imu_fifo_overruns);
  }
}

/* Define the IMU thread */
K_THREAD_DEFINE(imu_thread_id, IMU_THREAD_STACK_SIZE, imu_streaming_thread, 
                NULL, NULL, NULL, IMU_THREAD_PRIORITY, 0, 0);

/*==============================================================================
 * Public Functions
 *============================================================================*/

int imu_init(void) {
  int ret;

  if (imu_initialized) {
    LOG_DBG("IMU already initialized");
    return 0;
  }

  /* Initialize the LSM6DSV16BX sensor */
  ret = lsm6dsv16bx_sensor_init();
  if (ret != 0) {
    LOG_ERR("Failed to initialize LSM6DSV16BX: %d", ret);
    return ret;
  }

  imu_initialized = true;
  LOG_INF("IMU initialized (sample rate: %u Hz)", IMU_SAMPLE_RATE);
  return 0;
}

int imu_start_streaming(void) {
  if (imu_state == IMU_STATE_STREAMING) {
    LOG_WRN("IMU already streaming");
    return -EALREADY;
  }

  if (imu_state != IMU_STATE_IDLE) {
    LOG_ERR("IMU not in idle state (current: %d)", imu_state);
    return -EBUSY;
  }

  imu_keep_running = true;
  k_sem_give(&imu_start_sem);

  return 0;
}

int imu_stop_streaming(void) {
  if (imu_state != IMU_STATE_STREAMING) {
    LOG_WRN("IMU not streaming");
    return -EINVAL;
  }

  imu_keep_running = false;

  /* Wait for the streaming thread to stop */
  int timeout = 100; /* 1 second timeout (100 * 10ms) */
  while (imu_state != IMU_STATE_IDLE && timeout > 0) {
    k_msleep(10);
    timeout--;
  }

  if (timeout == 0) {
    LOG_ERR("Timeout waiting for IMU to stop");
    return -ETIMEDOUT;
  }

  return 0;
}

imu_state_t imu_get_state(void) { 
  return imu_state; 
}

bool imu_is_streaming(void) { 
  return (imu_state == IMU_STATE_STREAMING); 
}

int imu_read_temperature(float *temp_celsius) {
  if (temp_celsius == NULL) {
    return -EINVAL;
  }

  if (!imu_initialized) {
    LOG_ERR("IMU not initialized");
    return -ENODEV;
  }

  return lsm6dsv16bx_read_temperature(temp_celsius);
}
