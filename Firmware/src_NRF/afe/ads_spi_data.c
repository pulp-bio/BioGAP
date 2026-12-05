/*
 * ----------------------------------------------------------------------
 *
 * File: ads_spi_data.c
 *
 * Last edited: 23.07.2025
 *
 * Copyright (C) 2025, ETH Zurich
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
 * @file ads_spi_data.c
 * @brief ADS1298 Data Processing and BLE Packet Construction
 *
 * This module handles data acquisition from ADS1298 devices and constructs
 * BLE packets for transmission.
 */

/* Zephyr RTOS headers */
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

/* Application headers */
#include "afe/ads_appl.h"
#include "afe/ads_defs.h"
#include "afe/ads_spi_data.h"
#include "ble/ble_appl.h"
#include "ads_spi_comm.h"
#include "afe/ads_spi_hw.h"
#include "spi/spi_a.h"
#include "core/command_dispatcher.h"
#if defined(CONFIG_WI_FI)
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#endif

/* Inter-board synchronization */
#include "core/board_sync.h"

LOG_MODULE_REGISTER(ads_spi_data, LOG_LEVEL_INF);

/*==============================================================================
 * External Variables
 *============================================================================*/

/**
 * @brief SPI receive buffer for ADS1298 data
 *
 * Receives data from ADS1298 during SPI transfers. Oversized to 40 bytes
 * to accommodate potential extended transfers.
 */
extern uint8_t ads_rx_buf[40];

/**
 * @brief Whether ADS1298_B's read (of the current A+B pair) has completed
 *
 * process_ads_data() reads A then B back-to-back once both DRDYs fire.
 * Read from ISR context by spi_a.c's shared completion handler, so it knows
 * whether to keep SPI_A's owner pinned to ADS across the A->B gap (false)
 * or release the bus once the pair is done (true) -- otherwise WiFi/SD
 * could grab the bus in between the two reads. Must be volatile.
 */
volatile bool ads_a_and_b_done = true;

/*==============================================================================
 * Module Variables - BLE Packet Construction
 *============================================================================*/

/**
 * @brief BLE transmission packet buffer
 *
 * Accumulates 7 samples into a complete 234-byte packet before transmission.
 * Format documented in ads_spi.h header.
 */
uint8_t ble_tx_buf[EXG_PCK_LNGTH] = {0};

/**
 * @brief Current write index in BLE packet buffer
 *
 * Tracks the next position to write sample data. Reset to 0 when packet
 * is complete and ready for transmission.
 */
uint32_t tx_buf_inx = 0;

/**
 * @brief BLE packet counter
 *
 * Increments with each transmitted packet. Wraps around at 255. Used by
 * receiver to detect packet loss.
 */
uint16_t counter = 0;

/**
 * @brief Extra counter for debugging/custom data
 *
 * Increments on each DRDY interrupt. Can be read out by MATLAB conversion
 * scripts for timing analysis.
 */
uint8_t counter_extra = 0;

/**
 * @brief Timestamp (µs) of the first sample in the current packet
 *
 * Captured when the first sample of a packet arrives (first DRDY) so the
 * packet timestamp references the first sample: sample_i ≈ ts + i / fs.
 */
static uint32_t exg_packet_timestamp = 0;

/**
 * @brief Per-device sample counters within the current packet
 *
 * ADS1298_A and ADS1298_B are read independently (own DRDY each), so each
 * tracks its own write position into ble_tx_buf instead of sharing tx_buf_inx.
 * Reset to 0 once both reach EXG_SAMPLES_PER_PACKET and the packet is sent.
 */
static uint8_t ads_a_counter = 0;
static uint8_t ads_b_counter = 0;

/**
 * @brief Cycle timestamp of each device's most recent DRDY assert
 *
 * Set in the DRDY ISR, read back in process_ads_data() to measure how long
 * it actually took to service that DRDY -- used to diagnose whether B's
 * irregular cadence is a real ADS1298 overrun (DRDY not serviced before the
 * next conversion) or something else.
 */
static uint32_t ads_a_drdy_cycles = 0;
static uint32_t ads_b_drdy_cycles = 0;

/** @brief DRDY-to-serviced latency above which we log a warning (us) */
#define ADS_DRDY_LATENCY_WARN_US 500

/*==============================================================================
 * Module Variables - State Flags
 *============================================================================*/

/**
 * @brief SPI transfer complete flag
 *
 * Set by SPI interrupt handler when transfer completes. Polled by
 * blocking code to wait for completion.
 */
volatile bool spi_xfer_done = true;

/**
 * @brief Data ready interrupt flags
 *
 * Set independently by each device's own DRDY GPIO interrupt when new ADC
 * data is available. Cleared by process_ads_data() after reading.
 */
volatile bool ads_a_data_ready = false;
volatile bool ads_b_data_ready = false;

/**
 * @brief DRDY serviced flags
 *
 * Tracks whether the previous DRDY interrupt for each device was serviced.
 * If false when a new DRDY arrives for that device, indicates data overrun
 * and acquisition is stopped.
 */
bool ads_a_served = true;
bool ads_b_served = true;

/**
 * @brief Given by the DRDY ISRs once both devices have new data
 *
 * process_ads_data() blocks on it, so a sample pair is read as soon as it is
 * ready instead of on the next kernel tick of a polling sleep.
 */
static K_SEM_DEFINE(ads_drdy_sem, 0, 1);

/** @brief Longest process_ads_data() blocks without a DRDY pair, so the
 *  streaming threads still see a stop request when the devices are idle. */
#define ADS_DRDY_WAIT_MS 10

/**
 * @brief Conversions lost this session, per device
 *
 * A DRDY that arrives while the previous one is still unread overwrites a
 * conversion the packet counter cannot show (samples, not packets, go
 * missing). Counted in the DRDY ISRs while reading, reported at most once a
 * second while it grows and once per session by ads_report_missed().
 */
static atomic_t ads_a_missed = ATOMIC_INIT(0);
static atomic_t ads_b_missed = ATOMIC_INIT(0);
static uint32_t ads_missed_reported;
static uint32_t ads_missed_report_ms;

/** @brief Minimum interval between overrun warnings while streaming (ms) */
#define ADS_MISSED_LOG_INTERVAL_MS 1000

/** @brief A 27-byte read takes ~42 us at 8 MHz; one that has not completed
 *  after this long is treated as stuck rather than waited on forever. */
#define ADS_XFER_TIMEOUT_US 1000

/**
 * @brief BLE packet ready flag
 *
 * Indicates previous packet has not been transmitted yet. If true when
 * completing a new packet, acquisition is stopped to prevent buffer overflow.
 */
bool pck_ble_ready = false;

/**
 * @brief Current ADS device being read
 *
 * Tracks which device (A or B) is currently being read in the SPI handler.
 * Used to properly route data in the interrupt callback.
 */
volatile bool ads_to_read = ADS1298_A;

/*==============================================================================
 * Public Functions - Data Processing
 *============================================================================*/

/**
 * @brief SPI interrupt handler continuation
 *
 * Processes received data and constructs BLE packets from ADS/PPG data.
 * Called from the SPIM hardware interrupt handler.
 */
void ads_spim_handler_done(void) {
  if (ads_get_function() == ADS_READ) {
    if (ads_to_read == ADS1298_A) {
      /* Timestamp the first sample of each packet: ads_a_counter == 0 means
       * this is the first A sample of a fresh packet. */
      if (ads_a_counter == 0) {
        exg_packet_timestamp = k_cyc_to_us_floor32(k_cycle_get_32());
      }
      uint32_t offset = EXG_SAMPLE_DATA_START + EXG_BYTES_PER_SAMPLE * ads_a_counter;
      memcpy(&ble_tx_buf[offset], &ads_rx_buf[3], EXG_ADS_BLOCK_BYTES);
      ads_a_counter++;
      ads_a_served = true;
    } else { // ADS1298_B
      uint32_t offset = EXG_SAMPLE_DATA_START + EXG_ADS_BLOCK_BYTES +
                         EXG_BYTES_PER_SAMPLE * ads_b_counter;
      memcpy(&ble_tx_buf[offset], &ads_rx_buf[3], EXG_ADS_BLOCK_BYTES);
      ble_tx_buf[offset + EXG_ADS_BLOCK_BYTES] = counter_extra; // add here your custom data for each sample.
      ble_tx_buf[offset + EXG_ADS_BLOCK_BYTES + 1] = 0x00; // Reserved byte for future use
      ads_b_counter++;
      ads_b_served = true;
    }

    // Packet is ready once both devices have contributed all their samples --
    // this is the signal that hands the packet off to BLE/ESP.
    if (ads_a_counter == EXG_SAMPLES_PER_PACKET && ads_b_counter == EXG_SAMPLES_PER_PACKET) {
      ads_a_counter = 0;
      ads_b_counter = 0;

      if (pck_ble_ready == true) {
        ads_set_function(ADS_STOP);
        pck_ble_ready = false;
        LOG_INF("Data packet not processed -- stop ADS");
      } else {

        // Reset and condition BLE buffers
        tx_buf_inx = 0;

        counter++;
        // Prepare the buffer with header, counter, and timestamp
        ble_tx_buf[tx_buf_inx++] = BLE_PCK_HEADER;
        ble_tx_buf[tx_buf_inx++] = (uint8_t)(counter);
        ble_tx_buf[tx_buf_inx++] = (uint8_t)(counter >> 8);

        // Add timestamp (microseconds) captured at the first sample of this packet
        uint32_t timestamp_us = exg_packet_timestamp;
        ble_tx_buf[tx_buf_inx++] = (uint8_t)(timestamp_us & 0xFF);
        ble_tx_buf[tx_buf_inx++] = (uint8_t)((timestamp_us >> 8) & 0xFF);
        ble_tx_buf[tx_buf_inx++] = (uint8_t)((timestamp_us >> 16) & 0xFF);
        ble_tx_buf[tx_buf_inx++] = (uint8_t)((timestamp_us >> 24) & 0xFF);

        // Finish up and send
        // Get the index to write metadata
        int buf_current_size = EXG_SAMPLE_DATA_END;

        // Metadata bytes: board_id, sync_pulse_count, reserved
        ble_tx_buf[buf_current_size++] = board_sync_get_board_id();
        ble_tx_buf[buf_current_size++] = board_sync_get_pulse_count();
        ble_tx_buf[buf_current_size++] = 0x00;

        // BLE PCK tail
        ble_tx_buf[buf_current_size++] = BLE_PCK_TAILER;

        dispatch_stream_data(ble_tx_buf, EXG_PCK_LNGTH);
      }
    }
  }
  spi_xfer_done = true;
  LOG_DBG("Setting spi_xfer_done to true");
}

/**
 * @brief Start the next session on an empty packet
 *
 * A session that stops mid-packet leaves the per-device sample counters
 * (and the serviced/ready flags) where they were, so the next session's
 * first packet would carry the old session's timestamp and samples. A DRDY
 * semaphore token left from the old session is dropped too.
 * Call before the devices start converting.
 */
void ads_data_reset(void) {
  ads_a_counter = 0;
  ads_b_counter = 0;
  exg_packet_timestamp = 0;
  ads_a_data_ready = false;
  ads_b_data_ready = false;
  ads_a_served = true;
  ads_b_served = true;
  k_sem_reset(&ads_drdy_sem);
}

/**
 * @brief DRDY interrupt callback for ADS1298_A
 *
 * Signals that new data is available and increments debug counter.
 */
void ads_drdy_callback_a(void) {
  if (ads_a_data_ready && ads_get_function() == ADS_READ) {
    atomic_inc(&ads_a_missed);
  }
  /* Signal that new data is available */
  ads_a_data_ready = true;
  ads_a_drdy_cycles = k_cycle_get_32();
  /* Increment debug counter for timing analysis */
  counter_extra = counter_extra + 1;
  // LOG_DBG("ADS A DRDY interrupt");
  if (ads_b_data_ready) {
    k_sem_give(&ads_drdy_sem);
  }
}

/**
 * @brief DRDY interrupt callback for ADS1298_B
 *
 * Signals that new data is available on ADS1298_B.
 */
void ads_drdy_callback_b(void) {
  if (ads_b_data_ready && ads_get_function() == ADS_READ) {
    atomic_inc(&ads_b_missed);
  }
  ads_b_data_ready = true;
  ads_b_drdy_cycles = k_cycle_get_32();
  // LOG_INF("ADS B DRDY interrupt");
  if (ads_a_data_ready) {
    k_sem_give(&ads_drdy_sem);
  }
}

/**
 * @brief Log and clear the session's count of missed conversions
 */
void ads_report_missed(void) {
  LOG_INF("ADS session: %u (A) / %u (B) conversion(s) missed", (uint32_t)atomic_set(&ads_a_missed, 0),
          (uint32_t)atomic_set(&ads_b_missed, 0));
  ads_missed_reported = 0;
}

/** @brief Warn, at most once per ADS_MISSED_LOG_INTERVAL_MS, while conversions are being lost. */
static void ads_warn_missed(void) {
  uint32_t a = (uint32_t)atomic_get(&ads_a_missed);
  uint32_t b = (uint32_t)atomic_get(&ads_b_missed);
  uint32_t now_ms = k_uptime_get_32();

  if (a + b != ads_missed_reported && (now_ms - ads_missed_report_ms) >= ADS_MISSED_LOG_INTERVAL_MS) {
    LOG_WRN("ADS overrun: %u (A) / %u (B) conversion(s) missed this session", a, b);
    ads_missed_reported = a + b;
    ads_missed_report_ms = now_ms;
  }
}

/**
 * @brief Read one device's sample and wait (bounded) for the SPIM completion
 *
 * @return false if the transfer could not be started or did not complete
 */
static bool ads_read_device(ads_device_id_t ads_id) {
  spi_xfer_done = false;
  ads_to_read = ads_id;
  if (ads1298_read_samples(ads_rx_buf, 27, ads_id) != 0) {
    return false;
  }
  uint32_t start = k_cycle_get_32();
  while (spi_xfer_done == false) {
    if (k_cyc_to_us_floor32(k_cycle_get_32() - start) > ADS_XFER_TIMEOUT_US) {
      /* The thread may have been pre-empted past the deadline after the
       * transfer completed; only a transfer still pending is a failure. */
      return spi_xfer_done;
    }
  }
  return true;
}

/**
 * @brief Stop acquisition after a read that did not complete
 *
 * The streaming thread may run at meta-IRQ priority, so it must never spin on
 * a transfer that will not finish. Frees SPI_A for its other users; the next
 * start drops the partial packet (ads_data_reset()).
 */
static void ads_read_failed(ads_device_id_t ads_id) {
  LOG_ERR("ADS1298 %c read did not complete, stopping acquisition", ads_id == ADS1298_A ? 'A' : 'B');
  ads_set_function(ADS_STOP);

  k_mutex_lock(&spi_a_mutex, K_FOREVER);
  if (spi_a_current_owner() == SPI_A_OWNER_ADS) {
    /* An aborted transfer gets no completion event, which is where CS is released. */
    nrfx_spim_abort(&spi_a_inst);
    gpio_pin_set_dt(&gpio_dt_ads1298_a_cs, 0);
    gpio_pin_set_dt(&gpio_dt_ads1298_b_cs, 0);
    spi_a_begin_transfer(SPI_A_OWNER_NONE, NULL);
  }
  k_mutex_unlock(&spi_a_mutex);

  ads_a_and_b_done = true;
}

/**
 * @brief Process ADS1298 data once both DRDYs have fired
 *
 * Main data acquisition handler called from the EMG/EEG streaming loops.
 * Blocks until both DRDYs have fired (or ADS_DRDY_WAIT_MS passes).
 * ADS1298_A and ADS1298_B each have their own independent DRDY interrupt,
 * but both are held until the other has also signaled ready -- neither
 * device's SPI interface is touched until both are confirmed ready.
 */
void process_ads_data(void) {
  k_sem_take(&ads_drdy_sem, K_MSEC(ADS_DRDY_WAIT_MS));

  /* Wait until BOTH devices have signaled their own DRDY before touching
   * either one's SPI interface -- unlike servicing each independently the
   * moment its own flag sets, this guarantees we never assert CS/clock a
   * device while its internal conversion could still be in progress. */
  if (ads_a_data_ready && ads_b_data_ready) {
    ads_a_data_ready = false;
    ads_b_data_ready = false;

    if (ads_get_function() == ADS_READ) {
      if (!ads_a_served || !ads_b_served) {
        ads_set_function(ADS_STOP);
      } else {
        // A and B are read back-to-back below; keep SPI_A's owner pinned to
        // ADS across that gap so WiFi/SD can't grab the bus between them
        // (see ads_a_and_b_done's doc comment).
        ads_a_and_b_done = false;

        ads_a_served = false;
        if (!ads_read_device(ADS1298_A)) {
          ads_read_failed(ADS1298_A);
          return;
        }
        /* The next DRDY arrived before this read finished: this sample may
         * already belong to the next conversion. */
        if (ads_a_data_ready) {
          atomic_inc(&ads_a_missed);
        }

        // Must be set before kicking off B, not after its busy-wait below:
        // B's completion ISR (spi_a.c) reads this flag to decide whether to
        // release SPI_A's owner, and it can fire before this thread resumes.
        ads_a_and_b_done = true;

        ads_b_served = false;
        if (!ads_read_device(ADS1298_B)) {
          ads_read_failed(ADS1298_B);
          return;
        }
        if (ads_b_data_ready) {
          atomic_inc(&ads_b_missed);
        }
      }
    }
  }
  ads_warn_missed();
}