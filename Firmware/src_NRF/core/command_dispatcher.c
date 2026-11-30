/*
 * ----------------------------------------------------------------------
 *
 * File: command_dispatcher.c
 *
 * Last edited: 07.05.2026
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




#include "core/command_dispatcher.h"
#include <zephyr/logging/log.h>
#include "ble/ble_appl.h"
#include "ble/bluetooth.h"
#include "sensors/eeg/eeg_appl.h"
#include "sensors/emg/emg_appl.h"
#include "sensors/imu/imu_appl.h"
#include "sensors/mic/mic_appl.h"
#include "sensors/dummy_sensor/dummy_sensor_appl.h"
#include "sd_card/sd_card_appl.h"
#include "core/ble_preview.h"

nrf_shield_state_t nrf_shield_state = {false, false, false, false, false, false, false};  // Initialize all shields as disabled
#if defined(CONFIG_WI_FI)
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#include "wifi_sd_shield/wifi_sd_shield_defs.h"

uint16_t esp_spi_packet_size = 0; // Global variable to hold the size of the current SPI packet from ESP
#endif
#if defined(CONFIG_SENSOR_PPG_NEW)
#include "sensors/ppg_new/ppg_new_appl.h"
#endif
#if defined(CONFIG_SENSOR_WULPUS)
#include "sensors/wulpus/wulpus_appl.h"
#endif
#if defined(CONFIG_SENSOR_MMWAVE)
#include "sensors/mmWave/mmWave_appl.h"
#endif
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
#include <errno.h>
#include "sensors/sense_trigger/sense_trigger_appl.h"
#endif

uint8_t ads_config[5] = {6, 5, 2, 4, 0x10};      // For Exg Data. Hard-coded config with square wave
bool wulpus_restart_rcv = false;

LOG_MODULE_REGISTER(command_dispatcher, LOG_LEVEL_DBG);

/* SD leg of the SD* media. Without CONFIG_NRF_SD the SD leg is a no-op, so
 * SD_AND_BLE / SD_AND_BLE_PREVIEW still deliver their BLE leg (e.g. A/B
 * builds with the SD shield compiled out) instead of falling to default:
 * and dropping the packet entirely. */
static inline void dispatch_to_sd(uint8_t *data, uint16_t size) {
#if defined(CONFIG_NRF_SD)
  sd_card_queue_data(data, size);
#else
  ARG_UNUSED(data);
  ARG_UNUSED(size);
#endif
}

void dispatch_data(uint8_t *data, uint16_t size) {
  switch (communication_medium) {
  case BLE:
    send_data_ble((char *)data, (int16_t)size);
    break;
#if defined(CONFIG_WI_FI)
  case WIFI:
    add_data_to_esp_send_buffer(data, size);
    break;
#endif
  case SD:
    dispatch_to_sd(data, size);
    break;
  case SD_AND_BLE:
  case SD_AND_BLE_PREVIEW: /* responses are never thinned */
    dispatch_to_sd(data, size);
    send_data_ble((char *)data, (int16_t)size);
    break;
  default:
    LOG_ERR("dispatch_data(): invalid or unsupported communication_medium %d", communication_medium);
    break;
  }
}

void dispatch_stream_data(uint8_t *data, uint16_t size) {
  switch (communication_medium) {
  case BLE:
    add_data_to_send_buffer(data, size);
    break;
#if defined(CONFIG_WI_FI)
  case WIFI:
    add_data_to_esp_send_buffer(data, size);
    break;
#endif
  case SD:
    dispatch_to_sd(data, size);
    break;
  case SD_AND_BLE:
    dispatch_to_sd(data, size);
    add_data_to_send_buffer(data, size);
    break;
  case SD_AND_BLE_PREVIEW:
    dispatch_to_sd(data, size);
    if (ble_preview_pass_stream(data, size)) {
      add_data_to_send_buffer(data, size);
    }
    break;
  default:
    LOG_ERR("dispatch_stream_data(): invalid or unsupported communication_medium %d", communication_medium);
    break;
  }
}

/**
 * @brief Process Connectivity Command
 *
 * Handles all commands received from the connected device.
 * Connection can be either via Wi-Fi or BLE, depeding on the desired KConfig settings.
 * Commands include battery state requests, device settings, streaming
 * control (Nordic and microphone), board state management, and more.
 *
 * @param data Full received payload; data[0] is the command byte (see the
 *             header doc for how commands needing more than the opcode are
 *             handled when the transport can't supply it).
 * @param size Number of valid bytes in data (>= 1).
 */
void handle_connectivity_command(const uint8_t *data, uint16_t size) {
  uint8_t cmd = data[0];
  switch (cmd) {
  

  case SET_BOARD_CONFIG:
    LOG_DBG("======= SETTING BOARD CONFIG =======");
    uint8_t shiled_active = data[1];        // This will encode the combinations of active shields 
    uint8_t medium = data[2];
    
    LOG_DBG("Active shields: %d", shiled_active);

    // Update the nrf_shield_state based on the active shields
    switch (shiled_active) {

      // maybe try to find something smarther for later. Also move this swith case somewhere else
      case 0:
        nrf_shield_state.emg_enabled = true;
        nrf_shield_state.eeg_enabled = false;
        nrf_shield_state.ppg_enabled = false;
        nrf_shield_state.mmwave_enabled = false;
        nrf_shield_state.wulpus_enabled = false;
        nrf_shield_state.wifi_enabled = false;
        nrf_shield_state.sd_enabled = false;
        break;
      case 1:
        nrf_shield_state.emg_enabled = true;
        nrf_shield_state.eeg_enabled = false;
        nrf_shield_state.ppg_enabled = false;
        nrf_shield_state.mmwave_enabled = false;
        nrf_shield_state.wulpus_enabled = false;
        nrf_shield_state.wifi_enabled = false;
        nrf_shield_state.sd_enabled = false;
        break;
      case 2:
        nrf_shield_state.emg_enabled = false;
        nrf_shield_state.eeg_enabled = true;
        nrf_shield_state.ppg_enabled = false;
        nrf_shield_state.mmwave_enabled = false;
        nrf_shield_state.wulpus_enabled = false;
        nrf_shield_state.wifi_enabled = false;
        nrf_shield_state.sd_enabled = false;
        break;
      case 3:
        nrf_shield_state.emg_enabled = true;
        nrf_shield_state.eeg_enabled = true;
        nrf_shield_state.ppg_enabled = false;
        nrf_shield_state.mmwave_enabled = false;
        nrf_shield_state.wulpus_enabled = false;
        nrf_shield_state.wifi_enabled = false;
        nrf_shield_state.sd_enabled = false;
        break;
      default:
        LOG_ERR("Invalid active shields: %d", shiled_active);
        break;

    }
    switch (medium) {
      case NONE:
        communication_medium = NONE;
        LOG_INF("Transmission medium set to NONE");
        break;
      case BLE:
        communication_medium = BLE;
        LOG_INF("Transmission medium set to BLE");
        break;
      case WIFI:
        communication_medium = WIFI;
        LOG_INF("Transmission medium set to WiFi/SD");
        break;
      case SD:
        communication_medium = SD;
        LOG_INF("Transmission medium set to SD card only");
        break;
      case SD_AND_BLE:
        communication_medium = SD_AND_BLE;
        LOG_INF("Transmission medium set to SD card and BLE");
        break;
      case SD_AND_BLE_PREVIEW:
        communication_medium = SD_AND_BLE_PREVIEW;
        LOG_INF("Transmission medium set to SD card + BLE preview");
        break;
      default:
        LOG_ERR("Invalid transmission medium: %d", medium);
        break;
    }
    break;
  case REQUEST_BATTERY_STATE:
    LOG_DBG("Ping REQUEST_BATTERY_STATE");
    size_t out_len = 0;
    uint8_t bat_data[7];
    if (system_status_build_packet(bat_data, sizeof(bat_data), &out_len) == 0) {
      dispatch_data(bat_data, (uint16_t)out_len);
    } else {
      LOG_ERR("Failed to build battery status packet");
    }
    break;

  case REQUEST_SYSTEM_STATUS: {
    LOG_DBG("Ping REQUEST_SYSTEM_STATUS");
    size_t status_len = 0;
    uint8_t status_data[SYSTEM_STATUS_PACKET_LEN];
    if (system_status_build_system_status_packet(status_data, sizeof(status_data), &status_len) == 0) {
      dispatch_data(status_data, (uint16_t)status_len);
    } else {
      LOG_ERR("Failed to build system status packet");
    }
    break;
  }

  case GET_DEVICE_SETTINGS:
    LOG_DBG("Ping GET_DEVICE_SETTINGS");
    system_status_send_device_settings();
    break;

  case SET_DEVICE_SETTINGS:
    LOG_DBG("Ping SET_DEVICE_SETTINGS");
    break;

  case REQUEST_CONNECTING_STRING:
    LOG_DBG("Ping REQUEST_CONNECTING_STRING");
    system_status_send_ready();
    break;

  case REQUEST_HARDWARE_VERSION:
    LOG_DBG("Ping REQUEST_HARDWARE_VERSION");
    system_status_send_hardware_version();
    break;

  case REQUEST_FIRMWARE_VERSION:
    LOG_DBG("Ping REQUEST_FIRMWARE_VERSION");
    system_status_send_firmware_version();
    break;

  case REQUEST_AVAILABLE_SENSORS:
    LOG_DBG("Ping REQUEST_AVAILABLE_SENSORS");
    system_status_send_available_sensors();
    break;

  case GET_BOARD_STATE: {
    LOG_DBG("Ping GET_BOARD_STATE");
    int8_t current_state = system_status_get_board_state();
    LOG_DBG("Sending current state: %d", current_state);

    dispatch_data((uint8_t *)&current_state, 1);
    break;
  }

  case SET_BOARD_STATE:
    LOG_DBG("Ping SET_BOARD_STATE");
    /* ble_data_available is only meaningfully populated when this command
     * physically arrived over BLE -- true in every mode except WIFI, since
     * the ESP relay is the only non-BLE command channel and it only exists
     * when communication_medium == WIFI. */
    if (communication_medium != WIFI) {
      LOG_DBG(".data[1], %d", ble_data_available.data[1]);
      LOG_DBG(".data[2], %d", ble_data_available.data[2]);

      if (ble_data_available.data[1] == 1) {
        system_status_set_board_state(STATE_STREAMING_NORDIC);
      } else {
        system_status_set_board_state(STATE_GAP9_MASTER);
      }
    } else {
      /* TODO: Handle SET_BOARD_STATE from WiFi transport */
    }

    if (system_status_get_board_state() == STATE_STREAMING_NORDIC) {
      ads_set_function(ADS_STILL);
    } else {
      ads_set_function(ADS_INIT_GAP9_CTRL);
    }
    break;

  case RESET_GAP9:
    LOG_DBG("Ping RESET_GAP9");
    break;

  case RESET_BOARD:
    LOG_DBG("Ping RESET_BOARD");
    break;

  case SET_TRIGGER_STATE:
    LOG_DBG("Ping SET_TRIGGER_STATE (deprecated - trigger removed)");
    break;

  case ENTER_BOOTLOADERT_MODE:
    LOG_DBG("Ping ENTER_BOOTLOADER_MODE");
    break;

  case GO_TO_SLEEP:
    LOG_DBG("Ping GO_TO_SLEEP");
    break;


  case START_DUMMY_STREAMING:
    LOG_INF("Ping START_DUMMY_STREAMING");
    if (medium_has_ble(communication_medium)) {
      /* Reset packet counters for new session */
      ble_reset_packet_counters();
    }
    LOG_INF("Starting DUMMY streaming");
  #if defined(CONFIG_WI_FI)
    if (communication_medium == WIFI) {
      /* TODO: reset WiFi transport packet counters */
      // check the status of Wi-Fi state machine
      if(nrf_esp_comm_state != NRF_ESP_IDLE){
          LOG_INF("NRF-ESP communication state is not idle (current state: %d) - new streaming session may be delayed until current communication is complete.", nrf_esp_comm_state);
      }
      nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
    }
  #endif
  #if defined(CONFIG_DUMMY_SENSOR)
    //esp_spi_packet_size = DUMMY_SENSOR_PCKT_SIZE; // Set the expected SPI packet size for dummy sensor
    sd_card_stream_started();
    dummy_sensor_start_streaming();
  #else
    LOG_WRN("Dummy sensor not built (CONFIG_DUMMY_SENSOR=n) - ignoring START_DUMMY_STREAMING");
  #endif
    break;


  case STOP_DUMMY_STREAMING:
    LOG_INF("Ping STOP_DUMMY_STREAMING");
  #if defined(CONFIG_WI_FI)
    if (communication_medium == WIFI) {
      nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
    }
  #endif
  #if defined(CONFIG_DUMMY_SENSOR)
    dummy_sensor_stop_streaming();
    sd_card_stream_stopped();
  #else
    LOG_WRN("Dummy sensor not built (CONFIG_DUMMY_SENSOR=n) - ignoring STOP_DUMMY_STREAMING");
  #endif
    if (communication_medium == WIFI) {
      /* TODO: print WiFi transport stats */
    } else if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    }
    break;

  /* SD write-path isolation test -- see connectivity_commands.h and
   * sd_card_appl.c's "SD write-path isolation test" section. Independent
   * of the dummy sensor above: no sensor timing/handshake involved.
   * Only built with CONFIG_NRF_SD (sd_fill_test_* live in sd_card_appl.c). */
#if defined(CONFIG_NRF_SD)
  case START_SD_FILL_TEST: {
    LOG_INF("Ping START_SD_FILL_TEST");
    uint32_t period_ms = SD_FILL_TEST_DEFAULT_PERIOD_MS;
    if (size > 2) {
      period_ms = sd_fill_test_decode_period(data[1], data[2]);
    } else {
      LOG_WRN("START_SD_FILL_TEST without a period value - defaulting to %u ms", period_ms);
    }
    sd_fill_test_start(period_ms);
    break;
  }

  case STOP_SD_FILL_TEST:
    LOG_INF("Ping STOP_SD_FILL_TEST");
    sd_fill_test_stop();
    break;

  case SET_SD_FILL_PERIOD_MS:
    LOG_INF("Ping SET_SD_FILL_PERIOD_MS");
    if (size > 2) {
      sd_fill_test_set_period_ms(sd_fill_test_decode_period(data[1], data[2]));
    } else {
      LOG_WRN("SET_SD_FILL_PERIOD_MS without a period value - ignored");
    }
    break;
#endif /* CONFIG_NRF_SD */

  case START_EEG_STREAMING:
    LOG_INF("Ping START_EEG_STREAMING");
    // the other bytes are the ads configuration
    memcpy(ads_config, data + 1, 5);
    LOG_INF("Received ADS configuration: 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X", ads_config[0], ads_config[1], ads_config[2], ads_config[3], ads_config[4]);

    // Check if we have extra data (relevant for the comined EEG-US streaming)

    if(size > 6) {
      LOG_INF("Received extra data for EEG streaming: %d bytes", size - 6);
      uint8_t *extra_data = data + 6;
      // Call recursively the function to handle the extra data as a new command
      handle_connectivity_command(extra_data, size - 6);
    }
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset BLE packet counters for new session */
    }
  #if defined(CONFIG_WI_FI)
    if (communication_medium == WIFI) {
      if (nrf_esp_comm_state != NRF_ESP_IDLE) {
          LOG_INF("NRF-ESP communication state is not idle (current state: %d) - new streaming session may be delayed until current communication is complete.", nrf_esp_comm_state);
      }
      nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
    }
  #endif
    sd_card_stream_started();
    eeg_start_streaming(&ads_config[0]);
    break;

  case STOP_EEG_STREAMING:
    LOG_INF("Ping STOP_EEG_STREAMING");
    eeg_stop_streaming();
    sd_card_stream_stopped();
    if(size > 1) {
      LOG_INF("Received extra data for STOP_EEG_STREAMING: %d bytes", size - 1);
      uint8_t *extra_data = data + 1;
      // Call recursively the function to handle the extra data as a new command
      handle_connectivity_command(extra_data, size - 1);
    }
    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    }
  #if defined(CONFIG_WI_FI)
    else if (communication_medium == WIFI) {
      nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
    }
  #endif
    break;

  case START_EMG_STREAMING:
    LOG_INF("Ping START_EMG_STREAMING");
    // the other bytes are the ads configuration
    memcpy(ads_config, data + 1, 5);
    LOG_INF("Received ADS configuration: 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X", ads_config[0], ads_config[1], ads_config[2], ads_config[3], ads_config[4]);

    // Check if we have extra data (relevant for the comined EMG-US streaming)

    if(size > 6) {
      LOG_INF("Received extra data for EMG streaming: %d bytes", size - 6);
      uint8_t *extra_data = data + 6;
      // Call recursively the function to handle the extra data as a new command
      handle_connectivity_command(extra_data, size - 6);
    }
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset packet counters for new session */
    }
  #if defined(CONFIG_WI_FI)
    if (communication_medium == WIFI) {
      if (nrf_esp_comm_state != NRF_ESP_IDLE) {
          LOG_INF("NRF-ESP communication state is not idle (current state: %d) - new streaming session may be delayed until current communication is complete.", nrf_esp_comm_state);
      }
      nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
    }
  #endif
    LOG_INF("Starting EMG streaming");
    sd_card_stream_started();
    emg_start_streaming(&ads_config[0]);
    break;

  case STOP_EMG_STREAMING:
    LOG_INF("Ping STOP_EMG_STREAMING");
    emg_stop_streaming();
    sd_card_stream_stopped();
    if(size > 1) {
      LOG_INF("Received extra data for STOP_EMG_STREAMING: %d bytes", size - 1);
      uint8_t *extra_data = data + 1;
      // Call recursively the function to handle the extra data as a new command
      handle_connectivity_command(extra_data, size - 1);
    }
    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    }
  #if defined(CONFIG_WI_FI)
    else if (communication_medium == WIFI) {
      nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
    }
  #endif
    break;

  case START_PPG_STREAMING:
    #if defined(CONFIG_SENSOR_PPG_NEW)
    LOG_INF("Ping START_PPG_STREAMING");
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters();
    }
    {
      /*
       * Payload layout (bytes after command code 39):
       *   [1]  sensor_mask
       *   [2]  sample_rate_hz
       *   [3]  led_green     (0x00 = disable)
       *   [4]  led_ir        (0x00 = disable)
       *   [5]  led_red       (0x00 = disable)
       *   [6]  led_range     (0-3 index)
       *   [7]  tint          (0-3 index)
       *   [8]  adc_range     (0-3 index)
       *   [9]  sample_avg    (0-7 index)
       *   [10] alc_enable    (0/1)
       *   [11] proximity_enable (0/1)
       * Total packet size: 12 bytes (cmd + 11 config bytes).
       * If the payload is shorter than expected (e.g. the WiFi shield's
       * fixed-size command transaction, which only ever supplies the
       * opcode), missing bytes fall back to these defaults.
       */
      const uint8_t *d = data;
      uint16_t       n = size;

      ppg_config_t pcfg = {
        .sensor_mask      = (n >  1) ? d[1]  : 0x01,
        .sample_rate_hz   = (n >  2) ? d[2]  : 125,
        .led_green        = (n >  3) ? d[3]  : 0x7F,
        .led_ir           = (n >  4) ? d[4]  : 0x7F,
        .led_red          = (n >  5) ? d[5]  : 0x7F,
        .led_range        = (n >  6) ? d[6]  : 3,   /* default 32k */
        .tint             = (n >  7) ? d[7]  : 3,   /* default 117.3 µs */
        .adc_range        = (n >  8) ? d[8]  : 3,   /* default 32k */
        .sample_avg       = (n >  9) ? d[9]  : 0,   /* default 1x */
        .alc_enable       = (n > 10) ? d[10] : 1,   /* default on */
        .proximity_enable = (n > 11) ? d[11] : 0,   /* default off */
      };

      sd_card_stream_started();
      ppg_new_start_streaming(&pcfg);
    }
    #endif
    break;

  case STOP_PPG_STREAMING:
    #if defined(CONFIG_SENSOR_PPG_NEW)
    LOG_INF("Ping STOP_PPG_STREAMING");
    ppg_new_stop_streaming();
    sd_card_stream_stopped();
    #endif
    break;

  case START_WULPUS_STREAMING:
    #if defined(CONFIG_SENSOR_WULPUS)
      LOG_INF("Ping START_WULPUS_STREAMING");

      /* Clear the post-stop "absorb one package, don't restart" latch (see
       * wulpus_stop()/wulpus_set_msp_config()) before a genuine new config
       * arrives -- normally already cleared by the previous stop's trailing
       * restart package, but if that was ever lost this would otherwise
       * silently swallow this real start too. */
      wulpus_reset_stop_flag();

      #if defined(CONFIG_WI_FI)
      if (communication_medium == WIFI) {
        // ESP relay accumulates the whole config+start sequence and sends it
        // as one control frame, so both packages are already back-to-back
        // in data[] -- no need to wait for a second, separate dispatch.

        LOG_INF("WULPUS config package received, forwarding to wulpus_set_msp_config");

        if (nrf_esp_comm_state != NRF_ESP_IDLE) {
            LOG_INF("NRF-ESP communication state is not idle (current state: %d) - new streaming session may be delayed until current communication is complete.", nrf_esp_comm_state);
        }
        nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
        wulpus_set_msp_config(&data[1], MSP_RESTART_PCK_LEN);
        wulpus_set_msp_config(&data[1 + MSP_RESTART_PCK_LEN], MSP_RESTART_PCK_LEN);
        LOG_INF("WULPUS config package forwarded to wulpus_set_msp_config");
        wulpus_cfg_sent = true; // Set the flag to indicate that the WULPUS config has been sent to the MSP430
      } else
      #endif
      {
        // BLE-channel streaming (BLE, SD, SD_AND_BLE) -- this message is the
        // 1-byte opcode alone; the real restart/conf packages arrive later as
        // their own separate messages, forwarded to wulpus_set_msp_config via
        // default: below once wulpus_restart_rcv is set. Calling
        // wulpus_set_msp_config here too used to read past this message into
        // stale bytes left over from whatever BLE write preceded it, which
        // armed HOST_LINK_RDY on garbage on every restart after the first.
        LOG_INF("WULPUS start received; awaiting restart/conf packages");
      }

      wulpus_restart_rcv = true; // Set the flag to indicate that a restart command has been received
      sd_card_stream_started();
    #endif
    break;

  case STOP_WULPUS_STREAMING:
    #if defined(CONFIG_SENSOR_WULPUS)
      LOG_INF("Ping STOP_WULPUS_STREAMING");
      wulpus_stop();
      sd_card_stream_stopped();
      /* Do NOT clear wulpus_restart_rcv here: the host's stop sequence sends
       * a trailing restart package (BLE-fragmented, arriving via default:
       * below) right after this command, meant as the MSP430's stop/reset
       * signal. Clearing the flag immediately made default: silently drop
       * that package every single time (confirmed via logs -- no "forwarding
       * to wulpus_set_msp_config" ever printed for it), so the MSP430 never
       * got told to reset at stop. Leaving the flag set means default: still
       * forwards it; it only matters again on the next START_WULPUS_STREAMING,
       * which re-sets it to true anyway.
       */
      #if defined(CONFIG_WI_FI)
        if (communication_medium == WIFI) {
          nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
        }
      #endif
    #endif
    break;

  case START_MIC_STREAMING:
    LOG_INF("Ping START_MIC_STREAMING");
    sd_card_stream_started();
    mic_start_streaming();
    break;

  case STOP_MIC_STREAMING:
    LOG_INF("Ping STOP_MIC_STREAMING");
    mic_stop_streaming();
    sd_card_stream_stopped();
    break;

  case START_EEG_MIC_STREAMING:
    LOG_DBG("Ping START_EEG_MIC_STREAMING");
    // the other bytes are the ads configuration
    memcpy(ads_config, data + 1, 5);
    LOG_INF("Received ADS configuration: 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X", ads_config[0], ads_config[1], ads_config[2], ads_config[3], ads_config[4]);
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset packet counters for new session */
    } else if (communication_medium == WIFI) {
      /* TODO: reset WiFi transport packet counters */
    }
    sync_begin(2);               /* Setup sync barrier for 2 subsystems (EEG + MIC) */
    sd_card_stream_started();
    mic_start_streaming();
    eeg_start_streaming(&ads_config[0]);
    break;

  case STOP_EEG_MIC_STREAMING:
    LOG_DBG("Ping STOP_EEG_MIC_STREAMING");
    mic_stop_streaming();
    eeg_stop_streaming();
    sd_card_stream_stopped();

    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    } else if (communication_medium == WIFI) {
      /* TODO: print WiFi transport stats */
    }
    sync_reset();             /* Clean up sync state */
    break;


  case START_STREAMING_ALL:
    LOG_DBG("Ping START_STREAMING_ALL");
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset BLE packet counters for new session */
    } else if (communication_medium == WIFI) {
      /* TODO: reset WiFi transport packet counters */
    }
    sync_begin(3);               /* Setup sync barrier for 2 subsystems (EEG + MIC + IMU) */
    sd_card_stream_started();
    mic_start_streaming();
    eeg_start_streaming(&ads_config[0]);
    imu_start_streaming();
    break;

  case STOP_STREAMING_ALL:
    LOG_DBG("Ping STOP_STREAMING_ALL");
    mic_stop_streaming();
    eeg_stop_streaming();
    imu_stop_streaming();
    sd_card_stream_stopped();

    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    } else if (communication_medium == WIFI) {
      /* TODO: print WiFi transport stats */
    }
    sync_reset();             /* Clean up sync state */
    break;


  case START_IMU_STREAMING:
    LOG_DBG("Ping START_IMU_STREAMING");
    sd_card_stream_started();
    imu_start_streaming();
    break;
  case STOP_IMU_STREAMING:
    LOG_DBG("Ping STOP_IMU_STREAMING");
    imu_stop_streaming();
    sd_card_stream_stopped();
    break;

  /* EMG + IMU together, released by one sync barrier (EMG waits on
   * SYNC_SUBSYSTEM_EXG, IMU on SYNC_SUBSYSTEM_IMU). Payload = ADS config,
   * as START_EMG_STREAMING. WULPUS keeps its own 41/42 sequence. */
  case START_EMG_IMU_STREAMING:
    /* Exact length only: an unknown-length payload starting with 53 may be a
     * raw MSP430 config fragment -> keep forwarding it to WULPUS (default:) */
    if (size != 6) {
      goto not_a_command;
    }
    LOG_INF("Ping START_EMG_IMU_STREAMING");
    memcpy(ads_config, data + 1, 5);
    LOG_INF("Received ADS configuration: 0x%02X 0x%02X 0x%02X 0x%02X 0x%02X", ads_config[0],
            ads_config[1], ads_config[2], ads_config[3], ads_config[4]);
  #ifndef CONFIG_WI_FI
    ble_reset_packet_counters(); /* Reset packet counters for new session */
  #else
    if (nrf_esp_comm_state != NRF_ESP_IDLE) {
        LOG_INF("NRF-ESP communication state is not idle (current state: %d) - new streaming session may be delayed until current communication is complete.", nrf_esp_comm_state);
    }
    nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
  #endif
    sync_begin(2);               /* Sync barrier for 2 subsystems (EMG + IMU) */
    imu_start_streaming();
    emg_start_streaming(&ads_config[0]);
    break;

  case STOP_EMG_IMU_STREAMING:
    if (size != 1) {
      goto not_a_command; /* see START_EMG_IMU_STREAMING */
    }
    LOG_INF("Ping STOP_EMG_IMU_STREAMING");
    emg_stop_streaming();
    imu_stop_streaming();
  #ifndef CONFIG_WI_FI
    ble_print_packet_stats(); /* Print BLE packet stats */
  #else
    nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
  #endif
    sync_reset();             /* Clean up sync state */
    break;

  /* The case labels themselves are conditional, not just their bodies: without
   * the radar, opcodes 44-51 must keep falling through to default:, which
   * forwards unrecognised payloads to the WULPUS MSP430 (a config blob may
   * legitimately start with one of these bytes). */
#if defined(CONFIG_SENSOR_MMWAVE)
  case TURN_ON_MMWAVE:
    LOG_INF("Ping TURN_ON_MMWAVE");
    mmWave_power_on();
    break;

  case TURN_OFF_MMWAVE:
    LOG_INF("Ping TURN_OFF_MMWAVE");
    mmWave_power_off();
    break;

  case CONFIGURE_MMWAVE:
    LOG_INF("Ping CONFIGURE_MMWAVE");
    mmWave_configure();
    break;

  case START_MMWAVE_STREAMING:
    LOG_INF("Ping START_MMWAVE_STREAMING");
    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset packet counters for new session */
    }
    sd_card_stream_started();
    mmWave_start_streaming();
    break;

  case STOP_MMWAVE_STREAMING:
    LOG_INF("Ping STOP_MMWAVE_STREAMING");
    mmWave_stop_streaming();
    sd_card_stream_stopped();
    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    }
    break;

  /* The three setters below take their value from data[1]; a caller that can
   * only supply the opcode leaves the current setting in place. */
  case CHANGE_IFGAIN_MMWAVE:
    LOG_INF("Ping CHANGE_IFGAIN_MMWAVE");
    if (size > 1) {
      mmWave_set_ifGain(data[1]);
    } else {
      LOG_WRN("CHANGE_IFGAIN_MMWAVE without a value byte - ignored");
    }
    break;

  case CHANGE_TXPOWER_MMWAVE:
    LOG_INF("Ping CHANGE_TXPOWER_MMWAVE");
    if (size > 1) {
      mmWave_set_txPower(data[1]);
    } else {
      LOG_WRN("CHANGE_TXPOWER_MMWAVE without a value byte - ignored");
    }
    break;

  case CHANGE_FPS_MMWAVE:
    LOG_INF("Ping CHANGE_FPS_MMWAVE");
    if (size > 1) {
      mmWave_set_fps(data[1]);
    } else {
      LOG_WRN("CHANGE_FPS_MMWAVE without a value byte - ignored");
    }
    break;
#endif /* CONFIG_SENSOR_MMWAVE */

  /* Conditional case labels, same reason as the mmWave block above: without
   * the Sense-Trigger, opcodes 57/58 keep falling through to default:.
   * Payload bytes are 1-based (never 0x00), see sense_trigger_appl.h:
   *   START: [57, edge, (trigger)]   STOP: [58, (trigger)] */
#if defined(CONFIG_SENSOR_SENSE_TRIGGER)
  case START_SENSE_STREAMING: {
    LOG_INF("Ping START_SENSE_STREAMING");
    uint8_t edge = (size > 1) ? data[1] : SENSE_EDGE_RISING;

    if (medium_has_ble(communication_medium)) {
      ble_reset_packet_counters(); /* Reset packet counters for new session */
    }
  #if defined(CONFIG_WI_FI)
    if (communication_medium == WIFI) {
      nrf_esp_comm_state = SEND_TO_ESP; // Set state to allow sending data to ESP
    }
  #endif

    /* Arm SENSE before raising TRIGGER: the external system's first sync
     * edge may follow the trigger immediately */
    sd_card_stream_started();
    if (sense_start_streaming(edge) != 0) {
      sd_card_stream_stopped();
      break;
    }
    if (size > 2) {
      sense_trigger_set(data[2]);
    }
    break;
  }

  case STOP_SENSE_STREAMING:
    LOG_INF("Ping STOP_SENSE_STREAMING");

    /* Release TRIGGER first, then disarm SENSE and flush the queued events
     * before the SD session closes */
    if (size > 1) {
      sense_trigger_set(data[1]);
    }
    if (sense_stop_streaming() != -EALREADY) {
      sd_card_stream_stopped();
    }

    if (medium_has_ble(communication_medium)) {
      ble_print_packet_stats(); /* Print BLE packet stats */
    }
  #if defined(CONFIG_WI_FI)
    else if (communication_medium == WIFI) {
      nrf_esp_comm_state = NRF_ESP_IDLE; // Reset state to idle to block sending data to ESP
    }
  #endif
    break;
#endif /* CONFIG_SENSOR_SENSE_TRIGGER */

  default:
  not_a_command:
    /*
     * Command code not recognised - treat the full payload as MSP430
     * configuration for the WULPUS dongle (which sends raw config bytes
     * without a preceding command code, exactly as the old nRF52 firmware).
     */
    #if defined(CONFIG_SENSOR_WULPUS)
        if (wulpus_restart_rcv == true) {
          LOG_INF("Default WULPUS command handler"); 
          LOG_INF("Received WULPUS configuration after restart command, forwarding to wulpus_set_msp_config");
          wulpus_set_msp_config(data, size);
        }
    #else
        LOG_WRN("Unrecognised command: %u", cmd);
    #endif
    break;
  }
}
