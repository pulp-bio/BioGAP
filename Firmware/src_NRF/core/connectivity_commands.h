/*
 * ----------------------------------------------------------------------
 *
 * File: connectivity_commands.h
 *
 * Last edited: 07.05.2026
 *
 * Copyright (C) 2026, ETH Zurich
 *
 * Authors:
 * - Sebastian Frey (sefrey@iis.ee.ethz.ch), ETH Zurich
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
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

#ifndef CONNECTIVITY_COMMANDS_H
#define CONNECTIVITY_COMMANDS_H

#include <stdbool.h>

/**
 * @file connectivity_commands.h
 * @brief Connectivity Protocol Command Definitions
 *
 * This header defines the command codes used in the connectivity communication
 * protocol between the SENSEI board and the host application.
 */

/*==============================================================================
 * Connectivity Command Codes
 *============================================================================*/

#define GET_DEVICE_SETTINGS 13
#define REQUEST_HARDWARE_VERSION 14
#define GET_BOARD_STATE 15
#define REQUEST_BATTERY_STATE 17
#define START_EEG_STREAMING 18
#define STOP_EEG_STREAMING 19
#define SET_BOARD_STATE 20
#define RESET_BOARD 21
#define ENTER_BOOTLOADERT_MODE 22
#define SET_TRIGGER_STATE 23
#define GO_TO_SLEEP 24
#define RESET_GAP9 25
#define START_MIC_STREAMING 26
#define STOP_MIC_STREAMING 27
#define REQUEST_AVAILABLE_SENSORS 28
#define REQUEST_FIRMWARE_VERSION 29
#define REQUEST_CONNECTING_STRING 30
#define START_STREAMING_ALL 31
#define STOP_STREAMING_ALL 32
#define START_IMU_STREAMING 33
#define STOP_IMU_STREAMING 34
#define START_EEG_MIC_STREAMING 35
#define STOP_EEG_MIC_STREAMING 36
#define SET_DEVICE_SETTINGS 12
#define START_EMG_STREAMING 37
#define STOP_EMG_STREAMING 38
#define START_PPG_STREAMING 39
#define STOP_PPG_STREAMING 40
#define START_WULPUS_STREAMING 41
#define STOP_WULPUS_STREAMING 42
/* Extended battery/system status (v2). Response header 43 = 0x2B is chosen
 * to not collide with any streaming packet header (0x55 ExG, 0x56 IMU,
 * 0xAA MIC, 0x10-0x13 WULPUS, 0x70 PPG) - unlike the legacy
 * REQUEST_BATTERY_STATE echo (17 = 0x11), which is ambiguous with WULPUS
 * chunk 2 during ultrasound streaming. */
#define REQUEST_SYSTEM_STATUS 43

/* Combined EMG + IMU start/stop, one sync barrier (like START_EEG_MIC_STREAMING).
 * Used for the EMG + US + IMU setup: the host sends the WULPUS sequence
 * (START_WULPUS_STREAMING + MSP430 packages) first, then this.
 *   START: [53, ads_config(5)]   STOP: [54]
 * The Sense-Trigger (OptiTrack sync) is the extension on 57/58. */
#define START_EMG_IMU_STREAMING 53
#define STOP_EMG_IMU_STREAMING 54

/* Sense-Trigger (sensors/sense_trigger/): external sync I/O. 44-52 are taken
 * by mmWave/SET_BOARD_CONFIG (ble_commands.h), 53/54 by EMG + IMU, 55/56
 * left free. Payload bytes are 1-based, never 0x00 -- see
 * sense_trigger_appl.h. Sense packets use header 0x58. */
#define START_SENSE_STREAMING 57
#define STOP_SENSE_STREAMING 58

/* Deliberately NOT 250/251 (0xFA/0xFB): sensors/wulpus/wulpus_appl.c treats
 * those as protocol-internal "new config"/"restart" markers embedded in raw
 * MSP430 config bytes forwarded through the same dispatcher (see the
 * default: case in command_dispatcher.c) -- a WULPUS config fragment
 * legitimately starting with 250 or 251 would otherwise be intercepted here
 * as one of these commands instead of reaching wulpus_set_msp_config(). */
#define START_DUMMY_STREAMING 243
#define STOP_DUMMY_STREAMING 244
#define ESP_STOP_COMMAND 245

/* SD write-path isolation test: pushes fixed-size dummy chunks straight
 * into the SD write pipeline (sd_card_appl.c), independent of any real or
 * dummy sensor, so SD throughput/reliability can be characterized without
 * WULPUS/EXG timing in the loop. See sd_card_appl.h's SD_FILL_TEST_*. */
#define START_SD_FILL_TEST 246
#define STOP_SD_FILL_TEST 247
#define SET_SD_FILL_PERIOD_MS 248

/* Data save medium types */
typedef enum {
  NONE = 0,
  BLE = 1,
  WIFI = 2,
  SD = 3,
  SD_AND_BLE = 4,
  /* SD gets everything; BLE gets a thinned sanity-check stream
   * (core/ble_preview.h, CONFIG_BLE_PREVIEW_*) */
  SD_AND_BLE_PREVIEW = 5,
} data_save_medium;

/* Defined in main.c, set once at startup by the SET_BOARD_CONFIG handler
 * (command_dispatcher.c) after the GUI's first post-connection command. */
extern data_save_medium communication_medium;

/* Transport membership per medium -- use these instead of comparing against
 * individual enum values, so new combined modes can't be missed. */
static inline bool medium_has_ble(data_save_medium m) {
  return m == BLE || m == SD_AND_BLE || m == SD_AND_BLE_PREVIEW;
}

static inline bool medium_has_sd(data_save_medium m) {
  return m == SD || m == SD_AND_BLE || m == SD_AND_BLE_PREVIEW;
}

#endif // CONNECTIVITY_COMMANDS_H
