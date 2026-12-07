/*
 * ----------------------------------------------------------------------
 *
 * File: usb_files.h
 *
 * Last edited: 07.12.2026
 *
 * Copyright (C) 2026, ETH Zurich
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

#ifndef USB_FILES_H
#define USB_FILES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* SD card file access over USB (CONFIG_BIOGAP_USB_FILES): list, read and
 * delete files for the BioGAP SD readout tool. Protocol: docs/protocol.md in
 * the BioGAP-SD-readout repository, short version in
 * Documentation/firmware/ble_protocol.md.
 *
 * usb_files.c       file commands, independent of the port
 * usb_files_port.c  the CDC-ACM port
 *
 * Recording wins: while anything streams, the card is not touched and the
 * host gets BUSY. */

/** First byte of a request; not used by any command in ble_commands.h */
#define USB_FILES_REQUEST 0x3C

/** Longest decoded request, including the CRC */
#define USB_FILES_REQUEST_MAX 234

/**
 * @brief Take one decoded request frame. Checks it, queues it and returns;
 * the reply follows through usb_files_port_write().
 */
void usb_files_request(const uint8_t *frame, size_t len);

/* Provided by the port: */

/** @brief Set up the CDC-ACM port. Call after usb_enable(). */
void usb_files_port_init(void);

/** @brief True while a host has the port open (DTR set). */
bool usb_files_port_is_open(void);

/**
 * @brief Send bytes as they are. Waits for space; nothing is dropped while
 * the host reads. One caller at a time.
 * @return false if the host closed the port or stopped reading for 5 s
 */
bool usb_files_port_write(const uint8_t *data, size_t len);

#endif // USB_FILES_H
