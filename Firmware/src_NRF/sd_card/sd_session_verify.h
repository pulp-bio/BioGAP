/*
 * ----------------------------------------------------------------------
 *
 * File: sd_session_verify.h
 *
 * Last edited: 23.11.2026
 *
 * Copyright (C) 2026, ETH Zurich
 *
 * Authors:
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

#ifndef SD_SESSION_VERIFY_H
#define SD_SESSION_VERIFY_H

/**
 * @file sd_session_verify.h
 * @brief Debug: read a closed session file back and log a per-sensor summary
 *
 * - CONFIG_SD_SESSION_VERIFY (default n) -- debug builds only
 * - Called by the SD write thread right after a session closes
 * - Same parsing as read_sd_file.ipynb: header+tailer byte scan, unknown
 *   bytes skipped one at a time and counted as "unparsed"
 * - Per type: packets, counter range, counter gaps + estimated lost packets,
 *   timestamp dt min/avg/max; WULPUS also tx_rx_id mask (round-robin check)
 * - Ends with one PASS/FAIL line: FAIL on bad header, read error, any
 *   counter gap or any unparsed byte
 * - Aborts (logged) if a new session opens meanwhile: verification runs in
 *   the write thread, so it must not hold up a new recording
 */

/**
 * @brief Verify one closed session file and log the result.
 *
 * @param path Full path of the closed session file (e.g. "/SD:/session_03.bin").
 */
void sd_session_verify(const char *path);

#endif // SD_SESSION_VERIFY_H
