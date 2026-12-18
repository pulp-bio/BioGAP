/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_functions.h
 *
 * Last edited: 10.09.2026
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

/**
 * @file sd_card_functions.h
 * @brief SD Card Functions Interface
 */

#ifndef SD_CARD_FUNCTIONS_H
#define SD_CARD_FUNCTIONS_H

#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/fs/fs.h>
#include <string.h>
#include <stdbool.h>

/* Deliberately NOT including <ff.h> (raw ChaN FatFS API) here: this header
 * is pulled in unconditionally by core/command_dispatcher.c (for the
 * sd_card_stream_started()/stopped() no-op stubs when CONFIG_NRF_SD is off).
 * Only sd_card_init.c actually needs <ff.h> -- for the FATFS type backing
 * its fs_mount_t.fs_data -- and includes it directly itself. */

/* Mount point Zephyr's fs_mount() expects -- no trailing slash. SD_ROOT_PATH
 * (with the trailing slash) is for building sub-paths under it, e.g.
 * SD_ROOT_PATH "session_00.bin" -> "/SD:/session_00.bin". */
#define SD_MNT_POINT      "/SD:"
#define SD_ROOT_PATH      "/SD:/"
#define SD_BASE_FILE_NAME "session_"
#define SD_FILE_EXT       ".bin"
#define SD_MAX_SESSIONS   10000  /* session_00 .. session_9999 (%02d = min. width) */
#define PATH_MAX_LEN      260    /* Generous upper bound, matches Windows MAX_PATH. */

/* Signaled once by sd_card_init() (sd_card_init.c) after a successful mount,
 * so sd_card_appl.c's write thread knows it's safe to start looping. */
extern struct k_sem sd_card_start_sem;

/* True once sd_card_init() has successfully mounted the filesystem. Checked
 * by sd_card_session_start() and the diagnostic helpers below before
 * touching the card. */
extern bool sd_init_success;

/* True while a session file is open for writing, i.e. from
 * sd_card_session_start() until the write thread has closed the file after
 * sd_card_session_stop() (sd_card_appl.h). */
extern bool session_file_open;
extern struct fs_file_t session_file;

/* Full path of the *next* session file to open -- computed once at boot by
 * sd_card_init(), and re-computed by the write thread each time a session
 * is closed, so it's always ready for the next sd_card_session_start(). */
extern char session_file_name[PATH_MAX_LEN + 1];

/* Lock around every FatFs use outside the running recording: mounting, opening
 * and closing a session, and the USB file access (usb/usb_files.c). FatFs is
 * not thread-safe in this build (one shared name buffer). The recording's
 * writes need no lock: the file access leaves the card alone while a session
 * is open, which it checks with the lock held. Without CONFIG_BIOGAP_USB_FILES
 * there is only one user, and the lock compiles to nothing. */
#if defined(CONFIG_BIOGAP_USB_FILES)
extern struct k_mutex sd_fs_mutex;
static inline void sd_fs_lock(void) { k_mutex_lock(&sd_fs_mutex, K_FOREVER); }
static inline void sd_fs_unlock(void) { k_mutex_unlock(&sd_fs_mutex); }
#else
static inline void sd_fs_lock(void) {}
static inline void sd_fs_unlock(void) {}
#endif

/**
 * @brief List files in a directory on the SD card (logs each entry).
 * Called once from sd_card_init() after a successful mount, as a basic
 * "did this actually work" diagnostic.
 * @param path Directory path relative to SD_ROOT_PATH, or NULL for the root.
 * @return 0 on success, negative errno on failure.
 */
int sd_card_list_files(char *path);

/**
 * @brief Find the next unused session filename (session_00.bin, session_01.bin, ...).
 *
 * @param file_path Buffer to receive the full absolute path.
 * @param file_path_size Size of file_path.
 * @return 0 on success, -ENOSPC if all SD_MAX_SESSIONS names are taken,
 *         negative errno on an fs_stat() failure.
 */
int sd_card_get_next_session_file(char *file_path, size_t file_path_size);

/**
 * @brief One-shot open-append-write-close to an arbitrary file. Not used by
 * the streaming write path (see sd_card_appl.c's sd_card_write_thread(),
 * which keeps its own file open across many writes); kept for diagnostics
 * or manual one-off writes.
 *
 * @param filename Path relative to SD_ROOT_PATH is NOT assumed -- pass a
 *        bare filename; this prepends SD_ROOT_PATH itself.
 * @param data Bytes to write.
 * @param size In: bytes to write. Out: bytes actually written.
 * @return 0 on success, negative errno on failure.
 */
int sd_card_write(char const *const filename, char const *const data, size_t *size);

#endif // SD_CARD_FUNCTIONS_H
