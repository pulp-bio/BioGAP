/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_functions.c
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
 * @file sd_card_functions.c
 * @brief SD Card Functions Implementation
 */

#include "sd_card_functions.h"

LOG_MODULE_REGISTER(sd_card_functions, LOG_LEVEL_INF);

int sd_card_list_files(char *path)
{
	int ret;
	struct fs_dir_t dirp;
	static struct fs_dirent entry;
	char abs_path_name[PATH_MAX_LEN + 1] = SD_ROOT_PATH;

	if (!sd_init_success) {
		return -ENODEV;
	}
	fs_dir_t_init(&dirp);

	if (path == NULL) {
		ret = fs_opendir(&dirp, SD_ROOT_PATH);
		if (ret) {
			LOG_ERR("Open SD card root dir failed");
			return ret;
		}
	} else {
		if (strlen(path) > CONFIG_FS_FATFS_MAX_LFN) {
			LOG_ERR("Path is too long");
			return -ENAMETOOLONG;
		}

		strcat(abs_path_name, path);

		ret = fs_opendir(&dirp, abs_path_name);
		if (ret) {
			LOG_ERR("Open assigned path failed");
			return ret;
		}
	}
	while (true) {
		ret = fs_readdir(&dirp, &entry);
		if (ret) {
			return ret;
		}

		if (entry.name[0] == 0) {
			break;
		}

		if (entry.type == FS_DIR_ENTRY_DIR) {
			LOG_INF("[DIR ] %s", entry.name);
		} else {
			LOG_INF("[FILE] %s", entry.name);
		}
	}

	ret = fs_closedir(&dirp);
	if (ret) {
		LOG_ERR("Close SD card root dir failed");
		return ret;
	}

	return 0;
}

int sd_card_write(char const *const filename, char const *const data, size_t *size)
{
	struct fs_file_t f_entry;
	char abs_path_name[PATH_MAX_LEN + 1] = SD_ROOT_PATH;
	int ret;

	if (!sd_init_success) {
		return -ENODEV;
	}

	if (strlen(filename) > CONFIG_FS_FATFS_MAX_LFN) {
		LOG_ERR("Filename is too long");
		return -ENAMETOOLONG;
	}

	strcat(abs_path_name, filename);
	fs_file_t_init(&f_entry);

	ret = fs_open(&f_entry, abs_path_name, FS_O_CREATE | FS_O_WRITE | FS_O_APPEND);
	if (ret) {
		LOG_ERR("Create file failed");
		return ret;
	}

	/* If the file exists, moves the file position pointer to the end of the file */
	ret = fs_seek(&f_entry, 0, FS_SEEK_END);
	if (ret) {
		LOG_ERR("Seek file pointer failed");
		return ret;
	}

	ret = fs_write(&f_entry, data, *size);
	if (ret < 0) {
		LOG_ERR("Write file failed");
		return ret;
	}

	*size = ret;

	ret = fs_close(&f_entry);
	if (ret) {
		LOG_ERR("Close file failed");
		return ret;
	}

	return 0;
}

int sd_card_get_next_session_file(char *file_path, size_t file_path_size)
{
	/* One root-dir pass -> highest existing session_NN.bin, next = max + 1.
	 * - was: fs_stat() per number from 0 (each a full dir scan), ~1.8 s
	 *   with 84 files
	 * - numbering stays chronological (gaps from deleted files are not
	 *   reused) */
	struct fs_dir_t dirp;
	struct fs_dirent entry;
	const size_t base_len = strlen(SD_BASE_FILE_NAME);
	int next = 0;
	int ret;

	fs_dir_t_init(&dirp);
	ret = fs_opendir(&dirp, SD_ROOT_PATH);
	if (ret) {
		LOG_ERR("Open SD card root dir failed: %d", ret);
		return ret;
	}

	while (true) {
		ret = fs_readdir(&dirp, &entry);
		if (ret) {
			LOG_ERR("Read SD card root dir failed: %d", ret);
			fs_closedir(&dirp);
			return ret;
		}
		if (entry.name[0] == 0) {
			break;
		}
		if (entry.type != FS_DIR_ENTRY_FILE ||
		    strncmp(entry.name, SD_BASE_FILE_NAME, base_len) != 0) {
			continue;
		}
		/* "session_<digits>.bin" */
		const char *p = entry.name + base_len;
		int num = 0;
		int digits = 0;
		while (*p >= '0' && *p <= '9' && digits < 6) {
			num = num * 10 + (*p - '0');
			p++;
			digits++;
		}
		if (digits > 0 && strcmp(p, SD_FILE_EXT) == 0 && num + 1 > next) {
			next = num + 1;
		}
	}
	fs_closedir(&dirp);

	if (next >= SD_MAX_SESSIONS) {
		LOG_ERR("No free session filename available");
		return -ENOSPC;
	}

	snprintf(file_path, file_path_size, "%s%s%02d%s",
		 SD_ROOT_PATH, SD_BASE_FILE_NAME, next, SD_FILE_EXT);
	LOG_INF("Next session file: %s", file_path);
	return 0;
}
