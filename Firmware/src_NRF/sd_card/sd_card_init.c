/*
 * ----------------------------------------------------------------------
 *
 * File: sd_card_init.c
 *
 * Adapted from:
 * https://github.com/too1/ncs-le-audio-sd-card-playback/blob/master/src/modules/sd_card.c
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
 * @file sd_card_init.c
 * @brief SD Card Initialization Functions
 *
 * One-time mount + first-session-filename bring-up. Per-session file
 * open/close/advance lives in sd_card_appl.c instead (sd_card_session_start()/
 * sd_card_session_stop()), since that can happen many times per boot.
 */

#include "sd_card_init.h"
#include <ff.h> /* FATFS */

LOG_MODULE_REGISTER(sd_card_inits, LOG_LEVEL_INF);

K_SEM_DEFINE(sd_card_start_sem, 0, 1);

bool sd_init_success = false;
bool session_file_open = false;
struct fs_file_t session_file;
char session_file_name[PATH_MAX_LEN + 1];

static FATFS fat_fs;
static struct fs_mount_t mnt_pt = {
	.type = FS_FATFS,
	.fs_data = &fat_fs,
	.mnt_point = SD_MNT_POINT,
};

int sd_card_init(void)
{
	int ret;
	static const char *sd_dev = "SD";
	uint64_t sd_card_size_bytes;
	uint32_t sector_count;
	size_t sector_size;

	LOG_INF("Initializing disk access for SD card...");

	ret = disk_access_init(sd_dev);
	if (ret) {
		LOG_ERR("SD card init failed (disk_access_init ret=%d), please check if SD card inserted", ret);
		return ret;
	}
	LOG_INF("disk_access_init() successful");

	

	ret = disk_access_ioctl(sd_dev, DISK_IOCTL_GET_SECTOR_COUNT, &sector_count);
	if (ret) {
		LOG_ERR("Unable to get sector count");
		return ret;
	}
	LOG_DBG("Sector count: %d", sector_count);

	ret = disk_access_ioctl(sd_dev, DISK_IOCTL_GET_SECTOR_SIZE, &sector_size);
	if (ret) {
		LOG_ERR("Unable to get sector size");
		return ret;
	}
	LOG_DBG("Sector size: %d bytes", sector_size);

	sd_card_size_bytes = (uint64_t)sector_count * sector_size;
	LOG_INF("SD card volume size: %d MB", (uint32_t)(sd_card_size_bytes >> 20));

	ret = fs_mount(&mnt_pt);
	if (ret) {
		LOG_ERR("Mnt. disk failed, could be format issue. should be FAT/exFAT");
		return ret;
	}

	/* TEMP DIAGNOSTIC: f_frsize is the cluster/allocation-unit size FatFs
	 * itself is using for this card, in bytes (fs->csize sectors * sector
	 * size -- see fat_fs.c's fatfs_statvfs()). A small value here (e.g.
	 * 512, meaning 1 sector/cluster) would force f_write() to clip every
	 * write to a single sector at the cluster boundary, regardless of our
	 * own SD_WRITE_BUFFER_SIZE -- the suspected cause of the single-CMD24
	 * pattern seen on the logic analyzer. */
	struct fs_statvfs vfs_stat;
	ret = fs_statvfs(SD_MNT_POINT, &vfs_stat);
	if (ret == 0) {
		LOG_INF("SD volume: cluster size (f_frsize)=%lu bytes, sector size (f_bsize)=%lu bytes",
			(unsigned long)vfs_stat.f_frsize, (unsigned long)vfs_stat.f_bsize);
	} else {
		LOG_ERR("fs_statvfs failed: %d", ret);
	}

	sd_init_success = true;

	/* Diagnostic: confirm the mount actually worked and see what's
	 * already on the card. */
	sd_card_list_files(NULL);

	ret = sd_card_get_next_session_file(session_file_name, sizeof(session_file_name));
	if (ret != 0) {
		LOG_ERR("Failed to get next session file name when initializing the SD card");
		return ret;
	}

	return 0;
}
