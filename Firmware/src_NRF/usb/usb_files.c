/*
 * ----------------------------------------------------------------------
 *
 * File: usb_files.c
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

/* SD card file commands for a USB host (see usb_files.h).
 *
 * usb_files_request()  checks and queues requests (port's context)
 * reader thread        runs them in order, the only one here that uses FatFs
 * sender thread        builds the reply frames and writes them to the port
 *
 * Two threads and two blocks, so that the card is read while the previous
 * block is encoded and sent. Every step waits only for the next one, and
 * usb_files_port_write() gives up when the host is gone, so nothing hangs.
 * The card's lock is never held while waiting for USB. */

#include "usb/usb_files.h"

#include <ff.h>
#include <string.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/sdhc.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sd/sd_spec.h>
#include <zephyr/storage/disk_access.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/crc.h>

#include "core/common.h"
#include "core/medium.h"
#include "sd_card/sd_card_functions.h"

LOG_MODULE_REGISTER(usb_files, LOG_LEVEL_INF);

/*==============================================================================
 * Protocol
 *============================================================================*/

#define REPLY_ID 0x3D
#define PROTOCOL_VERSION 1

#define REQUEST_HEADER 5 /* id, version, u16 seq, op */
#define REPLY_HEADER 7   /* id, version, u16 seq, op, status, flags */
#define CRC_SIZE 4
#define FLAG_LAST BIT(0)

#define MAX_READ 65536
#define MAX_DATA 2048

enum op {
  OP_HELLO = 1,
  OP_CARD_INFO = 2,
  OP_LIST = 3,
  OP_STAT = 4,
  OP_READ = 5,
  OP_DELETE = 6,
  OP_ABORT = 7,
};

enum status {
  ST_OK = 0,
  ST_BUSY = 1,
  ST_NO_CARD = 2,
  ST_NO_FILESYSTEM = 3,
  ST_NOT_FOUND = 4,
  ST_SIZE_CHANGED = 5,
  ST_NOT_ALLOWED = 6,
  ST_IO_ERROR = 7,
  ST_BAD_REQUEST = 8,
  ST_UNSUPPORTED = 9,
  ST_ABORTED = 10,
  ST_HOST_GONE = 255, /* internal: no reply */
};

#define CAP_LIST_READ BIT(0)
#define CAP_DELETE BIT(1)

/*==============================================================================
 * Threads and buffers
 *============================================================================*/

/* Below recording (5) and BLE (4-7). The sender is the lowest: it uses the
 * time in which the reader waits for the card. */
#define READER_PRIORITY 10
#define SENDER_PRIORITY 11
#define READER_STACK_SIZE 4096
#define SENDER_STACK_SIZE 1024

#define BLOCK_SIZE 8192 /* same as the recording's SD writes */
#define BLOCK_COUNT 2
#define TX_BUF_SIZE CONFIG_USB_CDC_ACM_RINGBUF_SIZE

/* Directory entries looked at before a starting recording may take the card */
#define LIST_STEP 32

#define SD_VOLUME "SD:"
#define SD_VOLUME_ROOT SD_VOLUME "/"
#define NAME_MAX_LEN (USB_FILES_REQUEST_MAX - REQUEST_HEADER - CRC_SIZE)

struct request {
  uint16_t len; /* without the CRC */
  uint8_t frame[USB_FILES_REQUEST_MAX];
};

struct reply {
  uint32_t request_no; /* counts requests, see failed_request */
  uint16_t seq;
  uint8_t op;
  uint8_t status;
  bool last;
  uint16_t len;    /* bytes in block or data */
  uint8_t *block;  /* released after sending; NULL: data[] is used */
  uint64_t offset; /* READ data: file offset of the block */
  uint8_t data[24];
};

/* The host has at most 2 requests and an ABORT open */
K_MSGQ_DEFINE(request_q, sizeof(struct request), 4, 4);
K_MSGQ_DEFINE(reply_q, sizeof(struct reply), 4, 8);

/* Used in turn by the reader, released in the same order by the sender */
static uint8_t blocks[BLOCK_COUNT][BLOCK_SIZE] __aligned(4);
static uint8_t next_block;
static K_SEM_DEFINE(blocks_free, BLOCK_COUNT, BLOCK_COUNT);

/* ABORTs received but not answered yet: until then every request ends with
 * ABORTED */
static atomic_t aborts = ATOMIC_INIT(0);

/* request_no of the last request whose reply the host did not take */
static atomic_t failed_request = ATOMIC_INIT(0);

/*==============================================================================
 * Sender: reply frames to the port
 *============================================================================*/

static uint8_t tx_buf[TX_BUF_SIZE];
static size_t tx_len;
static uint32_t tx_crc;
static bool tx_ok;

static void tx_flush(void) {
  if (tx_len > 0 && tx_ok) {
    tx_ok = usb_files_port_write(tx_buf, tx_len);
  }
  tx_len = 0;
}

static void tx_byte(uint8_t c) {
  if (tx_len == sizeof(tx_buf)) {
    tx_flush();
  }
  tx_buf[tx_len++] = c;
}

static void slip_put(const uint8_t *p, size_t n) {
  while (n-- > 0) {
    uint8_t c = *p++;

    if (c == 0xC0 || c == 0xDB) {
      tx_byte(0xDB);
      c = (c == 0xC0) ? 0xDC : 0xDD;
    }
    tx_byte(c);
  }
}

static void frame_put(const uint8_t *p, size_t n) {
  tx_crc = crc32_ieee_update(tx_crc, p, n);
  slip_put(p, n);
}

static void frame_begin(const struct reply *r) {
  uint8_t header[REPLY_HEADER] = {REPLY_ID, PROTOCOL_VERSION};

  sys_put_le16(r->seq, &header[2]);
  header[4] = r->op;
  header[5] = r->status;
  header[6] = r->last ? FLAG_LAST : 0;

  tx_byte(0xC0);
  tx_crc = 0;
  frame_put(header, sizeof(header));
}

static void frame_end(void) {
  uint8_t crc[CRC_SIZE];

  sys_put_le32(tx_crc, crc);
  slip_put(crc, sizeof(crc));
  tx_byte(0xC0);
}

static void sender_thread(void *arg1, void *arg2, void *arg3) {
  static struct reply r;
  uint32_t read_crc = 0; /* over the file bytes of request read_no */
  uint32_t read_no = 0;

  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  while (1) {
    k_msgq_get(&reply_q, &r, K_FOREVER);
    tx_ok = (r.request_no != (uint32_t)atomic_get(&failed_request));

    if (r.request_no != read_no) {
      read_no = r.request_no;
      read_crc = 0;
    }
    if (r.op == OP_READ && !r.last) {
      for (size_t pos = 0; pos < r.len && tx_ok; pos += MAX_DATA) {
        size_t n = MIN(r.len - pos, MAX_DATA);
        uint8_t offset[8];

        sys_put_le64(r.offset + pos, offset);
        frame_begin(&r);
        frame_put(offset, sizeof(offset));
        frame_put(&r.block[pos], n);
        frame_end();
        read_crc = crc32_ieee_update(read_crc, &r.block[pos], n);
      }
    } else {
      if (r.op == OP_READ && r.status == ST_OK) {
        sys_put_le32(read_crc, &r.data[16]);
      }
      frame_begin(&r);
      frame_put(r.block ? r.block : r.data, r.len);
      frame_end();
    }
    if (r.block) {
      k_sem_give(&blocks_free);
    }
    if (k_msgq_num_used_get(&reply_q) == 0) {
      tx_flush();
    }
    if (!tx_ok) {
      tx_len = 0;
      atomic_set(&failed_request, r.request_no);
    }
  }
}

/*==============================================================================
 * Reader: the requests
 *============================================================================*/

static uint8_t *block_get(void) {
  k_sem_take(&blocks_free, K_FOREVER);
  return blocks[next_block];
}

static void queue_reply(const struct reply *r) {
  if (r->block) {
    next_block = (next_block + 1) % BLOCK_COUNT;
  }
  k_msgq_put(&reply_q, r, K_FOREVER);
}

static uint8_t status_from_fatfs(FRESULT res) {
  switch (res) {
  case FR_OK:
    return ST_OK;
  case FR_NO_FILE:
  case FR_NO_PATH:
  case FR_INVALID_NAME:
    return ST_NOT_FOUND;
  case FR_DENIED:
  case FR_WRITE_PROTECTED:
    return ST_NOT_ALLOWED;
  default:
    LOG_ERR("FatFs error %d", res);
    return ST_IO_ERROR;
  }
}

/* Take the card for one step (one block, some directory entries), mounting it
 * on first use. A recording that starts waits for the running step; the next
 * one ends with BUSY. Only with ST_OK the caller owns the card and has to call
 * sd_fs_unlock(). */
static uint8_t card_lock(const struct reply *r) {
  uint8_t status = ST_OK;

  if (!usb_files_port_is_open() || r->request_no == (uint32_t)atomic_get(&failed_request)) {
    return ST_HOST_GONE;
  }
  if (atomic_get(&aborts) > 0) {
    return ST_ABORTED;
  }

  sd_fs_lock();
  if (!medium_streams_idle()) {
    status = ST_BUSY;
  } else {
    int ret = medium_sd_mount_no_format();

    if (ret != 0) {
      if (ret == -EACCES || disk_access_status("SD") != DISK_STATUS_OK) {
        status = ST_NO_CARD;
      } else {
        status = (ret == -ENODEV) ? ST_NO_FILESYSTEM : ST_IO_ERROR;
      }
    }
  }
  if (status != ST_OK) {
    sd_fs_unlock();
  }
  return status;
}

/* After a failed card read: a workaround for Zephyr's SPI SD host (sdhc_spi,
 * NCS v2.6). It sends no CMD12 when a read command itself fails, and on the
 * bench one bad data CRC was followed by minutes of failed reads, until a reset.
 * CMD12 ends a read the card may still be in; CMD13 checks the card is ready
 * again (no error bits, the check Zephyr's sdmmc_read_status() makes). Call
 * with the card locked. */
static void card_recover(void) {
  const struct device *sdhc = DEVICE_DT_GET(DT_NODELABEL(sdhc0));

  for (int attempt = 0; attempt < 3; attempt++) {
    struct sdhc_command stop = {
      .opcode = SD_STOP_TRANSMISSION,
      .response_type = SD_RSP_TYPE_R1b | SD_SPI_RSP_TYPE_R1b,
      .timeout_ms = 1000,
    };
    struct sdhc_command status = {
      .opcode = SD_SEND_STATUS,
      .response_type = SD_RSP_TYPE_R1 | SD_SPI_RSP_TYPE_R2,
      .timeout_ms = CONFIG_SD_CMD_TIMEOUT,
    };

    (void)sdhc_request(sdhc, &stop, NULL);
    for (int ms = 0; ms < 200 && sdhc_card_busy(sdhc) == 1; ms++) {
      k_msleep(1);
    }
    if (sdhc_request(sdhc, &status, NULL) == 0 && status.response[0] == 0) {
      return;
    }
  }
  LOG_ERR("Card not ready after a read error");
}

/* Name field (u8 length, bytes) -> path in the root folder */
static bool parse_name(const uint8_t *d, size_t len, char *path) {
  size_t n = (len > 0) ? d[0] : 0;

  if (n == 0 || len < 1 + n) {
    return false;
  }
  for (size_t i = 1; i <= n; i++) {
    /* FatFs ends a path at a control character */
    if (d[i] < 0x20 || d[i] == '/' || d[i] == '\\' || d[i] == ':') {
      return false;
    }
  }
  path = stpcpy(path, SD_VOLUME_ROOT);
  memcpy(path, &d[1], n);
  path[n] = '\0';
  return true;
}

/* session_<1-6 digits>.bin, as sd_card_get_next_session_file() writes them */
static bool is_session_file(const char *name) {
  const size_t base_len = strlen(SD_BASE_FILE_NAME);
  int digits = 0;

  if (strncmp(name, SD_BASE_FILE_NAME, base_len) != 0) {
    return false;
  }
  name += base_len;
  while (*name >= '0' && *name <= '9') {
    name++;
    digits++;
  }
  return digits >= 1 && digits <= 6 && strcmp(name, SD_FILE_EXT) == 0;
}

/* Large FatFs objects and names: only the reader thread uses them */
static char path[sizeof(SD_VOLUME_ROOT) + NAME_MAX_LEN];
static FILINFO info;

/* The file of the last READ stays open: a copy reads it in many requests, and
 * opening and seeking would get slower with the position in the file. */
static FIL file;
static char file_path[sizeof(path)];

static uint8_t stat_path(void) {
  uint8_t status = status_from_fatfs(f_stat(path, &info));

  return (status == ST_OK && (info.fattrib & AM_DIR)) ? ST_NOT_FOUND : status;
}

static uint8_t op_hello(struct reply *r) {
  r->data[0] = PROTOCOL_VERSION; /* lowest and highest supported */
  r->data[1] = PROTOCOL_VERSION;
  sys_put_le16(CAP_LIST_READ | CAP_DELETE, &r->data[2]);
  r->data[4] = FIRMWARE_VERSION;
  r->data[5] = FIRMWARE_REVISION;
  r->data[6] = medium_streams_idle() ? 0 : 1;
  sys_put_le32(MAX_READ, &r->data[8]);
  sys_put_le16(MAX_DATA, &r->data[12]);
  hwinfo_get_device_id(&r->data[14], 8);
  r->len = 22;
  return ST_OK;
}

static uint8_t op_card_info(const uint8_t *d, size_t len, struct reply *r) {
  static DIR root;
  DWORD free_clusters = 0;

  if (len < 1) {
    return ST_BAD_REQUEST;
  }
  bool want_free = d[0] & BIT(0);

  r->block = block_get();
  uint8_t status = card_lock(r);
  if (status != ST_OK) {
    return status;
  }
  /* FatFs answers from memory: read a sector to see if the card is still there */
  int ret = disk_access_read("SD", r->block, 0, 1);
  k_sem_give(&blocks_free);
  r->block = NULL;
  if (ret != 0) {
    sd_fs_unlock();
    return ST_NO_CARD;
  }
  status = status_from_fatfs(f_opendir(&root, SD_VOLUME_ROOT));
  FATFS *fs = root.obj.fs;
  if (status == ST_OK && want_free) {
    status = status_from_fatfs(f_getfree(SD_VOLUME, &free_clusters, &fs));
  }
  if (status == ST_OK) {
    uint32_t cluster = (uint32_t)fs->csize * FF_MIN_SS;

    r->data[0] = fs->fs_type; /* FS_FAT12.. FS_EXFAT are the protocol's 1..4 */
    r->data[1] = want_free ? BIT(0) : 0;
    sys_put_le32(cluster, &r->data[4]);
    sys_put_le64((uint64_t)(fs->n_fatent - 2) * cluster, &r->data[8]);
    sys_put_le64((uint64_t)free_clusters * cluster, &r->data[16]);
    r->len = 24;
  }
  sd_fs_unlock();
  return status;
}

static uint8_t op_list(const uint8_t *d, size_t len, struct reply *r) {
  static DIR dir;
  uint32_t index = 0; /* of the file in info */
  bool pending = false; /* the file in info is not in a reply yet */
  bool end = false;

  if (len < 4) {
    return ST_BAD_REQUEST;
  }
  uint32_t start = sys_get_le32(d);

  uint8_t status = card_lock(r);
  if (status != ST_OK) {
    return status;
  }
  status = status_from_fatfs(f_opendir(&dir, SD_VOLUME_ROOT));
  sd_fs_unlock();

  while (status == ST_OK) {
    uint16_t count = 0;
    bool full = false;

    r->block = block_get();
    r->len = 6;
    sys_put_le32(pending ? index : MAX(index, start), r->block);

    while (!full && !end) {
      status = card_lock(r);
      if (status != ST_OK) {
        return status;
      }
      for (int i = 0; i < LIST_STEP && !full && !end && status == ST_OK; i++) {
        if (!pending) {
          status = status_from_fatfs(f_readdir(&dir, &info));
          if (status != ST_OK) {
            break;
          }
          if (info.fname[0] == '\0') {
            end = true;
            break;
          }
          if (info.fattrib & AM_DIR) {
            continue;
          }
          if (index < start) {
            index++;
            continue;
          }
          pending = true;
        }

        size_t name_len = strlen(info.fname);
        if (r->len + 10 + name_len > MAX_DATA) {
          full = true;
          break;
        }
        uint8_t *p = &r->block[r->len];
        sys_put_le64(info.fsize, p);
        p[8] = info.fattrib;
        p[9] = (uint8_t)name_len;
        memcpy(&p[10], info.fname, name_len);
        r->len += 10 + name_len;
        count++;
        index++;
        pending = false;
      }
      sd_fs_unlock();
      if (status != ST_OK) {
        return status;
      }
    }

    sys_put_le16(count, &r->block[4]);
    if (end) {
      return ST_OK; /* the last reply */
    }
    queue_reply(r);
    r->block = NULL;
  }
  return status;
}

static uint8_t op_stat(const uint8_t *d, size_t len, struct reply *r) {
  if (!parse_name(d, len, path)) {
    return ST_BAD_REQUEST;
  }
  uint8_t status = card_lock(r);
  if (status != ST_OK) {
    return status;
  }
  status = stat_path();
  sd_fs_unlock();

  sys_put_le64(info.fsize, &r->data[0]);
  r->data[8] = info.fattrib;
  r->len = 9;
  return status;
}

static uint8_t op_read(const uint8_t *d, size_t len, struct reply *r) {
  if (len < 12 || !parse_name(&d[12], len - 12, path)) {
    return ST_BAD_REQUEST;
  }
  uint64_t offset = sys_get_le64(&d[0]);
  uint32_t left = sys_get_le32(&d[8]);
  if (left < 1 || left > MAX_READ) {
    return ST_BAD_REQUEST;
  }

  uint8_t status = card_lock(r);
  if (status != ST_OK) {
    return status;
  }
  if (strcmp(path, file_path) != 0) {
    file_path[0] = '\0';
    status = status_from_fatfs(f_open(&file, path, FA_READ));
    if (status == ST_OK) {
      strcpy(file_path, path);
    }
  }
  uint64_t size = (status == ST_OK) ? f_size(&file) : 0;
  if (status == ST_OK && offset < size && f_tell(&file) != offset) {
    status = status_from_fatfs(f_lseek(&file, offset));
  }
  sd_fs_unlock();

  while (status == ST_OK && left > 0 && offset < size) {
    UINT n = 0;

    r->block = block_get();
    status = card_lock(r);
    if (status != ST_OK) {
      break;
    }
    /* Up to the next block boundary of the file, so that FatFs reads whole
     * sectors directly into the block */
    status = status_from_fatfs(f_read(&file, r->block, MIN(left, BLOCK_SIZE - (uint32_t)(offset % BLOCK_SIZE)), &n));
    if (status == ST_IO_ERROR) {
      card_recover();
    }
    sd_fs_unlock();
    if (status == ST_OK && n == 0) {
      status = ST_IO_ERROR;
    }
    if (status != ST_OK) {
      break;
    }
    r->offset = offset;
    r->len = n;
    queue_reply(r);
    r->block = NULL;
    offset += n;
    left -= n;
  }

  if (status != ST_OK) {
    file_path[0] = '\0';
    return status;
  }
  sys_put_le64(offset, &r->data[0]);
  sys_put_le64(size, &r->data[8]);
  r->len = 20; /* the sender adds the CRC of the data */
  return ST_OK;
}

static uint8_t op_delete(const uint8_t *d, size_t len, struct reply *r) {
  if (len < 8 || !parse_name(&d[8], len - 8, path)) {
    return ST_BAD_REQUEST;
  }
  if (!is_session_file(path + strlen(SD_VOLUME_ROOT))) {
    return ST_NOT_ALLOWED;
  }
  uint8_t status = card_lock(r);
  if (status != ST_OK) {
    return status;
  }
  status = stat_path();
  if (status == ST_OK && info.fsize != sys_get_le64(d)) {
    status = ST_SIZE_CHANGED;
  }
  if (status == ST_OK) {
    file_path[0] = '\0'; /* it may be this one */
    status = status_from_fatfs(f_unlink(path));
    LOG_INF("Delete %s: status %u", path, status);
  }
  sd_fs_unlock();
  return status;
}

static bool is_abort(const uint8_t *frame) {
  return frame[1] == PROTOCOL_VERSION && frame[4] == OP_ABORT;
}

static void reader_thread(void *arg1, void *arg2, void *arg3) {
  static struct request req;
  static struct reply r;
  uint32_t request_no = 0;

  ARG_UNUSED(arg1);
  ARG_UNUSED(arg2);
  ARG_UNUSED(arg3);

  while (1) {
    k_msgq_get(&request_q, &req, K_FOREVER);

    const uint8_t *d = &req.frame[REQUEST_HEADER];
    size_t len = req.len - REQUEST_HEADER;
    uint8_t status;

    memset(&r, 0, sizeof(r));
    r.request_no = ++request_no;
    r.seq = sys_get_le16(&req.frame[2]);
    r.op = req.frame[4];

    if (is_abort(req.frame)) {
      atomic_dec(&aborts);
      status = ST_OK;
    } else if (atomic_get(&aborts) > 0) {
      status = ST_ABORTED;
    } else if (req.frame[1] != PROTOCOL_VERSION) {
      status = ST_UNSUPPORTED;
    } else {
      switch (r.op) {
      case OP_HELLO:
        status = op_hello(&r);
        break;
      case OP_CARD_INFO:
        status = op_card_info(d, len, &r);
        break;
      case OP_LIST:
        status = op_list(d, len, &r);
        break;
      case OP_STAT:
        status = op_stat(d, len, &r);
        break;
      case OP_READ:
        status = op_read(d, len, &r);
        break;
      case OP_DELETE:
        status = op_delete(d, len, &r);
        break;
      default:
        status = ST_UNSUPPORTED;
        break;
      }
    }

    if (status != ST_OK) {
      if (r.block) {
        k_sem_give(&blocks_free);
        r.block = NULL;
      }
      r.len = 0;
    }
    if (status != ST_HOST_GONE && usb_files_port_is_open()) {
      r.status = status;
      r.last = true;
      queue_reply(&r);
    } else if (r.block) {
      k_sem_give(&blocks_free);
    }
  }
}

K_THREAD_DEFINE(usb_files_reader_tid, READER_STACK_SIZE, reader_thread, NULL, NULL, NULL, READER_PRIORITY, 0, 0);
K_THREAD_DEFINE(usb_files_sender_tid, SENDER_STACK_SIZE, sender_thread, NULL, NULL, NULL, SENDER_PRIORITY, 0, 0);

void usb_files_request(const uint8_t *frame, size_t len) {
  static struct request req; /* one caller: the port */

  if (len < REQUEST_HEADER + CRC_SIZE || len > USB_FILES_REQUEST_MAX || frame[0] != USB_FILES_REQUEST ||
      crc32_ieee(frame, len - CRC_SIZE) != sys_get_le32(&frame[len - CRC_SIZE])) {
    return;
  }
  req.len = len - CRC_SIZE;
  memcpy(req.frame, frame, req.len);

  /* Before queueing: the running request has to see it at once */
  if (is_abort(frame)) {
    atomic_inc(&aborts);
  }
  if (k_msgq_put(&request_q, &req, K_NO_WAIT) != 0) {
    LOG_WRN("Request queue full, op %u dropped", frame[4]);
    if (is_abort(frame)) {
      atomic_dec(&aborts);
    }
  }
}
