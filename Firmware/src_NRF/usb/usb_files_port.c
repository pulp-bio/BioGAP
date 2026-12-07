/*
 * ----------------------------------------------------------------------
 *
 * File: usb_files_port.c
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

/* CDC-ACM port for the file commands, with the SLIP decoder (RFC 1055). Not
 * built when the USB stream owns the port (CONFIG_BIOGAP_USB_STREAM). */

#include "usb/usb_files.h"

#include <zephyr/device.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>

#define SLIP_END 0xC0
#define SLIP_ESC 0xDB
#define SLIP_ESC_END 0xDC
#define SLIP_ESC_ESC 0xDD

#define WRITE_POLL_MS 50
#define WRITE_TIMEOUT_MS 5000

static const struct device *const cdc_dev = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

/* Bytes of the running usb_files_port_write() that the CDC driver has not
 * taken yet */
static const uint8_t *volatile tx_ptr;
static volatile size_t tx_left;
static K_SEM_DEFINE(tx_done, 0, 1);

static struct {
  uint8_t frame[USB_FILES_REQUEST_MAX];
  size_t len;
  bool esc;
  bool bad;
} slip;

static void slip_feed(uint8_t c) {
  if (c == SLIP_END) {
    if (slip.len > 0 && !slip.esc && !slip.bad) {
      usb_files_request(slip.frame, slip.len);
    }
    slip.len = 0;
    slip.esc = false;
    slip.bad = false;
    return;
  }
  if (slip.esc) {
    slip.esc = false;
    if (c == SLIP_ESC_END) {
      c = SLIP_END;
    } else if (c == SLIP_ESC_ESC) {
      c = SLIP_ESC;
    } else {
      slip.bad = true;
    }
  } else if (c == SLIP_ESC) {
    slip.esc = true;
    return;
  }
  if (slip.len < sizeof(slip.frame)) {
    slip.frame[slip.len++] = c;
  } else {
    slip.bad = true;
  }
}

/* Runs on the USB workqueue */
static void cdc_irq_cb(const struct device *dev, void *user_data) {
  ARG_UNUSED(user_data);

  if (uart_irq_rx_ready(dev)) {
    uint8_t buf[64];
    int n;

    while ((n = uart_fifo_read(dev, buf, sizeof(buf))) > 0) {
      for (int i = 0; i < n; i++) {
        slip_feed(buf[i]);
      }
    }
  }

  /* Ready = the previous transfer has completed. Only then: the driver frees
   * its buffer when a transfer starts, so a fill during one would overwrite
   * bytes that are still being sent. */
  if (tx_left > 0 && uart_irq_tx_ready(dev)) {
    int n = uart_fifo_fill(dev, tx_ptr, (int)tx_left);

    tx_ptr += n;
    tx_left -= n;
    if (tx_left == 0) {
      k_sem_give(&tx_done);
    }
  }
}

bool usb_files_port_is_open(void) {
  uint32_t dtr = 0;

  /* The driver clears DTR on USB reset and disconnect */
  return uart_line_ctrl_get(cdc_dev, UART_LINE_CTRL_DTR, &dtr) == 0 && dtr != 0;
}

bool usb_files_port_write(const uint8_t *data, size_t len) {
  k_sem_reset(&tx_done);
  tx_ptr = data;
  tx_left = len;

  for (int waited = 0; waited < WRITE_TIMEOUT_MS && usb_files_port_is_open(); waited += WRITE_POLL_MS) {
    /* Runs the callback now if no transfer is in flight; otherwise the
     * transfer's completion does. */
    uart_irq_tx_enable(cdc_dev);
    if (k_sem_take(&tx_done, K_MSEC(WRITE_POLL_MS)) == 0) {
      return true;
    }
  }
  tx_left = 0;
  return false;
}

void usb_files_port_init(void) {
  uart_irq_callback_set(cdc_dev, cdc_irq_cb);
  uart_irq_rx_enable(cdc_dev);
}
