/*
 * ----------------------------------------------------------------------
 *
 * File: wulpus_appl.c
 *
 * Copyright (C) 2026, ETH Zurich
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
 * @file wulpus_appl.c
 * @brief WULPUS ultrasound sensor interface – nRF5340 / Zephyr port
 *
 * This module is a direct port of the nRF52 WULPUS_PROBE_3 firmware to
 * Zephyr on the nRF5340. It preserves the full BLE / SPI packet protocol
 * so the existing WULPUS receiver dongle works without modification.
 *
 * Protocol summary:
 *   - MSP430 signals a new US frame by asserting HOST_DATA_RDY (rising edge).
 *   - nRF5340 reads the frame (4 × 201 bytes) in one 804-byte SPI transfer
 *     over SPI_B.
 *   - The received frame (4 × 201 bytes) is forwarded via BLE NUS as four
 *     211-byte notifications, each = 7-byte header/counter/timestamp prefix
 *     + one 201-byte SPI chunk + 3 reserved bytes (see WULPUS_META_* and the
 *     BLE forwarding thread).
 *   - Ring buffer holds up to WULPUS_MAX_FRAMES complete US frames.
 *   - The MSP430 configuration (TX buffer) goes out in the first 201 bytes;
 *     the rest of the transfer clocks out the SPIM over-read byte (0xFF).
 *
 * SPI_B pin assignment on BioGAP:
 *   SCK  = P1.07   MOSI = P0.30   MISO = P0.29   CS = P1.08
 *
 * Control GPIOs:
 *   HOST_DATA_RDY = P1.13  input,  rising-edge from MSP430
 *   HOST_LINK_RDY = P0.27  output, driven HIGH after MSP430 config received
 */

#include "sensors/wulpus/wulpus_appl.h"
#include "wifi_sd_shield/wifi_sd_shield_appl.h"
#include "ble/ble_appl.h"
#include "bsp/pwr_bsp.h"
#include "core/command_dispatcher.h"
#include "sd_card/sd_card_appl.h"
#include "core/ble_preview.h"

#include <nrfx_spim.h>
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
#include <nrfx_gpiote.h>
#include <helpers/nrfx_gppi.h>
#endif
#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

LOG_MODULE_REGISTER(wulpus, LOG_LEVEL_INF);

/*==============================================================================
 * Protocol constants – must stay in sync with old nRF52 firmware
 *============================================================================*/

/** @brief Bytes per frame chunk: one ring-buffer slot and one BLE packet's payload */
#define WULPUS_BYTES_PER_XFER   201

/** @brief BLE packet headers for the four transfer chunks of one US frame */
#define WULPUS_BLE_HDR_XFER_0   0x10
#define WULPUS_BLE_HDR_XFER_1   0x11
#define WULPUS_BLE_HDR_XFER_2   0x12
#define WULPUS_BLE_HDR_XFER_3   0x13

/** @brief First byte of a restart package: ends the MSP430's acquisition loop */
#define WULPUS_START_BYTE_RESTART 251

/** @brief Chunks (ring-buffer slots, BLE packets) per US frame */
#define WULPUS_NUMBER_OF_XFERS  4

/** @brief Maximum number of buffered US frames */
#define WULPUS_MAX_FRAMES       35

/** @brief Settle time after enabling the WULPUS rails (VA0/VD0/VD2) before
 *  talking to the MSP430: rail ramp + MSP430 boot. */
#define WULPUS_POWERUP_DELAY_MS 300

/*==============================================================================
 * NRFX SPIM1 configuration
 *============================================================================*/

/**
 * @brief NRFX SPIM instance index (SPI_B of the BioGAP mainboard).
 *
 * nRF5340 serial-peripheral (serial-box) sharing:
 *   SERIAL0 (IRQ 8): SPIM0/TWIM0/UARTE0  – TWIM0 used by I2C_A (PMIC/LED/IMU)
 *   SERIAL1 (IRQ 9): SPIM1/TWIM1/UARTE1  – TWIM1 used by I2C_B (PPG shield)
 *   SERIAL2 (IRQ10): SPIM2/TWIM2/UARTE2  – SPIM2 = SPI_B (this driver)
 *   SERIAL3 (IRQ11): SPIM3/TWIM3/UARTE3  – kept free so UART3 remains
 *                                          available for the GAP9 UART
 *   SPIM4   (IRQ12): dedicated high-speed – SPIM4 = SPI_A (ADS1298)
 *
 * Pins must match the spi_b_default pinctrl in the board DTS
 * (nrf5340_senseiv1_cpuapp.dts).
 */
#define WULPUS_SPIM_INST_IDX    2

/** @brief SPI interrupt priority (same as ADS1298 driver) */
#define WULPUS_SPI_INT_PRIO     2

/*
 * Absolute GPIO pin numbers for nrfx:  P0.x = x,  P1.x = 32 + x
 */
#define WULPUS_PIN_SCK   NRF_GPIO_PIN_MAP(1, 7)   /* SPI_B_CLK  = P1.07 */
#define WULPUS_PIN_MOSI  NRF_GPIO_PIN_MAP(0, 30)  /* SPI_B_MOSI = P0.30 */
#define WULPUS_PIN_MISO  NRF_GPIO_PIN_MAP(0, 29)  /* SPI_B_MISO = P0.29 */
#define WULPUS_PIN_CS    NRF_GPIO_PIN_MAP(1, 8)   /* SPI_B_CS   = P1.08 */

/*==============================================================================
 * Device tree node references (GPIOs defined in the project overlay)
 *============================================================================*/

#define WULPUS_DATA_RDY_NODE  DT_NODELABEL(wulpus_host_data_rdy)
#define WULPUS_LINK_RDY_NODE  DT_NODELABEL(wulpus_host_link_rdy)

/*==============================================================================
 * Buffer type (identical layout to old ArrayList_type)
 *============================================================================*/

typedef struct {
    uint8_t buffer[WULPUS_BYTES_PER_XFER];
} wulpus_xfer_buf_t;

/* A frame is read into its 4 consecutive slots in one transfer. */
BUILD_ASSERT(sizeof(wulpus_xfer_buf_t) == WULPUS_BYTES_PER_XFER);

/** @brief Bytes per US frame: the MSP430 sends it as one DMA of this size */
#define WULPUS_FRAME_BYTES (WULPUS_NUMBER_OF_XFERS * WULPUS_BYTES_PER_XFER)

/*==============================================================================
 * Ring buffer
 *
 * Laid out as a flat array of (WULPUS_NUMBER_OF_XFERS * WULPUS_MAX_FRAMES)
 * contiguous slots.  Frame N occupies slots [N*4 .. N*4+3].
 *
 * Each slot's 201 SPI bytes are copied into one BLE packet at offset
 * WULPUS_SPI_OFF (byte 7), behind the header/counter/timestamp prefix.
 *============================================================================*/
static wulpus_xfer_buf_t m_rx_buf[WULPUS_NUMBER_OF_XFERS * WULPUS_MAX_FRAMES];

/** @brief Per-frame acquisition timestamp (µs), captured when the frame's read
 *  starts, so the ring-buffer queueing delay does not skew it. */
static uint32_t m_frame_ts[WULPUS_MAX_FRAMES];

/** @brief SPI TX buffer – holds the MSP430 configuration, sent at the start of each frame transfer */
static uint8_t m_tx_buf[WULPUS_BYTES_PER_XFER];

/*==============================================================================
 * Ring buffer indices
 *   buffer_counter  – next write slot  (written only by the SPI thread, or the
 *                     SPIM interrupt with CONFIG_WULPUS_HW_TRIGGERED_READ)
 *   current_buffer  – next read slot   (written only by the BLE/ESP thread)
 *
 * A new config/restart must not move these from the command thread: it can
 * preempt either thread mid-frame. It bumps ring_gen instead; the read side
 * tags each frame with the generation current when its read starts, and the
 * reader drops frames of an older generation.
 *============================================================================*/
static volatile int buffer_counter = 0;
static volatile int current_buffer = 0;
static volatile uint32_t ring_gen = 0;
/* Generation started by a config package (0xFA); 0 after a restart package
 * (0xFB). Frames read after a restart are MSP430 handshakes, not data. */
static volatile uint32_t data_gen = 0;
static uint32_t m_frame_gen[WULPUS_MAX_FRAMES];

/*
 * Per-frame BLE packet counter, written into each frame's padding tail
 * (mirrors the EEG/EMG packet counter). Reset by the reader at the first
 * frame of a new generation, so each streaming session starts from 0 like
 * the ExG counter.
 */
static uint16_t wulpus_frame_counter = 0;

/** Reader side (BLE/ESP thread): drop the frame at current_buffer if it was
 *  read before the latest config/restart or after a restart package; reset
 *  the frame counter at the first frame of a new generation. Returns true if
 *  the frame is to be sent. */
static bool wulpus_reader_take_frame(void)
{
    static uint32_t sent_gen;
    uint32_t gen = m_frame_gen[current_buffer];

    if (gen != ring_gen || gen != data_gen) {
        current_buffer = (current_buffer + 1) % WULPUS_MAX_FRAMES;
        return false;
    }
    if (gen != sent_gen) {
        sent_gen = gen;
        wulpus_frame_counter = 0;
    }
    return true;
}

/*==============================================================================
 * State flags
 *============================================================================*/
static volatile bool msp_conf_received = false;
static volatile bool wulpus_active     = false;
/** Set while a frame is being read. */
static volatile bool spi_frame_in_progress = false;
/** Host streaming session open: set by START, cleared by STOP. */
static volatile bool wulpus_session_open = false;

/*
 * Write position for BLE-fragmented MSP430 config assembly.
 * The WULPUS PRO dongle sends a 105-byte config split as two BLE NUS
 * notifications (64 + 41 bytes) because its nRF52 NUS MTU is 64 bytes.
 * A new config always starts with byte 0xFA (250) or 0xFB (251).
 * Continuation fragments start at other byte values and are appended while
 * a package is incomplete.
 */
static uint16_t m_tx_write_pos = 0;

/*==============================================================================
 * NRFX SPIM instance
 *============================================================================*/
static nrfx_spim_t wulpus_spim = NRFX_SPIM_INSTANCE(WULPUS_SPIM_INST_IDX);

/*==============================================================================
 * Synchronization
 *============================================================================*/

#if !defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
/** @brief Given by SPIM event handler when a transfer completes */
K_SEM_DEFINE(wulpus_spim_done, 0, 1);

/** @brief Given by GPIO ISR when HOST_DATA_RDY rises */
K_SEM_DEFINE(wulpus_data_rdy_sem, 0, 1);
#endif

/** @brief Given by the read side when a frame is ready to forward over BLE */
K_SEM_DEFINE(wulpus_ble_ready_sem, 0, WULPUS_MAX_FRAMES);

/*==============================================================================
 * GPIO
 *============================================================================*/
static const struct gpio_dt_spec host_data_rdy =
    GPIO_DT_SPEC_GET(WULPUS_DATA_RDY_NODE, gpios);

static const struct gpio_dt_spec host_link_rdy =
    GPIO_DT_SPEC_GET(WULPUS_LINK_RDY_NODE, gpios);

static struct gpio_callback data_rdy_cb_data;

#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
/*==============================================================================
 * Hardware-triggered frame read
 *
 * DPPI channel "start": HOST_DATA_RDY rising (GPIOTE IN event, the channel
 * the GPIO driver allocated for the edge interrupt) -> CS low (GPIOTE task)
 * and SPIM START. DPPI channel "end": SPIM END -> CS high. The SPIM stays
 * enabled and armed with the next ring-buffer slot, so the read starts at the
 * edge without waiting for software. The END interrupt only moves the RX
 * pointer on (double-buffered, latched at START): if it runs late, a frame
 * may be overwritten, but every read still runs to its end and releases the
 * MSP430.
 *============================================================================*/
static const nrfx_gpiote_t wulpus_gpiote = NRFX_GPIOTE_INSTANCE(0);
#define WULPUS_PIN_DATA_RDY \
    NRF_GPIO_PIN_MAP(DT_PROP(DT_GPIO_CTLR(WULPUS_DATA_RDY_NODE, gpios), port), \
                     DT_GPIO_PIN(WULPUS_DATA_RDY_NODE, gpios))
/* SPI transfer time of one frame at 8 MHz, for a frame whose edge the GPIO
 * callback has not seen yet when its read ends. */
#define WULPUS_FRAME_READ_US WULPUS_FRAME_BYTES /* 1 us per byte at 8 MHz */
static uint8_t wulpus_ppi_start;
static uint8_t wulpus_ppi_end;
static bool wulpus_hw_read_ready;
/* Acquisition time and generation of the frame being read, taken at the
 * HOST_DATA_RDY edge and stored with the frame when its read ends. */
static volatile uint32_t wulpus_rdy_ts;
static volatile uint32_t wulpus_rdy_gen;
static volatile bool wulpus_rdy_fresh;

static void wulpus_note_rdy(void)
{
    unsigned int key = irq_lock();
    wulpus_rdy_ts = k_cyc_to_us_floor32(k_cycle_get_32());
    wulpus_rdy_gen = ring_gen;
    wulpus_rdy_fresh = true;
    spi_frame_in_progress = true;
    irq_unlock(key);
}

/* Queue the read of the next frame into slot buffer_counter; it starts on
 * the next HOST_DATA_RDY edge. */
static void wulpus_arm_read(void)
{
    nrfx_spim_xfer_desc_t xfer = NRFX_SPIM_XFER_TRX(
        m_tx_buf,
        WULPUS_BYTES_PER_XFER,
        m_rx_buf[buffer_counter * WULPUS_NUMBER_OF_XFERS].buffer,
        WULPUS_FRAME_BYTES
    );
    /* REPEATED: the driver does not abort and disable the SPIM after END. */
    nrfx_err_t err = nrfx_spim_xfer(&wulpus_spim, &xfer,
                                    NRFX_SPIM_FLAG_HOLD_XFER | NRFX_SPIM_FLAG_REPEATED_XFER);
    if (err != NRFX_SUCCESS) {
        LOG_ERR("SPIM arm failed: 0x%x", err);
    }
}

static int wulpus_hw_read_init(void)
{
    uint8_t cs_ch;
    nrfx_err_t err = nrfx_gpiote_channel_alloc(&wulpus_gpiote, &cs_ch);
    if (err != NRFX_SUCCESS) {
        LOG_ERR("GPIOTE channel alloc failed: 0x%x", err);
        return -ENODEV;
    }
    nrf_gpio_pin_set(WULPUS_PIN_CS); /* no CS glitch when it becomes an output */
    const nrfx_gpiote_output_config_t out_cfg = NRFX_GPIOTE_DEFAULT_OUTPUT_CONFIG;
    const nrfx_gpiote_task_config_t task_cfg = {
        .task_ch  = cs_ch,
        .polarity = NRF_GPIOTE_POLARITY_TOGGLE,
        .init_val = NRF_GPIOTE_INITIAL_VALUE_HIGH,
    };
    err = nrfx_gpiote_output_configure(&wulpus_gpiote, WULPUS_PIN_CS, &out_cfg, &task_cfg);
    if (err != NRFX_SUCCESS) {
        LOG_ERR("CS GPIOTE task configure failed: 0x%x", err);
        return -ENODEV;
    }
    nrfx_gpiote_out_task_enable(&wulpus_gpiote, WULPUS_PIN_CS);

    if (nrfx_gppi_channel_alloc(&wulpus_ppi_start) != NRFX_SUCCESS ||
        nrfx_gppi_channel_alloc(&wulpus_ppi_end) != NRFX_SUCCESS) {
        LOG_ERR("DPPI channel alloc failed");
        return -ENODEV;
    }
    nrfx_gppi_channel_endpoints_setup(wulpus_ppi_start,
        nrfx_gpiote_in_event_address_get(&wulpus_gpiote, WULPUS_PIN_DATA_RDY),
        nrfx_spim_start_task_address_get(&wulpus_spim));
    nrfx_gppi_fork_endpoint_setup(wulpus_ppi_start,
        nrfx_gpiote_clr_task_address_get(&wulpus_gpiote, WULPUS_PIN_CS));
    nrfx_gppi_channel_endpoints_setup(wulpus_ppi_end,
        nrfx_spim_end_event_address_get(&wulpus_spim),
        nrfx_gpiote_set_task_address_get(&wulpus_gpiote, WULPUS_PIN_CS));

    wulpus_arm_read();
    wulpus_hw_read_ready = true;
    return 0;
}
#endif /* CONFIG_WULPUS_HW_TRIGGERED_READ */

/*==============================================================================
 * SPIM event handler
 * Called from interrupt context when a SPI transfer finishes.
 *============================================================================*/
static void spim_event_handler(nrfx_spim_evt_t const *p_event, void *p_context)
{
    if (p_event->type != NRFX_SPIM_EVENT_DONE) {
        return;
    }
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
    if (wulpus_rdy_fresh) {
        m_frame_ts[buffer_counter] = wulpus_rdy_ts;
        m_frame_gen[buffer_counter] = wulpus_rdy_gen;
    } else {
        m_frame_ts[buffer_counter] = k_cyc_to_us_floor32(k_cycle_get_32()) - WULPUS_FRAME_READ_US;
        m_frame_gen[buffer_counter] = ring_gen;
    }
    wulpus_rdy_fresh = false;
    spi_frame_in_progress = false;

    int next = (buffer_counter + 1) % WULPUS_MAX_FRAMES;
    if (next == current_buffer) {
        LOG_WRN("WULPUS ring buffer overflow");
    }
    buffer_counter = next;
    wulpus_arm_read();
    k_sem_give(&wulpus_ble_ready_sem);
#else
    k_sem_give(&wulpus_spim_done);
#endif
}

/*==============================================================================
 * GPIO callback – HOST_DATA_RDY rising edge
 * Signals the SPI acquisition thread that the MSP430 has a new US frame.
 *============================================================================*/
static void data_rdy_gpio_cb(const struct device *dev,
                             struct gpio_callback *cb,
                             uint32_t pins)
{
    ARG_UNUSED(dev);
    ARG_UNUSED(cb);
    ARG_UNUSED(pins);

    if (wulpus_active) {
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
        /* The read itself has already started in hardware. */
        wulpus_note_rdy();
#else
        k_sem_give(&wulpus_data_rdy_sem);
#endif
    }
}

#if !defined(CONFIG_WULPUS_HW_TRIGGERED_READ)

/*==============================================================================
 * SPI acquisition thread
 *
 * Waits for HOST_DATA_RDY, then reads the frame in one 804-byte SPI
 * transfer into the next 4 slots of the ring buffer.
 * On completion the BLE forwarding thread is signalled.
 *============================================================================*/
#define WULPUS_SPI_STACK_SIZE  2048
#define WULPUS_SPI_PRIORITY    4

static void wulpus_spi_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

    LOG_INF("WULPUS SPI thread started");

    while (1) {
        k_sem_take(&wulpus_data_rdy_sem, K_FOREVER);
        spi_frame_in_progress = true;

        /* Timestamp frame acquisition here (≈ first sample), not at BLE-forward
         * time, so the ring-buffer queueing delay doesn't skew it. Stored for
         * the slot being filled; the BLE thread reads it back per frame. */
        m_frame_ts[buffer_counter] = k_cyc_to_us_floor32(k_cycle_get_32());
        m_frame_gen[buffer_counter] = ring_gen;

        /* The MSP430 sends the frame as one 804-byte DMA and holds
         * HOST_DATA_RDY until all of it has been clocked out, with no
         * timeout. Read in four parts, that DMA waited on this thread between
         * them; at 400 fps the stream was observed to stop until a power
         * cycle. One transfer keeps the readout short. */
        nrfx_spim_xfer_desc_t xfer = NRFX_SPIM_XFER_TRX(
            m_tx_buf,
            WULPUS_BYTES_PER_XFER,
            m_rx_buf[buffer_counter * WULPUS_NUMBER_OF_XFERS].buffer,
            WULPUS_FRAME_BYTES
        );

        nrfx_err_t err = nrfx_spim_xfer(&wulpus_spim, &xfer, 0);
        if (err != NRFX_SUCCESS) {
            LOG_ERR("SPIM xfer failed: 0x%x", err);
        } else if (k_sem_take(&wulpus_spim_done, K_MSEC(100)) != 0) {
            LOG_ERR("SPIM xfer timeout");
        }
        spi_frame_in_progress = false;

        /* Frame complete – advance write pointer */
        int next = (buffer_counter + 1) % WULPUS_MAX_FRAMES;
        if (next == current_buffer) {
            LOG_WRN("WULPUS ring buffer overflow");
        }
        buffer_counter = next;
        //LOG_INF("WULPUS SPI done, give BLE ready sem");
        k_sem_give(&wulpus_ble_ready_sem);
    }
}

K_THREAD_DEFINE(wulpus_spi_tid, WULPUS_SPI_STACK_SIZE,
                wulpus_spi_thread, NULL, NULL, NULL,
                WULPUS_SPI_PRIORITY, 0, 0);
#endif /* !CONFIG_WULPUS_HW_TRIGGERED_READ */

/*==============================================================================
 * BLE forwarding thread
 *
 * Drains the ring buffer and enqueues 4 BLE NUS notifications per frame.
 * Each BLE packet is framed with a 7-byte header/counter/timestamp prefix
 * (see WULPUS_META_* below), then one 201-byte SPI transfer chunk, then a
 * 3-byte reserved tail:
 *   packet 0 : 0x10 + 6 meta + 201 payload + 3 reserved = 211 bytes total
 *   packet 1 : 0x11 + 6 meta + 201 payload + 3 reserved = 211 bytes total
 *   packet 2 : 0x12 + 6 meta + 201 payload + 3 reserved = 211 bytes total
 *   packet 3 : 0x13 + 6 meta + 201 payload + 3 reserved = 211 bytes total
 *
 * The per-frame counter+timestamp prefix is mirrored into all four chunks so
 * the receiver can read it from any chunk, and matches the EEG/EMG/MIC/PPG
 * packet layout.
 *
 * 211 bytes matches EEG_PCKT_SIZE so the biogui can use a single
 * packetSize=211 for both WULPUS and EEG/EMG on the same stream.
 *============================================================================*/
/** Standardized BLE packet size – must equal EEG_PCKT_SIZE (211). */
#define WULPUS_BLE_PKT_SIZE  (WULPUS_BYTES_PER_XFER + 1U + 9U)

/*
 * Per-frame metadata written at the FRONT of every chunk, mirrored into all
 * four chunks of a frame so the receiver can read it from any chunk. This
 * matches the EEG/EMG/MIC/PPG packet layout (header, counter, timestamp):
 *   [0]       chunk header (0x10..0x13)
 *   [1:3]     frame counter (uint16 LE)
 *   [3:7]     timestamp us  (uint32 LE)
 *   [7:208]   201-byte SPI payload chunk
 *   [208:211] reserved (zero)
 */
#define WULPUS_META_CNT_OFF  1U
#define WULPUS_META_TS_OFF   3U
#define WULPUS_SPI_OFF       7U

bool wulpus_cfg_sent = false;  // Global variable to track if the WULPUS config has been sent
/* esp_packet[WULPUS_ESP_PACKET_SIZE] (814 bytes) here plus
 * add_data_to_esp_send_buffer()'s own esp_packet_t local (ESP_PCKT_MAX_SIZE=850,
 * ~852 bytes) add up to ~1666 bytes in just these two frames -- same
 * ESP_PCKT_MAX_SIZE-driven stack pressure fixed for the SPI NRF-ESP
 * sender/receiver threads, missed here. Kept as the forward thread's stack
 * size below, since it now needs headroom for both packet buffers. */
#define WULPUS_ESP_STACK_SIZE  4096
#define WULPUS_ESP_PRIORITY    5

/*packet : header + 6 meta + 4*201 payload + 3 reserved (zero) + tailer = 815 bytes total*/
/*
 *   [0]       header (WULPUS_FULL_HEADER)
 *   [1:3]     frame counter (uint16 LE). Take the counter at the first SPI chunk of the frame
 *   [3:7]     timestamp us  (uint32 LE). Take the timestamp at the first SPI chunk of the frame
 *   [7:811]   4*201-byte SPI payload
 *   [811:814] reserved (zero)
 *   [814]     tailer (WULPUS_FULL_TAILER)
 */
#define WULPUS_ESP_PACKET_SIZE  (4 * WULPUS_BYTES_PER_XFER + 1U + 1U + 2U + 4U +3U)
#define WULPUS_FULL_HEADER   0XCC
#define WULPUS_FULL_TAILER   0xDD
/**
 * @brief Forward US frames to whichever transport(s) the GUI selected.
 *
 * Replaces two former threads (wulpus_ble_thread / wulpus_esp_thread) that
 * used to be mutually exclusive at build time via #if CONFIG_WI_FI -- one
 * sent 4 separate 211-byte packets per frame (legacy dongle protocol), the
 * other one combined 815-byte packet per frame (ESP relay format). Both
 * blocked on the same wulpus_ble_ready_sem; simply starting both threads
 * would have had them race for the same wake-up (a k_sem_give only wakes
 * ONE waiter), silently splitting frames at random between the two paths
 * instead of routing every frame to whichever transport is actually
 * selected. One thread, one semaphore wait, and the choice of packet
 * format happens per-frame based on communication_medium instead.
 */
static void wulpus_forward_thread(void *a, void *b, void *c)
{
    ARG_UNUSED(a); ARG_UNUSED(b); ARG_UNUSED(c);

    uint8_t ble_packet[WULPUS_BLE_PKT_SIZE];
    /* Zero once. The header [0], metadata [1..6] and SPI payload [7..207] are
     * rewritten per chunk/frame below; the reserved bytes [208..210] stay zero. */
    memset(ble_packet, 0, WULPUS_BLE_PKT_SIZE);

#if defined(CONFIG_WI_FI) || defined(CONFIG_NRF_SD)
    /* Combined single-packet format, shared by the ESP/WiFi relay and the
     * direct-to-SD-card path -- one write per frame instead of 4, and one
     * contiguous 815-byte record instead of 4 fragmented 211-byte ones. */
    uint8_t esp_packet[WULPUS_ESP_PACKET_SIZE];
    /* Zero once. The header [0], metadata [1..6] and SPI payload [7..811] are
     * rewritten per frame below; the reserved bytes [811..814] stay zero. */
    memset(esp_packet, 0, WULPUS_ESP_PACKET_SIZE);
#endif

    while (1) {
        k_sem_take(&wulpus_ble_ready_sem, K_FOREVER);

        while (current_buffer != buffer_counter) {
            if (!wulpus_reader_take_frame()) {
                continue;
            }

            /* No session open: frames of a config package that completes
             * without one (e.g. before START on the WiFi path) are neither sent
             * nor written. Frames after STOP the reader already drops. */
            if (!wulpus_session_open) {
                current_buffer = (current_buffer + 1) % WULPUS_MAX_FRAMES;
                continue;
            }

            int base = current_buffer * WULPUS_NUMBER_OF_XFERS;

            /* Per-frame metadata shared by both packet formats: counter (u16 LE)
             * + microsecond timestamp (u32 LE), captured once per frame so both
             * formats report the same frame number and timestamp. The timestamp
             * was captured at frame acquisition (read side). */
            uint16_t frame_no = (uint16_t)wulpus_frame_counter;
            uint32_t ts_us = m_frame_ts[current_buffer];
            wulpus_frame_counter++;

            /* communication_medium fully determines routing here: BLE/SD_AND_BLE
             * get the legacy 4x211-byte-chunk dongle format over BLE, SD/SD_AND_BLE
             * get the combined 815-byte format written to the SD card, WIFI gets
             * the same combined format relayed to the ESP. SD_AND_BLE sends two
             * different byte layouts to its two destinations, so this can't go
             * through dispatch_stream_data() (which sends identical bytes to
             * every destination) -- each transport's own send function is called
             * directly instead, same as the WIFI case already did. */
            /* SD_AND_BLE_PREVIEW: whole frame (all 4 chunks) or nothing,
             * rate-limited + round-robin over tx_rx_id (SPI payload byte 1,
             * same byte the GUI decodes) -- see core/ble_preview.h */
            bool want_ble  = medium_has_ble(communication_medium) &&
                             (communication_medium != SD_AND_BLE_PREVIEW ||
                              ble_preview_pass_us_frame(m_rx_buf[base + 0].buffer[1], ts_us));
            bool want_sd   = medium_has_sd(communication_medium);
            bool want_wifi = (communication_medium == WIFI) && wulpus_cfg_sent;

            /* A frame is only usable with all four chunks. When the BLE send
             * queue cannot take them all, drop the whole frame from the BLE leg
             * here instead of losing single chunks to overflow, which would
             * waste the link on frames the receiver must discard. The counter
             * was still advanced, so the receiver sees the drop as a counter
             * gap; the SD leg still gets the frame. Best effort, not a
             * reservation: a producer in ISR context (ExG) can still take a
             * slot before the last chunk. */
            if (want_ble && send_buffer_free() < WULPUS_NUMBER_OF_XFERS) {
                want_ble = false;
            }

            if (want_ble) {
                /* Legacy 4x211-byte-chunk format, matching the existing WULPUS
                 * receiver dongle protocol. */
                ble_packet[WULPUS_META_CNT_OFF]     = (uint8_t)(frame_no);
                ble_packet[WULPUS_META_CNT_OFF + 1] = (uint8_t)(frame_no >> 8);
                ble_packet[WULPUS_META_TS_OFF]      = (uint8_t)(ts_us);
                ble_packet[WULPUS_META_TS_OFF + 1]  = (uint8_t)(ts_us >> 8);
                ble_packet[WULPUS_META_TS_OFF + 2]  = (uint8_t)(ts_us >> 16);
                ble_packet[WULPUS_META_TS_OFF + 3]  = (uint8_t)(ts_us >> 24);

                ble_packet[0] = WULPUS_BLE_HDR_XFER_0;
                memcpy(&ble_packet[WULPUS_SPI_OFF], m_rx_buf[base + 0].buffer, WULPUS_BYTES_PER_XFER);
                add_data_to_send_buffer(ble_packet, WULPUS_BLE_PKT_SIZE);

                ble_packet[0] = WULPUS_BLE_HDR_XFER_1;
                memcpy(&ble_packet[WULPUS_SPI_OFF], m_rx_buf[base + 1].buffer, WULPUS_BYTES_PER_XFER);
                add_data_to_send_buffer(ble_packet, WULPUS_BLE_PKT_SIZE);

                ble_packet[0] = WULPUS_BLE_HDR_XFER_2;
                memcpy(&ble_packet[WULPUS_SPI_OFF], m_rx_buf[base + 2].buffer, WULPUS_BYTES_PER_XFER);
                add_data_to_send_buffer(ble_packet, WULPUS_BLE_PKT_SIZE);

                ble_packet[0] = WULPUS_BLE_HDR_XFER_3;
                memcpy(&ble_packet[WULPUS_SPI_OFF], m_rx_buf[base + 3].buffer, WULPUS_BYTES_PER_XFER);
                add_data_to_send_buffer(ble_packet, WULPUS_BLE_PKT_SIZE);
            }

#if defined(CONFIG_WI_FI) || defined(CONFIG_NRF_SD)
            if (want_sd || want_wifi) {
                esp_packet[0] = WULPUS_FULL_HEADER;
                esp_packet[WULPUS_META_CNT_OFF]     = (uint8_t)(frame_no);
                esp_packet[WULPUS_META_CNT_OFF + 1] = (uint8_t)(frame_no >> 8);
                esp_packet[WULPUS_META_TS_OFF]      = (uint8_t)(ts_us);
                esp_packet[WULPUS_META_TS_OFF + 1]  = (uint8_t)(ts_us >> 8);
                esp_packet[WULPUS_META_TS_OFF + 2]  = (uint8_t)(ts_us >> 16);
                esp_packet[WULPUS_META_TS_OFF + 3]  = (uint8_t)(ts_us >> 24);

                uint16_t off = WULPUS_SPI_OFF;
                for (int i = 0; i < WULPUS_NUMBER_OF_XFERS; i++) {
                    memcpy(&esp_packet[off], m_rx_buf[base + i].buffer, WULPUS_BYTES_PER_XFER);
                    off += WULPUS_BYTES_PER_XFER;
                }
                esp_packet[WULPUS_ESP_PACKET_SIZE - 1] = WULPUS_FULL_TAILER;

#if defined(CONFIG_NRF_SD)
                if (want_sd) {
                    sd_card_queue_data(esp_packet, WULPUS_ESP_PACKET_SIZE);
                }
#endif
#if defined(CONFIG_WI_FI)
                if (want_wifi) {
                    uint8_t tx_id_sent = esp_packet[8];
                    uint16_t wulpus_msp_acq_nr = ((uint16_t)esp_packet[10] << 8) | (uint16_t)esp_packet[9];
                    LOG_INF("Sending WULPUS frame %d to ESP, header: 0x%02X, tailer: 0x%02X, acq_nr: %d, tx_id: %d",
                            frame_no, esp_packet[0], esp_packet[WULPUS_ESP_PACKET_SIZE - 1], wulpus_msp_acq_nr, tx_id_sent);
                    add_data_to_esp_send_buffer(esp_packet, WULPUS_ESP_PACKET_SIZE);
                }
#endif
            }
#endif

            current_buffer = (current_buffer + 1) % WULPUS_MAX_FRAMES;
        }
    }
}

K_THREAD_DEFINE(wulpus_forward_tid, WULPUS_ESP_STACK_SIZE,
                wulpus_forward_thread, NULL, NULL, NULL,
                WULPUS_ESP_PRIORITY, 0, 0);


/*==============================================================================
 * Public API
 *============================================================================*/

void wulpus_init(void)
{
    /* --- HOST_LINK_RDY output (P0.27) – initially LOW --- */
    if (!device_is_ready(host_link_rdy.port)) {
        LOG_ERR("HOST_LINK_RDY GPIO port not ready");
        return;
    }
    if (gpio_pin_configure_dt(&host_link_rdy, GPIO_OUTPUT_INACTIVE) < 0) {
        LOG_ERR("HOST_LINK_RDY configure failed");
        return;
    }

    /* --- HOST_DATA_RDY input + rising-edge interrupt (P1.13) --- */
    if (!device_is_ready(host_data_rdy.port)) {
        LOG_ERR("HOST_DATA_RDY GPIO port not ready");
        return;
    }
    if (gpio_pin_configure_dt(&host_data_rdy, GPIO_INPUT) < 0) {
        LOG_ERR("HOST_DATA_RDY configure failed");
        return;
    }
    if (gpio_pin_interrupt_configure_dt(&host_data_rdy,
                                        GPIO_INT_EDGE_TO_ACTIVE) < 0) {
        LOG_ERR("HOST_DATA_RDY interrupt configure failed");
        return;
    }
    gpio_init_callback(&data_rdy_cb_data, data_rdy_gpio_cb,
                       BIT(host_data_rdy.pin));
    if (gpio_add_callback(host_data_rdy.port, &data_rdy_cb_data) < 0) {
        LOG_ERR("HOST_DATA_RDY callback add failed");
        return;
    }

    /* --- NRFX SPIM2 – same pattern as ADS1298 (SPIM2) --- */
#if defined(__ZEPHYR__)
    IRQ_CONNECT(NRFX_IRQ_NUMBER_GET(NRF_SPIM_INST_GET(WULPUS_SPIM_INST_IDX)),
                WULPUS_SPI_INT_PRIO,
                NRFX_SPIM_INST_HANDLER_GET(WULPUS_SPIM_INST_IDX), 0, 0);
#endif

    nrfx_spim_config_t config = NRFX_SPIM_DEFAULT_CONFIG(
        WULPUS_PIN_SCK, WULPUS_PIN_MOSI, WULPUS_PIN_MISO,
        IS_ENABLED(CONFIG_WULPUS_HW_TRIGGERED_READ) ? NRF_SPIM_PIN_NOT_CONNECTED : WULPUS_PIN_CS);

    config.frequency    = NRFX_MHZ_TO_HZ(8);
    config.mode         = NRF_SPIM_MODE_1;        /* CPOL=0, CPHA=1 */
    config.bit_order    = NRF_SPIM_BIT_ORDER_MSB_FIRST;
    config.irq_priority = WULPUS_SPI_INT_PRIO;

    nrfx_err_t err = nrfx_spim_init(&wulpus_spim, &config, spim_event_handler, NULL);
    if (err != NRFX_SUCCESS) {
        LOG_ERR("nrfx_spim_init failed: 0x%x", err);
        return;
    }
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
    if (wulpus_hw_read_init() != 0) {
        return;
    }
#endif

    LOG_INF("WULPUS initialized – HOST_LINK_RDY LOW, waiting for MSP430 config");

    /* Race-condition guard: if a BLE config packet arrived before wulpus_init()
     * ran (possible when the host connects quickly and sends the combined
     * EEG+WULPUS start sequence before the 5-second boot delay completes),
     * wulpus_set_msp_config() will have set wulpus_active=true and asserted
     * HOST_LINK_RDY HIGH – but gpio_pin_configure_dt() above just reset it LOW.
     * Re-assert here now that SPI and the GPIO ISR are fully set up. */
    if (wulpus_active) {
        gpio_pin_set_dt(&host_link_rdy, 1);
        LOG_INF("WULPUS: pre-init config detected – HOST_LINK_RDY re-asserted");
    }
}


void wulpus_set_msp_config(const uint8_t *config, uint16_t len)
{
    /* Rails are powered on demand at the first WULPUS use, not at boot:
     * the VD0 5 V boost must not run during EEG/EMG-only sessions
     * (switching noise; on battery it can desense the BLE radio). */
    static bool wulpus_rails_on = false;
    if (!wulpus_rails_on) {
        LOG_INF("Powering WULPUS rails (VA0/VD0/VD2)");
        if (wulpus_power_on() != 0) {
            LOG_ERR("WULPUS rail power-on failed - config not sent");
            return;
        }
        wulpus_rails_on = true;
        k_msleep(WULPUS_POWERUP_DELAY_MS);
    }
    LOG_INF("WULPUS powered on");
    if (config != NULL && len > 0) {
        /* 0xFA (250) = new config, 0xFB (251) = restart — start a fresh assembly */
        LOG_INF("WULPUS wulpus_set_msp_config recv %u bytes - first byte is %d, last byte is %d", len, config[0], config[len - 1]);
        if (config[0] == 250 || config[0] == 251) {
            m_tx_write_pos = 0;
        } else if (m_tx_write_pos >= MSP_RESTART_PCK_LEN) {
            /* A continuation with no package being assembled (e.g. a stray
             * write right after STOP) would otherwise re-arm the link and the
             * reader with the previous, stale package: the next START then
             * forwards the MSP430's junk frames until the new restart. */
            LOG_WRN("WULPUS: %u bytes outside a package ignored", (unsigned)len);
            return;
        }
        uint16_t copy_len = MIN(len, (uint16_t)(WULPUS_BYTES_PER_XFER - m_tx_write_pos));
        memcpy(m_tx_buf + m_tx_write_pos, config, copy_len);
        m_tx_write_pos += copy_len;
    }

    /* A BLE-fragmented package (e.g. a 105-byte MSP_RESTART_PCK_LEN package
     * split across two ~64-byte NUS writes) reaches here once per fragment.
     * Signalling the MSP430 on a partial fragment would expose it to a
     * still-incomplete/stale m_tx_buf before the rest of the package
     * arrives, so wait for a complete package before doing anything the
     * MSP430 can observe. */
    if (m_tx_write_pos < MSP_RESTART_PCK_LEN) {
        LOG_INF("WULPUS config fragment (%u bytes, tx_buf filled %u/%u) – awaiting rest of package",
                (unsigned)len, (unsigned)m_tx_write_pos, (unsigned)MSP_RESTART_PCK_LEN);
        return;
    }

    /* New session: frames read before this point are dropped by the reader */
    ring_gen++;
    data_gen = (m_tx_buf[0] == 250) ? ring_gen : 0;

    /* HOST_DATA_RDY is edge-triggered and its edges are ignored while inactive,
     * i.e. before the first package since boot (STOP keeps the link armed). An
     * MSP430 that kept running through an nRF reset holds it HIGH until the
     * frame it raised it for is read, so no new edge comes and both sides would
     * wait forever: that pending frame has to be read here. Sampled before the
     * link goes up (a level seen later may be a fresh edge the ISR already
     * handles) and not during a read still in flight. */
    bool data_rdy_pending = !wulpus_active && !spi_frame_in_progress &&
                            gpio_pin_get_dt(&host_data_rdy) > 0;

    msp_conf_received = true;
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
    if (!wulpus_active && wulpus_hw_read_ready) {
        nrfx_gppi_channels_enable(BIT(wulpus_ppi_start) | BIT(wulpus_ppi_end));
    }
#endif
    wulpus_active     = true;

    /* Assert HOST_LINK_RDY → MSP430 will start sending US frames */
    gpio_pin_set_dt(&host_link_rdy, 1);

    LOG_INF("WULPUS config package complete (tx_buf filled %u/%u) – HOST_LINK_RDY HIGH",
            (unsigned)m_tx_write_pos, (unsigned)WULPUS_BYTES_PER_XFER);

    if (data_rdy_pending) {
        LOG_INF("WULPUS: HOST_DATA_RDY already high – reading pending frame");
#if defined(CONFIG_WULPUS_HW_TRIGGERED_READ)
        /* No edge will come: start the armed read as the edge would. */
        if (wulpus_hw_read_ready) {
            wulpus_note_rdy();
            nrfx_gpiote_clr_task_trigger(&wulpus_gpiote, WULPUS_PIN_CS);
            nrf_spim_task_trigger(wulpus_spim.p_reg, NRF_SPIM_TASK_START);
        }
#else
        k_sem_give(&wulpus_data_rdy_sem);
#endif
    }
}

void wulpus_start(void)
{
    wulpus_session_open = true;
}

void wulpus_stop(void)
{
    wulpus_session_open = false;
    msp_conf_received   = false;

    /* The MSP430 leaves its acquisition loop (HV supply and front end on)
     * only on a frame transfer that carries a restart byte: keep the link up
     * and send it one with the next frame, whether or not the host's own
     * restart package arrives. Frames from here on are handshakes, not data. */
    m_tx_buf[0] = WULPUS_START_BYTE_RESTART;
    data_gen = 0;

    LOG_INF("WULPUS stopped – restart byte armed for the MSP430");
}

bool wulpus_is_streaming(void)
{
    /* The host session, not wulpus_active: the MSP430 link stays armed
     * (wulpus_active true) after STOP while no session is open, and
     * SET_BOARD_CONFIG must not be refused then. */
    return wulpus_session_open;
}
