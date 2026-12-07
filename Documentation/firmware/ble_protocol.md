# BLE Protocol

The BioGAP firmware uses a custom command protocol over the Nordic UART Service (NUS) for bidirectional communication. Commands are sent from the BLE peer to the device, and responses are sent back as NUS notifications.

## Command Codes

| Code | Name | Description |
|------|------|-------------|
| 12 | `SET_DEVICE_SETTINGS` | Configure device settings |
| 13 | `GET_DEVICE_SETTINGS` | Read device settings |
| 14 | `REQUEST_HARDWARE_VERSION` | Returns hardware version (major='2', minor='b') |
| 15 | `GET_BOARD_STATE` | Returns current board state |
| 17 | `REQUEST_BATTERY_STATE` | Returns battery information (7 bytes) |
| 18 | `START_EEG_STREAMING` | Start EEG acquisition and BLE streaming |
| 19 | `STOP_EEG_STREAMING` | Stop EEG acquisition |
| 20 | `SET_BOARD_STATE` | Set operating mode (Nordic/GAP9) |
| 21 | `RESET_BOARD` | Reset the board |
| 24 | `GO_TO_SLEEP` | Enter low-power sleep mode |
| 26 | `START_MIC_STREAMING` | Start PDM microphone capture |
| 27 | `STOP_MIC_STREAMING` | Stop microphone |
| 31 | `START_STREAMING_ALL` | Start all sensors with barrier synchronization |
| 32 | `STOP_STREAMING_ALL` | Stop all active sensors |
| 33 | `START_IMU_STREAMING` | Start IMU (accelerometer) streaming |
| 34 | `STOP_IMU_STREAMING` | Stop IMU streaming |
| 35 | `START_EEG_MIC_STREAMING` | Combined EEG + microphone streaming |
| 37 | `START_EMG_STREAMING` | Start EMG acquisition and BLE streaming |
| 38 | `STOP_EMG_STREAMING` | Stop EMG acquisition |
| 39 | `START_PPG_STREAMING` | Start multi-PPG streaming (`CONFIG_SENSOR_PPG_NEW`) |
| 40 | `STOP_PPG_STREAMING` | Stop multi-PPG streaming |
| 41 | `START_WULPUS_STREAMING` | Forward MSP430 config and start ultrasound (`CONFIG_SENSOR_WULPUS`) |
| 42 | `STOP_WULPUS_STREAMING` | Stop ultrasound streaming |
| 43 | `REQUEST_SYSTEM_STATUS` | Returns extended battery/system status |
| 44 | `START_MMWAVE_STREAMING` | Start radar frame streaming (`CONFIG_SENSOR_MMWAVE`) |
| 45 | `STOP_MMWAVE_STREAMING` | Stop radar streaming |
| 46 | `CONFIGURE_MMWAVE` | Write the radar register profile |
| 47 | `TURN_OFF_MMWAVE` | Cut the radar's power rail |
| 48 | `TURN_ON_MMWAVE` | Power the radar and probe it |
| 49 | `CHANGE_IFGAIN_MMWAVE` | Set radar IF gain; takes one value byte (dB) |
| 50 | `CHANGE_TXPOWER_MMWAVE` | Set radar TX power; takes one value byte (0-31) |
| 51 | `CHANGE_FPS_MMWAVE` | Set radar frame rate; takes one value byte (fps) |
| 52 | `SET_BOARD_CONFIG` | Select the communication medium, only while idle; payload `[1]` medium 1 BLE / 2 WiFi / 3 SD / 4 SD + BLE / 5 SD + BLE preview, `[2]` ExG 1 EMG / 2 EEG / 3 none (WiFi power sequencing); exactly 3 bytes. Reply `[0x34, result, active_medium]`, result 1 OK / 2 busy (stream running) / 3 HW missing or bring-up failed / 4 not compiled in. BLE at every boot |
| 53 | `START_EMG_IMU_STREAMING` | Start EMG + IMU together (sync barrier); payload: 5-byte ADS config. For EMG + US + IMU, send the WULPUS sequence (41 + MSP430 packages) first |
| 54 | `STOP_EMG_IMU_STREAMING` | Stop EMG + IMU |
| 57 | `START_SENSE_STREAMING` | Arm the Sense-Trigger SENSE input; `[1]` edge 1/2/3 (rising/falling/both), optional `[2]` TRIGGER level 1 = low / 2 = high (`CONFIG_SENSOR_SENSE_TRIGGER`) |
| 58 | `STOP_SENSE_STREAMING` | Optional `[1]` TRIGGER level, then disarm SENSE and flush remaining events |
| 60, 61 | – | Used on USB only, see [SD card files over USB](#sd-card-files-over-usb). Don't assign them |

The canonical list is [`ble/ble_commands.h`](../../Firmware/src_NRF/ble/ble_commands.h) — check it before
assigning a new code, since several of the codes above only exist in
shield-specific builds and are easy to miss.

## SD card files over USB

With `CONFIG_BIOGAP_USB_FILES` (on in `prj.conf`) a PC can list, copy and delete the
recordings on the SD card through the board's USB serial port, with the BioGAP SD readout
tool. There is no BLE command for it, and it changes no BLE command or packet.

- CDC-ACM port, VID `0x1915` / PID `0x5B10`, product "BioGAP". MCUboot's USB recovery and
  the BLE dongle use PID `0x520F`.
- Request: one SLIP frame (RFC 1055) with `0x3C` (60), version 1, `u16` sequence number, `u8` operation,
  data, CRC-32. Reply: one or more SLIP frames with `0x3D` (61), version, sequence number,
  operation, `u8` status, `u8` flags (bit 0: last reply), data, CRC-32. Little-endian.
- Operations: 1 HELLO, 2 CARD_INFO, 3 LIST, 4 STAT, 5 READ, 6 DELETE, 7 ABORT; 8 is reserved.
- All bytes are defined in `docs/protocol.md` of the BioGAP-SD-readout repository.

Behaviour on the board:

- Recording and streaming win. While any stream runs, the card is not touched and the host
  gets BUSY. A copy that is running when a stream starts ends with BUSY after the current 8 kB block.
  A free-space scan, a delete or a seek in a large file is finished first, which can delay the start
  by seconds on a large card.
- The card is mounted on the first request that needs it, always without formatting. The
  mount by `SET_BOARD_CONFIG` still formats a card without a FAT/exFAT file system, as before.
- The card stays mounted until reboot. Restart the board after changing the card. With
  `CONFIG_WI_FI`, the WiFi medium is refused until reboot as well (shared pins).
- A card whose highest session number is 9999 or more can't be mounted, as for recording (IO_ERROR).
- Only `session_<1-6 digits>.bin` in the root folder can be deleted, and only if its size is
  the one the host expects.

## Command Flow Examples

### Start EEG Streaming

```
Peer → Device:  [18]                          (START_EEG_STREAMING)
Device → Peer:  [0x55][cnt][ts][data...][tr]   (EEG data packets @ 500 Hz)
...
Peer → Device:  [19]                          (STOP_EEG_STREAMING)
Device → Peer:  (streaming stops)
```

### Start All Sensors (Synchronized)

```
Peer → Device:  [31]                          (START_STREAMING_ALL)
                  ↓ sync barrier: all sensors start simultaneously
Device → Peer:  [0x55][...] (EEG data @ 500 Hz)
Device → Peer:  [0x56][...] (IMU data @ 400 Hz)
Device → Peer:  [0xAA][...] (MIC data @ 16 kHz)
...
Peer → Device:  [32]                          (STOP_STREAMING_ALL)
```

### Query Battery

```
Peer → Device:  [17]                          (REQUEST_BATTERY_STATE)
Device → Peer:  [17][charging][rsv][pwr][soc][vbat][temp]
```

### Combined EEG + Microphone

```
Peer → Device:  [35]                          (START_EEG_MIC_STREAMING)
                  ↓ sync barrier: EEG + MIC start simultaneously
Device → Peer:  [0x55][...] (EEG data)
Device → Peer:  [0xAA][...] (MIC data)
...
Peer → Device:  [19]                          (STOP_EEG_STREAMING)
Peer → Device:  [27]                          (STOP_MIC_STREAMING)
```

## Data Packet Headers

Streaming data packets are identified by their first byte (header):

| Header | Sensor | Trailer | See |
|--------|--------|---------|-----|
| `0x55` | EEG/EMG (EXG) | `0xAA` | [Data Formats](./data_formats.md) |
| `0x56` | IMU | `0x57` | [Data Formats](./data_formats.md) |
| `0x58` | Sense-Trigger events | `0x59` | [Data Formats](./data_formats.md#sense-trigger-packet) |
| `0x60` | mmWave radar | `0x61` | [Data Formats](./data_formats.md) |
| `0x70` | PPG | `0x71` | [Data Formats](./data_formats.md) |
| `0xAA` | Microphone | `0x55` | [Data Formats](./data_formats.md) |

Two further headers are in use and must be avoided when adding a sensor:
`0x10`-`0x13` mark the four chunks of a WULPUS ultrasound frame, and `0x2B`
(= 43) is the extended system-status response.

See [Data Formats](./data_formats.md) for detailed packet structure documentation.

### mmWave radar

The radar is the only sensor whose payload spans several packets, because one
frame is larger than a BLE notification:

```
[0]        0x60  header
[1:5]      frame timestamp, us, big endian (bit 0 = external sync level)
[5]        chunk index, 0-based
[6]        total number of chunks in this frame
[7:243]    payload: 12-bit packed ADC samples, zero padded in the last chunk
[243]      0x61  trailer
```

All chunks of one frame carry the same timestamp, so a host can detect a lost
chunk and discard the partial frame. With the default profile (100 fps,
32 chirps x 8 samples, 1 RX antenna) a frame is 256 samples = 384 packed bytes
= 2 packets, i.e. 200 packets/s.
