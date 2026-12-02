"""
Host test: runtime communication medium, SET_BOARD_CONFIG (52), over the BLE dongle.

Usage
-----
    python test_medium.py --port COM5 [--rtt-sn 802005784]

    --port     serial port of the BLE receiver dongle (the one BioGUI uses)
    --rtt-sn   optional: J-Link serial number; captures the firmware log over
               SEGGER RTT (see test_imu_stream.py, RttLog)

Protocol (core/connectivity_commands.h)
---------------------------------------
- [52, medium, exg]: medium 1 BLE / 2 WIFI / 3 SD / 4 SD+BLE / 5 SD+BLE preview,
  exg 1 EMG / 2 EEG / 3 none
- reply [0x34, result, active_medium]: result 1 OK / 2 busy / 3 HW missing or
  bring-up failed / 4 not compiled in

Steps (EMG + IMU only, opcodes 53/54, no ultrasound; < 2 min)
-------------------------------------------------------------
1. no 52 sent: EMG + IMU [53, 6,0,2,4,0] ~5 s, [54] -> EXG (0x55, 211 B) and
   IMU (0x56, 236 B) packets over BLE (board boots on BLE)
2. [52,1,1]  -> expect [0x34,1,1]
3. [52,5,1]  -> SD + BLE preview: result 1 (card mounted) or 3 (no card), both OK
4. [52,1,1] during an EMG + IMU stream -> expect result 2 (busy)
5. [52,1,1]  -> expect [0x34,1,1] (board left on BLE); sent twice, the
   second reply must be immediate
"""

from __future__ import annotations

import argparse
import os
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_imu_stream import (EXG_PKT, IMU_PKT, RttLog, START_EMG_IMU,  # noqa: E402
                             STOP_EMG_IMU, parse)

SET_BOARD_STATE = bytes([20, 1, 0])
REPLY_HDR = 0x34
REPLY_TIMEOUT_S = 10.0         # SD mount (first 52 only), same as BioGUI board_config.py
RESULTS = {1: "OK", 2: "busy", 3: "HW missing / bring-up failed", 4: "not compiled in"}


def find_reply(buf: bytes) -> tuple[int, int] | None:
    """First plausible [0x34, result 1..4, medium 1..5] outside known data packets."""
    i, n = 0, len(buf)
    while i < n:
        if buf[i] == 0x55 and i + EXG_PKT <= n and buf[i + EXG_PKT - 1] == 0xAA:
            i += EXG_PKT
            continue
        if buf[i] == 0x56 and i + IMU_PKT <= n and buf[i + IMU_PKT - 1] == 0x57:
            i += IMU_PKT
            continue
        if buf[i] == REPLY_HDR and i + 3 <= n and 1 <= buf[i + 1] <= 4 and 1 <= buf[i + 2] <= 5:
            return buf[i + 1], buf[i + 2]
        i += 1
    return None


def set_board_config(s: serial.Serial, medium: int, exg: int, pre: bytes = b"") -> tuple:
    """Send [52, medium, exg]; -> (result, active_medium, seconds, bytes read) or (None, ...)."""
    buf = bytearray(pre)
    t0 = time.monotonic()
    s.write(bytes([52, medium, exg]))
    s.flush()
    while time.monotonic() - t0 < REPLY_TIMEOUT_S:
        buf += s.read(65536)
        r = find_reply(bytes(buf))
        if r:
            return r[0], r[1], time.monotonic() - t0, bytes(buf)
    return None, None, time.monotonic() - t0, bytes(buf)


def check(name: str, ok: bool, detail: str, res: list) -> None:
    res.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def fmt(r) -> str:
    if r[0] is None:
        return f"no reply within {r[2]:.1f} s"
    return f"[0x34,{r[0]},{r[1]}] ({RESULTS.get(r[0], '?')}) after {r[2]:.2f} s"


def wait_ready(s: serial.Serial, timeout_s: float = 20.0) -> float:
    """
    Poll REQUEST_SYSTEM_STATUS (43) until its 0x2B reply arrives
    - JLinkRTTLogger resets the board on attach: BLE reconnects only after boot
    -> seconds waited, or -1 on timeout
    """
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        s.reset_input_buffer()
        s.write(bytes([43]))
        s.flush()
        t1 = time.monotonic()
        buf = bytearray()
        while time.monotonic() - t1 < 0.5:
            buf += s.read(4096)
            if 0x2B in buf:
                time.sleep(0.3)
                s.reset_input_buffer()
                return time.monotonic() - t0
    return -1.0


def stream(s: serial.Serial, seconds: float) -> bytes:
    data = bytearray()
    s.write(START_EMG_IMU)
    s.flush()
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        data += s.read(65536)
    s.write(STOP_EMG_IMU)
    s.flush()
    time.sleep(0.5)
    data += s.read(65536)
    return bytes(data)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="BLE dongle serial port (e.g. COM5)")
    ap.add_argument("--rtt-sn", help="J-Link serial number: capture the firmware log over RTT")
    ap.add_argument("--duration", type=float, default=5.0, help="EMG + IMU stream seconds (default 5)")
    args = ap.parse_args()

    rtt = RttLog(args.rtt_sn) if args.rtt_sn else None
    if rtt:
        print(f"capturing RTT log via {rtt.exe} -> {rtt.path}")

    res: list[bool] = []
    with serial.Serial(args.port, 115200, timeout=0.05) as s:
        s.dtr, s.rts = True, True
        time.sleep(0.2)
        t = wait_ready(s)
        check("board reachable over BLE (43 -> 0x2B)", t >= 0, f"after {t:.1f} s" if t >= 0 else "timeout", res)
        s.write(SET_BOARD_STATE)
        s.flush()
        time.sleep(0.2)

        print("1. EMG + IMU, no 52 sent (boot medium = BLE)", flush=True)
        data = stream(s, args.duration)
        icnt, _, _, _, ecnt, _, unparsed = parse(data)
        check("EXG packets (0x55, 211 B)", len(ecnt) > 0, f"{len(ecnt)} packets", res)
        check("IMU packets (0x56, 236 B)", len(icnt) > 0, f"{len(icnt)} packets, unparsed {unparsed} B", res)
        time.sleep(0.3)
        s.reset_input_buffer()

        print("2. [52,1,1] -> BLE", flush=True)
        r = set_board_config(s, 1, 1)
        check("reply [0x34,1,1]", r[:2] == (1, 1), fmt(r), res)

        print("3. [52,5,1] -> SD + BLE preview", flush=True)
        r = set_board_config(s, 5, 1)
        sd_ok = r[0] == 1
        check("reply result 1 (card) or 3 (no card)", r[0] in (1, 3) and r[1] == (5 if sd_ok else 1), fmt(r), res)
        print(f"  [info] SD card {'mounted, medium SD + BLE preview' if sd_ok else 'NOT mounted, board stays on BLE'}")

        print("4. [52,1,1] during an EMG + IMU stream -> busy", flush=True)
        s.reset_input_buffer()
        s.write(START_EMG_IMU)
        s.flush()
        pre = bytearray()
        t_end = time.monotonic() + 1.5
        while time.monotonic() < t_end:
            pre += s.read(65536)
        r = set_board_config(s, 1, 1, bytes(pre))
        exp_medium = 5 if sd_ok else 1
        check("reply [0x34,2,active]", r[:2] == (2, exp_medium), fmt(r), res)
        icnt, _, _, _, ecnt, _, _ = parse(r[3])
        print(f"  [info] during stream: {len(ecnt)} EXG, {len(icnt)} IMU packets "
              f"({'thinned preview' if sd_ok else 'full BLE'})")
        s.write(STOP_EMG_IMU)
        s.flush()
        time.sleep(1.0)
        s.read(65536)
        s.reset_input_buffer()

        print("5. [52,1,1] -> back to BLE (twice)", flush=True)
        r = set_board_config(s, 1, 1)
        check("reply [0x34,1,1]", r[:2] == (1, 1), fmt(r), res)
        r = set_board_config(s, 1, 1)
        check("same 52 again: immediate [0x34,1,1]", r[:2] == (1, 1) and r[2] < 1.0, fmt(r), res)

    if rtt:
        time.sleep(1.0)
        rtt.stop()
        print("RTT (SET_BOARD_CONFIG / SD / medium lines):")
        for ln in rtt.lines:
            if any(k in ln for k in ("SET_BOARD_CONFIG", "medium", "SD card", "SD session", "refused")):
                print("  " + ln)

    ok = all(res)
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
