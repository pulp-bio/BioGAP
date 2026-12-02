"""
Host test: IMU streaming (LSM6DSV16BX, 480 Hz) over the BLE dongle, no BioGUI.

Usage
-----
    python test_imu_stream.py --port COM5 [--rtt-sn 802005784] [--duration 60] [--cycles 2]

    --port     serial port of the BLE receiver dongle (the one BioGUI uses)
    --rtt-sn   optional: J-Link serial number; captures the firmware log over
               SEGGER RTT (the default log backend, CONFIG_LOG_BACKEND_RTT)
               with JLinkRTTLogger in parallel
    --console  optional alternative: firmware log on a serial port (only if the
               build logs to UART/USB)
    --static   board lies still: also check |acc| ~ 1 g and small gyro
    --emg-imu  start EMG + IMU together with START_EMG_IMU_STREAMING [53, ads(5)]
               / STOP [54] instead of IMU alone (33/34); also checks the EMG
               stream (0x55, 211 B, 4 samples/packet) -- IMU under BLE load

What it does
------------
- Per cycle: open dongle port (DTR/RTS on, like BioGUI), flush input, send
  SET_BOARD_STATE [20, 1, 0], wait 0.2 s, START_IMU_STREAMING [33], record
  --duration s, STOP_IMU_STREAMING [34] -- same sequence as BioGUI's
  biogapultra_imu interface
- Parses IMU packets: 0x56 | counter u16 LE | timestamp u32 LE (us, nRF clock,
  first sample) | 19 x (acc xyz, gyro xyz, int16 BE) | 0x57  (236 B)

Checks (per cycle; exit code 0 = all PASS)
------------------------------------------
- packets received (> 0)
- packet counter: no gaps
- sample rate from the nRF timestamps vs the chip's actual ODR:
  - with --console: the firmware logs "FREQ_FINE=... -> actual ODR x Hz" (the
    LSM6DSV16BX oscillator deviates per chip, 0.13 % per FREQ_FINE step);
    tolerance +/- 0.5 %
  - without: nominal 480 Hz +/- 5 %
- packet interval: median 19 / ODR +/- tolerance, no interval > 1.5x
- timestamps monotonic
- console (if given): no "IMU FIFO overrun" and "(0 FIFO overruns)" at stop
- --static: median |acc| 1000 mg +/- 15 %, median |gyro| < 5 dps
"""

from __future__ import annotations

import argparse
import glob
import os
import re
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np
import serial

IMU_HEADER, IMU_TRAILER, IMU_PKT = 0x56, 0x57, 236
SAMPLES_PER_PKT, ODR_HZ = 19, 480.0
ACC_MG_PER_LSB, GYRO_DPS_PER_LSB = 0.244, 0.070

SET_BOARD_STATE = bytes([20, 1, 0])
START_IMU, STOP_IMU = bytes([33]), bytes([34])

# START_EMG_IMU_STREAMING + BioGUI's default ADS1298 config (500 Hz), STOP_EMG_IMU_STREAMING
ADS_DEFAULT_CFG, EMG_FS_HZ = bytes([6, 0, 2, 4, 0]), 500.0
START_EMG_IMU, STOP_EMG_IMU = bytes([53]) + ADS_DEFAULT_CFG, bytes([54])
EXG_HEADER, EXG_TRAILER, EXG_PKT, EXG_SAMPLES_PER_PKT = 0x55, 0xAA, 211, 4


class Console(threading.Thread):
    """Reads the board's USB console into a list of lines (best effort)."""

    def __init__(self, port: str):
        super().__init__(daemon=True)
        # not "_stop": threading.Thread uses that name internally
        self.port, self.lines, self._stop_evt = port, [], threading.Event()

    def run(self):
        try:
            with serial.Serial(self.port, 115200, timeout=0.2) as s:
                s.dtr = True
                buf = b""
                while not self._stop_evt.is_set():
                    buf += s.read(4096)
                    *done, buf = buf.split(b"\n")
                    self.lines += [ln.decode(errors="replace").rstrip("\r") for ln in done]
        except serial.SerialException as e:
            self.lines.append(f"<console error: {e}>")

    def stop(self):
        self._stop_evt.set()
        self.join(2)


class RttLog:
    """Firmware log over SEGGER RTT, via JLinkRTTLogger running in the background."""

    def __init__(self, sn: str, device: str = "NRF5340_XXAA_APP", exe: str | None = None):
        cands = sorted(glob.glob(r"C:\Program Files\SEGGER\JLink*\JLinkRTTLogger.exe"))
        self.exe = exe or (cands[-1] if cands else "JLinkRTTLogger")
        self.path = os.path.join(tempfile.gettempdir(), f"rtt_{sn}_{int(time.time())}.log")
        self.lines: list[str] = []
        self.proc = subprocess.Popen(
            [self.exe, "-Device", device, "-If", "SWD", "-Speed", "4000",
             "-SelectEmuBySN", str(sn), "-RTTChannel", "0", self.path],
            stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(2.0)   # attach before the test starts streaming

    def stop(self):
        try:
            self.proc.communicate(input=b"\n", timeout=3)   # any key ends the logger
        except subprocess.TimeoutExpired:
            self.proc.kill()
        try:
            with open(self.path, encoding="utf-8", errors="replace") as f:
                self.lines = [ln.rstrip("\r\n") for ln in f]
        except OSError as e:
            self.lines = [f"<rtt log error: {e}>"]


def wait_ready(s: serial.Serial, timeout_s: float = 20.0) -> float:
    """
    Poll REQUEST_SYSTEM_STATUS (43) until its 0x2B reply arrives
    - JLinkRTTLogger resets the board on attach: commands sent before BLE
      reconnects are lost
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


def record(port: str, duration: float, emg_imu: bool) -> bytes:
    """One start/record/stop cycle; returns the raw byte stream."""
    start, stop = (START_EMG_IMU, STOP_EMG_IMU) if emg_imu else (START_IMU, STOP_IMU)
    with serial.Serial(port, 115200, timeout=0.05) as s:
        s.dtr, s.rts = True, True
        time.sleep(0.2)
        t = wait_ready(s)
        print(f"  board reachable over BLE after {t:.1f} s" if t >= 0 else "  board NOT reachable (no 0x2B)")
        s.reset_input_buffer()
        s.write(SET_BOARD_STATE)
        s.flush()
        time.sleep(0.2)
        s.write(start)
        s.flush()
        data = bytearray()
        t_end = time.monotonic() + duration
        while time.monotonic() < t_end:
            data += s.read(65536)
        s.write(stop)
        s.flush()
        time.sleep(0.5)
        data += s.read(65536)
    return bytes(data)


def parse(data: bytes):
    """
    -> (imu counters, imu timestamps_us, acc_mg (N*19,3), gyro_dps (N*19,3),
        exg counters, exg timestamps_us, unparsed bytes)
    """
    cnt, ts, raw, ecnt, ets, unparsed, i, n = [], [], [], [], [], 0, 0, len(data)
    while i < n:
        if data[i] == IMU_HEADER and i + IMU_PKT <= n and data[i + IMU_PKT - 1] == IMU_TRAILER:
            p = data[i:i + IMU_PKT]
            cnt.append(int.from_bytes(p[1:3], "little"))
            ts.append(int.from_bytes(p[3:7], "little"))
            raw.append(np.frombuffer(p[7:7 + SAMPLES_PER_PKT * 12], dtype=">i2").reshape(-1, 6))
            i += IMU_PKT
        elif data[i] == EXG_HEADER and i + EXG_PKT <= n and data[i + EXG_PKT - 1] == EXG_TRAILER:
            ecnt.append(int.from_bytes(data[i + 1:i + 3], "little"))
            ets.append(int.from_bytes(data[i + 3:i + 7], "little"))
            i += EXG_PKT
        else:
            unparsed += 1
            i += 1
    s = np.concatenate(raw) if raw else np.zeros((0, 6), np.int16)
    return (np.array(cnt, np.int64), np.array(ts, np.int64),
            s[:, :3] * ACC_MG_PER_LSB, s[:, 3:] * GYRO_DPS_PER_LSB,
            np.array(ecnt, np.int64), np.array(ets, np.int64), unparsed)


def check(name: str, ok: bool, detail: str, results: list) -> None:
    results.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}")


def analyze(data: bytes, static: bool, odr_hz: float, tol: float, src: str, emg_imu: bool) -> bool:
    cnt, ts, acc, gyro, ecnt, ets, unparsed = parse(data)
    res: list[bool] = []
    if emg_imu:
        ok = len(ecnt) > 2
        detail = f"{len(ecnt)} packets"
        if ok:
            egaps = int(((np.diff(ecnt) % 65536) != 1).sum())
            edt = np.diff(ets) % (1 << 32)
            erate = (len(ecnt) - 1) * EXG_SAMPLES_PER_PKT / (edt.sum() / 1e6)
            # ADS1298 runs on its own oscillator: report, check loosely (+/- 3 %)
            ok = egaps == 0 and abs(erate / EMG_FS_HZ - 1) < 0.03
            detail += f", {egaps} counter gaps, {erate:.1f} Hz (nominal {EMG_FS_HZ:.0f})"
        check("EMG stream (0x55)", ok, detail, res)
    check("packets received", len(cnt) > 0, f"{len(cnt)} packets, {len(acc)} samples, "
          f"{len(data)} B, unparsed {unparsed} B", res)
    if len(cnt) < 3:
        return False
    gaps = (np.diff(cnt) % 65536) != 1
    check("counter gaps", not gaps.any(), f"{int(gaps.sum())} gaps "
          f"(first counter {cnt[0]}, last {cnt[-1]})", res)
    dt = np.diff(ts) % (1 << 32)
    exp_dt = SAMPLES_PER_PKT / odr_hz * 1e6
    rate = (len(cnt) - 1) * SAMPLES_PER_PKT / (dt.sum() / 1e6)
    check("sample rate", abs(rate / odr_hz - 1) < tol,
          f"{rate:.2f} Hz (expected {odr_hz:.2f} Hz {src}, +/-{tol * 100:.1f} %)", res)
    med = float(np.median(dt))
    check("packet interval", abs(med / exp_dt - 1) < tol and dt.max() < 1.5 * exp_dt,
          f"median {med / 1e3:.2f} ms, std {dt.std() / 1e3:.2f} ms, min {dt.min() / 1e3:.2f}, "
          f"max {dt.max() / 1e3:.2f} (expected {exp_dt / 1e3:.2f})", res)
    check("timestamps monotonic", bool((dt < (1 << 31)).all()), "no backward step" if (dt < (1 << 31)).all()
          else "backward step found", res)
    a = np.linalg.norm(acc, axis=1)
    g = np.linalg.norm(gyro, axis=1)
    info = f"|acc| median {np.median(a):.0f} mg, |gyro| median {np.median(g):.2f} dps"
    if static:
        check("static values", abs(np.median(a) / 1000 - 1) < 0.15 and np.median(g) < 5, info, res)
    else:
        print(f"  [info] {info}")
    return all(res)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True, help="BLE dongle serial port (e.g. COM5)")
    ap.add_argument("--rtt-sn", help="J-Link serial number: capture the firmware log over RTT")
    ap.add_argument("--console", help="firmware log on a serial port instead of RTT, optional")
    ap.add_argument("--duration", type=float, default=60.0, help="seconds per cycle (default 60)")
    ap.add_argument("--cycles", type=int, default=2, help="start/stop cycles (default 2)")
    ap.add_argument("--static", action="store_true", help="board lies still: check |acc| ~ 1 g")
    ap.add_argument("--emg-imu", action="store_true",
                    help="start EMG + IMU with opcode 53 (IMU under BLE load), also check EMG")
    ap.add_argument("--save", help="save raw stream of each cycle to <prefix>_<n>.bin")
    args = ap.parse_args()

    if args.rtt_sn:
        console = RttLog(args.rtt_sn)
        print(f"capturing RTT log via {console.exe} -> {console.path}")
    elif args.console:
        console = Console(args.console)
        console.start()
    else:
        console = None

    recordings = []
    for c in range(1, args.cycles + 1):
        print(f"cycle {c}/{args.cycles}: recording {args.duration:.0f} s on {args.port} ...", flush=True)
        data = record(args.port, args.duration, args.emg_imu)
        if args.save:
            with open(f"{args.save}_{c}.bin", "wb") as f:
                f.write(data)
        recordings.append(data)
        time.sleep(1.0)

    all_ok = True
    odr_hz, tol, src = ODR_HZ, 0.05, "nominal"
    if console:
        time.sleep(1.0)
        console.stop()
        log = "\n".join(console.lines)
        m = re.findall(r"FREQ_FINE=(-?\d+) -> actual ODR (\d+)\.(\d{3}) Hz", log)
        if m:
            ff, hz, mhz = m[-1]
            odr_hz, tol, src = int(hz) + int(mhz) / 1000, 0.005, f"from FREQ_FINE={ff}"
        overrun_warn = log.count("IMU FIFO overrun")
        stops = re.findall(r"IMU streaming stopped \((\d+) FIFO overruns\)", log)
        started = "via FIFO" in log
        res: list[bool] = []
        print("console:")
        check("FIFO mode active", started, "start log line found" if started
              else "no 'via FIFO' line (old firmware or console not captured)", res)
        check("no FIFO overruns", overrun_warn == 0 and all(s == "0" for s in stops) and len(stops) > 0,
              f"{overrun_warn} overrun warnings, stop lines report {stops}", res)
        check("actual ODR reported", bool(m), f"{odr_hz:.3f} Hz ({src})" if m
              else "no FREQ_FINE line, using nominal 480 Hz +/- 5 %", res)
        all_ok &= all(res)

    for c, data in enumerate(recordings, 1):
        print(f"cycle {c}/{len(recordings)}:")
        all_ok &= analyze(data, args.static, odr_hz, tol, src, args.emg_imu)

    print(f"RESULT: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
