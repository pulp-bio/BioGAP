"""
Host test: WULPUS PRO ultrasound streaming over the BLE dongle, no BioGUI GUI.

Usage
-----
    python test_us_stream.py --port COM5 [--rtt-sn 802005784]
        [--preset <biogui>/presets/wulpus_pro/armband.json]
        [--modes us,us-imu,emg-us-imu] [--duration 20]

Config / sequences come from BioGUI itself (not reimplemented):
- preset JSON -> WulpusConfigWidget._apply_config_dict() -> get_current_config()
  (same path as the gear dialog), packages via get_restart_package() /
  get_conf_package()
- us:          interface_biogapultra_wulpus_pro.py startSeq/stopSeq layout
- us-imu:      interface_biogapultra_wulpus_pro_imu._build_start/stop_seq()
- emg-us-imu:  interface_biogapultra_emg_wulpus_pro_imu._build_start/stop_seq()
  (ADS default config)
- each start sequence is preceded by [52, 1, 1] + 0.1 s, as the new BioGUI
  (feat/BioGAP-packet-restructure-medium) does for the BLE medium
- send like biogui/data_sources/serial.py: bytes written one by one, only
  float items are delays

Checks per mode (exit code 0 = all PASS)
----------------------------------------
- US chunks 0x10..0x13 (211 B) arrive, in order, 4 per frame
- US frame counter: no gaps
- US frame rate ~ 1e6 / meas_period (+/- 10 %)
- no stall: no gap > 1 s between US chunks (the known "US stops at random"
  issue); the run stops at the first failing mode
- us-imu / emg-us-imu: IMU (0x56, 236 B) and EMG (0x55, 211 B) also arrive
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np
import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_imu_stream import RttLog, wait_ready  # noqa: E402

BIOGUI_DEFAULT = r"C:/Users/giusy/OneDrive/Desktop/biogui"
US_HDRS, US_PKT = (0x10, 0x11, 0x12, 0x13), 211
EXG_HDR, EXG_TRL, EXG_PKT = 0x55, 0xAA, 211
IMU_HDR, IMU_TRL, IMU_PKT = 0x56, 0x57, 236
SET_BOARD_STATE = bytes([20, 1, 0])
STALL_S = 1.0


def load_biogui(biogui_root: str, preset: str):
    """-> (wulpus cfg, {mode: (startSeq, stopSeq)}) built by BioGUI code."""
    os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
    sys.path.insert(0, biogui_root)
    from PySide6.QtWidgets import QApplication

    _app = QApplication.instance() or QApplication([])
    from biogui.platforms.biogapultra.biogapultra_ads import ads_config
    from biogui.platforms.biogapultra.biogapultra_exg_wulpus_pro import (
        interface_biogapultra_emg_wulpus_pro_imu as emg_us_imu,
    )
    from biogui.platforms.biogapultra.biogapultra_wulpus_pro import (
        interface_biogapultra_wulpus_pro_imu as us_imu,
    )
    from biogui.platforms.biogapultra.connectivity_commands import (
        START_WULPUS_STREAMING,
        STOP_WULPUS_STREAMING,
    )
    from biogui.platforms.wulpus_pro.wulpus_pro_config_widget import WulpusConfigWidget

    w = WulpusConfigWidget()
    with open(preset, "r") as f:
        w._apply_config_dict(json.load(f))
    cfg = w.get_current_config()

    # standalone interface: module-level startSeq/stopSeq of the same layout
    us_start = [bytes([START_WULPUS_STREAMING]), 0.5, cfg.get_restart_package(), cfg.get_conf_package()]
    us_stop = [bytes([STOP_WULPUS_STREAMING]), 1, cfg.get_restart_package()]
    seqs = {
        "us": (us_start, us_stop),
        "us-imu": (us_imu._build_start_seq(cfg), us_imu._build_stop_seq(cfg)),
        "emg-us-imu": (emg_us_imu._build_start_seq(cfg, ads_config.DEFAULT_CONFIG),
                       emg_us_imu._build_stop_seq(cfg)),
    }
    medium = [bytes([52, 1, 1]), 0.1]
    return cfg, {k: (medium + a, b) for k, (a, b) in seqs.items()}


def send_seq(s: serial.Serial, seq) -> None:
    for c in seq:
        if isinstance(c, (bytes, bytearray)):
            s.write(c)
            s.flush()
        elif isinstance(c, float):
            time.sleep(c)


def parse(chunks: list[tuple[float, bytes]]):
    """-> dict with US chunk (t, hdr, frame cnt), EMG/IMU counts, unparsed bytes."""
    data = b"".join(c for _, c in chunks)
    # arrival time per byte offset (time of the read that delivered it)
    ends = np.cumsum([len(c) for _, c in chunks])
    times = np.array([t for t, _ in chunks])
    us, n_exg, n_imu, unparsed, reply, i, n = [], 0, 0, 0, None, 0, len(data)
    while i < n:
        b = data[i]
        if b in US_HDRS and i + US_PKT <= n:
            t = times[np.searchsorted(ends, i, side="right")]
            us.append((t, b, int.from_bytes(data[i + 1:i + 3], "little")))
            i += US_PKT
        elif b == EXG_HDR and i + EXG_PKT <= n and data[i + EXG_PKT - 1] == EXG_TRL:
            n_exg += 1
            i += EXG_PKT
        elif b == IMU_HDR and i + IMU_PKT <= n and data[i + IMU_PKT - 1] == IMU_TRL:
            n_imu += 1
            i += IMU_PKT
        elif b == 0x34 and i + 3 <= n and reply is None:
            reply = tuple(data[i:i + 3])
            i += 3
        else:
            unparsed += 1
            i += 1
    return us, n_exg, n_imu, unparsed, reply, len(data)


def check(name: str, ok: bool, detail: str, res: list) -> None:
    res.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def run_mode(s: serial.Serial, mode: str, start, stop, duration: float, frame_hz: float) -> bool:
    s.reset_input_buffer()
    chunks: list[tuple[float, bytes]] = []
    t0 = time.monotonic()
    send_seq(s, start)
    t_end = time.monotonic() + duration
    while time.monotonic() < t_end:
        c = s.read(65536)
        if c:
            chunks.append((time.monotonic() - t0, c))
    t_stop = time.monotonic() - t0
    send_seq(s, stop)
    t_end = time.monotonic() + 1.5
    while time.monotonic() < t_end:
        c = s.read(65536)
        if c:
            chunks.append((time.monotonic() - t0, c))

    us, n_exg, n_imu, unparsed, reply, nbytes = parse(chunks)
    res: list[bool] = []
    print(f"  [info] {nbytes} B, 52 reply {list(reply) if reply else None}, unparsed {unparsed} B")
    check("US chunks (0x10-0x13, 211 B)", len(us) > 8, f"{len(us)} chunks", res)
    if len(us) > 8:
        hdrs = [h for _, h, _ in us]
        order_err = sum(1 for a, b in zip(hdrs, hdrs[1:]) if b != (0x10 if a == 0x13 else a + 1))
        check("chunk order 10,11,12,13", order_err == 0, f"{order_err} order breaks", res)
        fr = [(t, c) for t, h, c in us if h == 0x10]
        cnt = np.array([c for _, c in fr])
        gaps = int(((np.diff(cnt) % 65536) != 1).sum()) if len(cnt) > 1 else 0
        check("frame counter", gaps == 0, f"{len(fr)} frames, {gaps} gaps (first {cnt[0]}, last {cnt[-1]})", res)
        t_us = np.array([t for t, _, _ in us])
        in_win = [t for t, _ in fr if t <= t_stop]
        rate = (len(in_win) - 1) / (in_win[-1] - in_win[0]) if len(in_win) > 2 else 0.0
        check("frame rate", abs(rate / frame_hz - 1) < 0.10, f"{rate:.1f} Hz (expected {frame_hz:.1f})", res)
        dt = np.diff(t_us[t_us <= t_stop])
        stall = float(dt.max()) if len(dt) else 0.0
        last = float(t_us[t_us <= t_stop][-1]) if (t_us <= t_stop).any() else 0.0
        ok = stall < STALL_S and (t_stop - last) < STALL_S
        check("no US stall", ok, f"max gap {stall:.2f} s, first chunk {t_us[0]:.2f} s, "
              f"last chunk {last:.2f} s of {t_stop:.2f} s", res)
    if mode != "us":
        check("IMU packets (0x56)", n_imu > 0, f"{n_imu}", res)
    if mode == "emg-us-imu":
        check("EMG packets (0x55)", n_exg > 0, f"{n_exg}", res)
    return all(res)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--rtt-sn")
    ap.add_argument("--biogui", default=BIOGUI_DEFAULT)
    ap.add_argument("--preset", default=os.path.join(BIOGUI_DEFAULT, "presets", "wulpus_pro", "armband.json"))
    ap.add_argument("--modes", default="us,us-imu,emg-us-imu")
    ap.add_argument("--duration", type=float, default=20.0)
    args = ap.parse_args()

    cfg, seqs = load_biogui(args.biogui, args.preset)
    frame_hz = 1e6 / cfg.meas_period
    print(f"preset {os.path.basename(args.preset)}: meas_period {cfg.meas_period} us "
          f"({frame_hz:.1f} frames/s), {cfg.num_txrx_configs} tx/rx configs")

    rtt = RttLog(args.rtt_sn) if args.rtt_sn else None
    all_ok = True
    with serial.Serial(args.port, 115200, timeout=0.05) as s:
        s.dtr, s.rts = True, True
        time.sleep(0.2)
        t = wait_ready(s)
        print(f"board reachable over BLE after {t:.1f} s" if t >= 0 else "board NOT reachable")
        s.write(SET_BOARD_STATE)
        s.flush()
        time.sleep(0.2)
        for mode in args.modes.split(","):
            start, stop = seqs[mode]
            print(f"mode {mode}: {args.duration:.0f} s, start {[list(c)[:8] if isinstance(c, bytes) else c for c in start]}",
                  flush=True)
            ok = run_mode(s, mode, start, stop, args.duration, frame_hz)
            all_ok &= ok
            if not ok:
                print(f"  mode {mode} FAILED: stopping (no recovery attempted)")
                break
            time.sleep(2.0)

    if rtt:
        time.sleep(1.0)
        rtt.stop()
        print(f"RTT log: {rtt.path} ({len(rtt.lines)} lines); last 25:")
        for ln in rtt.lines[-25:]:
            print("  " + ln)

    print(f"RESULT: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
