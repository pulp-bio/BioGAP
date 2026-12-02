"""
Host test: SD media via SET_BOARD_CONFIG (52) on the nRF SD shield v2, with the
board-side read-back (CONFIG_SD_SESSION_VERIFY=y build).

Usage
-----
    python test_sd_medium.py --port COM5 --rtt-sn 802005784 [--duration 20]
        [--steps a,b,c,d,e]

Needs: SD card in the SD shield v2, firmware built with
CONFIG_SD_SESSION_VERIFY=y (logs "verify <file>: PASS/FAIL" over RTT after
each closed session). RTT is required (the verify result only exists there).
JLinkRTTLogger resets the board on attach: step d uses that as the reset.

Steps (EMG + IMU via 53/54; ultrasound last)
-------------------------------------------
a. [52,5,1] SD + BLE preview: reply [0x34,1,5], EMG + IMU --duration s,
   thinned preview over BLE, RTT verify PASS with EXG/IMU counts
b. [52,3,1] SD only: reply [0x34,1,3], start/stop over BLE, [43] during the
   stream answered over BLE (0x2B), no EXG/IMU packets over BLE, verify PASS
c. [52,1,1] BLE: reply [0x34,1,1], EMG + IMU 5 s over BLE, no new
   "SD session opened" in RTT
d. reset (RTT re-attach), no 52: EMG + IMU 5 s over BLE, no SD session
e. [52,5,1] + EMG + US + IMU (BioGUI armband preset, test_us_stream.py
   sequences) --duration s, verify PASS (WULPUS = 0xCC SD frames)
The run stops at the first failing step (a stopped stream is not recovered).
"""

from __future__ import annotations

import argparse
import os
import re
import sys
import time

import serial

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_imu_stream import (EMG_FS_HZ, EXG_SAMPLES_PER_PKT, ODR_HZ,  # noqa: E402
                             SAMPLES_PER_PKT, START_EMG_IMU, STOP_EMG_IMU, RttLog,
                             parse, wait_ready)
from test_medium import set_board_config  # noqa: E402

SET_BOARD_STATE = bytes([20, 1, 0])
VERIFY_TIMEOUT_S = 90.0


class LiveRtt(RttLog):
    """RttLog + reading the log file while the logger runs."""

    def __init__(self, sn: str):
        super().__init__(sn)
        self.mark = 0

    def read(self) -> list[str]:
        try:
            with open(self.path, encoding="utf-8", errors="replace") as f:
                return [ln.rstrip("\r\n") for ln in f]
        except OSError:
            return []

    def since_mark(self) -> list[str]:
        return self.read()[self.mark:]

    def set_mark(self) -> None:
        self.mark = len(self.read())

    def wait_for(self, pattern: str, timeout_s: float) -> list[str] | None:
        """Wait for a line matching pattern after the mark -> new lines, or None."""
        rx = re.compile(pattern)
        t_end = time.monotonic() + timeout_s
        while time.monotonic() < t_end:
            new = self.since_mark()
            if any(rx.search(ln) for ln in new):
                time.sleep(0.5)   # let the per-stream lines that follow arrive
                return self.since_mark()
            time.sleep(0.5)
        return None


def check(name: str, ok: bool, detail: str, res: list) -> None:
    res.append(ok)
    print(f"  [{'PASS' if ok else 'FAIL'}] {name}: {detail}", flush=True)


def clean(ln: str) -> str:
    return re.sub(r"\x1b\[[0-9;]*m|\[[0-9;]*m", "", ln)


def read_for(s: serial.Serial, seconds: float) -> bytes:
    data = bytearray()
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        data += s.read(65536)
    return bytes(data)


def emg_imu(s: serial.Serial, seconds: float, probe_43: bool = False) -> tuple[bytes, bool]:
    """EMG + IMU start/record/stop over BLE -> (bytes, 0x2B seen after [43] mid-stream)."""
    s.reset_input_buffer()
    s.write(START_EMG_IMU)
    s.flush()
    data = bytearray(read_for(s, seconds / 2))
    got_2b = False
    if probe_43:
        s.write(bytes([43]))
        s.flush()
        extra = read_for(s, 1.0)
        got_2b = 0x2B in extra
        data += extra
    data += read_for(s, seconds / 2 - (1.0 if probe_43 else 0.0))
    s.write(STOP_EMG_IMU)
    s.flush()
    data += read_for(s, 1.0)
    return bytes(data), got_2b


def verify_result(rtt: LiveRtt, res: list, exp: dict[str, float]) -> bool:
    """Wait for 'verify <file>: PASS|FAIL|ABORTED', print it, check counts."""
    lines = rtt.wait_for(r"verify \S+: (PASS|FAIL|ABORTED)", VERIFY_TIMEOUT_S)
    if lines is None:
        check("RTT verify line", False, f"none within {VERIFY_TIMEOUT_S:.0f} s", res)
        return False
    lines = [clean(ln) for ln in lines]
    for ln in lines:
        if any(k in ln for k in ("SD session opened", "SD session closed", "verify ", "  EXG", "  IMU",
                                 "  WULPUS", "  SENSE", "unparsed bytes", "Next session file")):
            print("    rtt| " + ln.split("> ", 1)[-1])
    final = [ln for ln in lines if re.search(r"verify \S+: (PASS|FAIL|ABORTED)", ln)][-1]
    check("RTT verify", "PASS" in final, final.split("> ", 1)[-1], res)
    for name, n_exp in exp.items():
        m = [re.search(rf"  {name}: (\d+) pkts.*gaps (\d+)", ln) for ln in lines]
        m = [x for x in m if x]
        if not m:
            check(f"SD {name} packets", False, "no line", res)
            continue
        n, gaps = int(m[-1].group(1)), int(m[-1].group(2))
        check(f"SD {name} packets", abs(n / n_exp - 1) < 0.10 and gaps == 0,
              f"{n} (expected ~{n_exp:.0f}), gaps {gaps}", res)
    return "PASS" in final


def sd_opened(lines: list[str]) -> list[str]:
    return [clean(ln).split("> ", 1)[-1] for ln in lines if "SD session opened" in ln]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", required=True)
    ap.add_argument("--rtt-sn", required=True)
    ap.add_argument("--duration", type=float, default=20.0)
    ap.add_argument("--steps", default="a,b,c,d,e")
    ap.add_argument("--preset", default=None, help="WULPUS preset for step e (default: BioGUI armband.json)")
    args = ap.parse_args()
    steps = args.steps.split(",")
    dur = args.duration
    exp_emg_imu = {"EXG": dur * EMG_FS_HZ / EXG_SAMPLES_PER_PKT, "IMU": dur * ODR_HZ / SAMPLES_PER_PKT}

    seqs, cfg = None, None
    if "e" in steps:
        import test_us_stream as us
        preset = args.preset or os.path.join(us.BIOGUI_DEFAULT, "presets", "wulpus_pro", "armband.json")
        cfg, seqs = us.load_biogui(us.BIOGUI_DEFAULT, preset)

    rtt = LiveRtt(args.rtt_sn)
    print(f"RTT log: {rtt.path}")
    old_logs: list[LiveRtt] = []
    all_ok = True
    s = serial.Serial(args.port, 115200, timeout=0.05)
    try:
        s.dtr, s.rts = True, True
        time.sleep(0.2)
        res: list[bool] = []
        t = wait_ready(s)
        check("board reachable over BLE", t >= 0, f"after {t:.1f} s", res)
        s.write(SET_BOARD_STATE)
        s.flush()
        time.sleep(0.3)
        s.reset_input_buffer()

        for step in steps:
            res = []
            rtt.set_mark()
            if step in ("a", "b"):
                medium = 5 if step == "a" else 3
                print(f"{step}. [52,{medium},1] {'SD + BLE preview' if step == 'a' else 'SD only'}, "
                      f"EMG + IMU {dur:.0f} s", flush=True)
                r = set_board_config(s, medium, 1)
                check("52 reply", r[:2] == (1, medium), f"{list(r[:2])} after {r[2]:.2f} s", res)
                if r[:2] != (1, medium):
                    all_ok = False
                    break
                data, got_2b = emg_imu(s, dur, probe_43=(step == "b"))
                icnt, _, _, _, ecnt, _, unparsed = parse(data)
                if step == "a":
                    check("BLE preview packets", len(ecnt) > 0 and len(icnt) > 0,
                          f"{len(ecnt)} EXG, {len(icnt)} IMU over BLE (full rate would be "
                          f"~{exp_emg_imu['EXG']:.0f}/{exp_emg_imu['IMU']:.0f})", res)
                else:
                    check("no data over BLE", len(ecnt) == 0 and len(icnt) == 0,
                          f"{len(ecnt)} EXG, {len(icnt)} IMU, {len(data)} B total", res)
                    check("[43] answered over BLE during SD-only stream", got_2b,
                          "0x2B seen" if got_2b else "no 0x2B", res)
                verify_result(rtt, res, exp_emg_imu)
            elif step == "c":
                print("c. [52,1,1] BLE, EMG + IMU 5 s: no new SD session", flush=True)
                r = set_board_config(s, 1, 1)
                check("52 reply", r[:2] == (1, 1), f"{list(r[:2])} after {r[2]:.2f} s", res)
                data, _ = emg_imu(s, 5.0)
                icnt, _, _, _, ecnt, _, _ = parse(data)
                check("EMG + IMU over BLE", len(ecnt) > 400 and len(icnt) > 80, f"{len(ecnt)} EXG, {len(icnt)} IMU", res)
                time.sleep(1.0)
                op = sd_opened(rtt.since_mark())
                check("no SD session opened", not op, op[0] if op else "none in RTT", res)
            elif step == "d":
                print("d. reset (RTT re-attach), no 52: EMG + IMU 5 s over BLE", flush=True)
                s.close()
                rtt.stop()
                old_logs.append(rtt)
                rtt = LiveRtt(args.rtt_sn)        # attach resets the board
                print(f"  RTT log: {rtt.path}")
                s = serial.Serial(args.port, 115200, timeout=0.05)
                s.dtr, s.rts = True, True
                time.sleep(0.2)
                t = wait_ready(s)
                check("board reachable over BLE", t >= 0, f"after {t:.1f} s", res)
                s.write(SET_BOARD_STATE)
                s.flush()
                time.sleep(0.3)
                rtt.set_mark()
                data, _ = emg_imu(s, 5.0)
                icnt, _, _, _, ecnt, _, _ = parse(data)
                check("EMG + IMU over BLE without 52", len(ecnt) > 400 and len(icnt) > 80,
                      f"{len(ecnt)} EXG, {len(icnt)} IMU", res)
                time.sleep(1.0)
                lines = rtt.read()      # read late: the logger flushes the file lazily
                boot = [clean(ln) for ln in lines if "LED Test on" in ln]
                check("board reset (boot line in new RTT log)", bool(boot),
                      boot[0].split("> ", 1)[-1] if boot else "none", res)
                op = sd_opened(lines)
                cfg52 = [ln for ln in lines if "SET_BOARD_CONFIG" in ln]
                check("no SD session, no 52 since boot", not op and not cfg52,
                      f"{len(op)} sessions, {len(cfg52)} SET_BOARD_CONFIG lines", res)
            elif step == "e":
                import test_us_stream as us
                print(f"e. [52,5,1] + EMG + US + IMU {dur:.0f} s (armband)", flush=True)
                r = set_board_config(s, 5, 1)
                check("52 reply", r[:2] == (1, 5), f"{list(r[:2])} after {r[2]:.2f} s", res)
                if r[:2] != (1, 5):
                    all_ok = False
                    break
                start, stop = seqs["emg-us-imu"]
                start = start[2:]                   # drop test_us_stream's [52,1,1], 0.1
                s.reset_input_buffer()
                chunks = []
                t0 = time.monotonic()
                us.send_seq(s, start)
                t_end = time.monotonic() + dur
                while time.monotonic() < t_end:
                    c = s.read(65536)
                    if c:
                        chunks.append((time.monotonic() - t0, c))
                t_stop = time.monotonic() - t0
                us.send_seq(s, stop)
                t_end = time.monotonic() + 1.5
                while time.monotonic() < t_end:
                    c = s.read(65536)
                    if c:
                        chunks.append((time.monotonic() - t0, c))
                usp, n_exg, n_imu, unparsed, _, nbytes = us.parse(chunks)
                last = max((t for t, _, _ in usp if t <= t_stop), default=0.0)
                check("BLE preview: US / EMG / IMU", len(usp) > 0 and n_exg > 0 and n_imu > 0,
                      f"{len(usp)} US chunks (last at {last:.1f} of {t_stop:.1f} s), {n_exg} EXG, "
                      f"{n_imu} IMU, unparsed {unparsed} B", res)
                frame_hz = 1e6 / cfg.meas_period
                verify_result(rtt, res, {**exp_emg_imu, "WULPUS": dur * frame_hz})
            ok = all(res)
            all_ok &= ok
            if not ok:
                print(f"  step {step} FAILED: stopping (no recovery attempted)")
                break
            time.sleep(1.0)

        # leave the board on BLE
        r = set_board_config(s, 1, 1)
        print(f"final [52,1,1] -> {list(r[:2])}")
    finally:
        s.close()
        time.sleep(1.0)
        rtt.stop()
        print(f"RTT logs: {[r.path for r in old_logs + [rtt]]}; files/sessions:")
        for ln in [ln for r in old_logs + [rtt] for ln in r.lines]:
            if any(k in ln for k in ("[FILE]", "Next session file", "SD session opened", "SD session closed",
                                     "verify ")):
                print("  " + clean(ln))
        print("last 15 RTT lines:")
        for ln in rtt.lines[-15:]:
            print("  " + clean(ln))

    print(f"RESULT: {'PASS' if all_ok else 'FAIL'}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
