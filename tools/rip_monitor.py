#!/usr/bin/env python3
"""Live serial monitor for the real hardware (same protocol as the SIL).

  * decodes telemetry frames (sim/rip_sim/telemetry.py), logs them to CSV
  * prints firmware text replies
  * lines typed on the keyboard are sent as commands (start, stop, set ke 1200, ...)
  * --plot shows alpha, theta and V of the last 5 s

Usage
  python3 tools/rip_monitor.py --port /dev/ttyUSB0 [--baud 921600] [--plot] [--csv log.csv]
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
import threading
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))

from rip_sim.telemetry import (APP_STATES, CTRL_MODES, SAMPLE_FIELDS, SAMPLE_FMT,  # noqa: E402
                               TYPE_SAMPLE, TYPE_TEXT, FrameDecoder, decode_sample, fault_names)
import struct  # noqa: E402

SAMPLE_LEN = struct.calcsize(SAMPLE_FMT)
TEXT_CHUNK = 200  # TLM_MAX_PAYLOAD: a full TEXT frame means the reply continues in the next one

try:
    import serial  # pyserial
except ImportError:  # pragma: no cover
    sys.exit("pip install pyserial")


def reader(ser, args, hist, stop):
    dec = FrameDecoder()
    f = open(args.csv, "w", newline="") if args.csv else None
    w = csv.writer(f) if f else None
    if w:
        w.writerow(SAMPLE_FIELDS)
    last_print = 0.0
    in_text = False  # inside a reply split over several TEXT frames
    try:
        while not stop.is_set():
            data = ser.read(4096)
            if not data:
                continue
            for typ, payload in dec.feed(data):
                if typ == TYPE_TEXT:
                    text = payload.decode("ascii", "replace")
                    print(text if in_text else "\n< " + text, end="", flush=True)
                    in_text = len(payload) == TEXT_CHUNK
                    if not in_text and not text.endswith("\n"):
                        print(flush=True)  # keep the reply: the status line starts with '\r'
                elif typ == TYPE_SAMPLE and len(payload) == SAMPLE_LEN:
                    s = decode_sample(payload)
                    hist.append(s)
                    if w:
                        w.writerow([s[k] for k in SAMPLE_FIELDS])
                    now = time.time()
                    if not args.plot and not in_text and now - last_print > 0.2:
                        last_print = now
                        print(f"\r{APP_STATES.get(s['app_state'], '?'):6} "
                              f"{CTRL_MODES.get(s['mode'], '?'):8} "
                              f"theta={math.degrees(s['theta']):7.2f} alpha={math.degrees(s['alpha']):8.2f} "
                              f"V={s['V']:6.2f} I={s['i']:5.2f} exec={s['exec_us']:4}us "
                              f"faults={fault_names(s['faults']):12} crc_err={dec.crc_errors}",
                              end="", flush=True)
    except serial.SerialException as e:  # USB adapter unplugged
        print(f"\nserial error: {e}", file=sys.stderr)
        stop.set()
    finally:
        if f:
            f.close()


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--csv", default="")
    ap.add_argument("--plot", action="store_true")
    args = ap.parse_args()

    ser = serial.Serial(args.port, args.baud, timeout=0.05)
    hist: deque = deque(maxlen=5000)
    stop = threading.Event()
    th = threading.Thread(target=reader, args=(ser, args, hist, stop), daemon=True)
    th.start()

    def keyboard():
        for line in sys.stdin:
            ser.write(line.strip().encode() + b"\n")

    threading.Thread(target=keyboard, daemon=True).start()
    print("connected - type commands (help, start, stop, status, set <name> <value>), Ctrl+C to quit")
    try:
        if args.plot:
            import matplotlib.pyplot as plt
            from matplotlib.animation import FuncAnimation

            fig, ax = plt.subplots(3, 1, sharex=True, figsize=(9, 7))
            lines = [a.plot([], [])[0] for a in ax]
            for a, lab in zip(ax, ("α [deg]", "θ [deg]", "V [V]")):
                a.set_ylabel(lab)
                a.grid(alpha=0.3)
            ax[0].set_ylim(-190, 190)
            ax[1].set_ylim(-50, 50)
            ax[2].set_ylim(-13, 13)

            def update(_):
                if not hist:
                    return lines
                data = list(hist)
                t = [d["tick"] * 1e-3 for d in data]
                lines[0].set_data(t, [math.degrees(d["alpha"]) for d in data])
                lines[1].set_data(t, [math.degrees(d["theta"]) for d in data])
                lines[2].set_data(t, [d["V"] for d in data])
                for a in ax:
                    a.set_xlim(t[0], t[-1] + 1e-3)
                return lines

            _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)  # noqa: F841
            plt.show()
        else:
            while not stop.is_set():
                time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    stop.set()
    th.join(timeout=1)
    ser.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
