#!/usr/bin/env python3
"""Compare the Gazebo plant with the SIL plant: same firmware, same START time, two physics engines.

Runs Gazebo headless (gz sim -s, faster than real time) with the firmware plugin logging
gz_truth.csv, runs rip_sil with START at the same time, and compares the two runs:
  * catch time (first |alpha| < catch angle with the bridge on)    difference < 30 ms
  * both end balanced: RUN, |alpha| < 2 deg, |theta| < 5 deg
  * theta / alpha difference over the swing-up                    reported

Expects the plugin built (gazebo/run.sh --check does it) and the host build (build/host/rip_sil).

Usage
  python3 gazebo/check_vs_sil.py [--t-end 8] [--start 1.0]
"""
from __future__ import annotations

import argparse
import math
import os
import re
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
from rip_sim.params import CTRL  # noqa: E402

WORLD = ROOT / "gazebo/worlds/rotary_pendulum.sdf"
RIP_SIL = ROOT / "build/host/rip_sil"


def load(path: Path) -> dict:
    d = np.genfromtxt(path, delimiter=",", names=True)
    return {k: d[k] for k in d.dtype.names}


def catch_time(d: dict) -> float | None:
    idx = np.where((d["bridge"] > 0) & (np.abs(d["alpha"]) < CTRL.alpha_catch))[0]
    return float(d["t"][idx[0]]) if len(idx) else None


def run_gazebo(world_src: Path, t_end: float, start: float, out: Path) -> None:
    text = world_src.read_text()
    step = float(re.search(r"<max_step_size>([0-9.eE+-]+)</max_step_size>", text).group(1))
    # as fast as possible, START at the requested time
    text = re.sub(r"<real_time_factor>[^<]*</real_time_factor>", "<real_time_factor>0</real_time_factor>", text)
    text = re.sub(r"<real_time_update_rate>[^<]*</real_time_update_rate>",
                  "<real_time_update_rate>0</real_time_update_rate>", text)
    text = re.sub(r"<start_delay>[^<]*</start_delay>", f"<start_delay>{start}</start_delay>", text)
    world = out / "world.sdf"
    world.write_text(text)
    env = dict(os.environ, RIP_GZ_LOG_DIR=str(out))
    env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = f"{ROOT / 'build/gazebo'}:{env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', '')}"
    env["GZ_SIM_RESOURCE_PATH"] = f"{ROOT / 'gazebo/models'}:{env.get('GZ_SIM_RESOURCE_PATH', '')}"
    n = int(round(t_end / step))
    subprocess.run(["gz", "sim", "-s", "-r", "-v", "1", "--iterations", str(n), str(world)],
                   env=env, check=True, timeout=600, stdout=subprocess.DEVNULL)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--t-end", type=float, default=8.0)
    ap.add_argument("--start", type=float, default=1.0)
    args = ap.parse_args()
    if not RIP_SIL.exists():
        print(f"{RIP_SIL.relative_to(ROOT)} missing: cmake -S host -B build/host && cmake --build build/host")
        return 2

    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp)
        run_gazebo(WORLD, args.t_end, args.start, out)
        subprocess.run([str(RIP_SIL), "--t-end", str(args.t_end), "--start", str(args.start),
                        "--uart", str(out / "sil_uart.bin"), "--truth", str(out / "sil_truth.csv")],
                       check=True, stdout=subprocess.DEVNULL)
        g, s = load(out / "gz_truth.csv"), load(out / "sil_truth.csv")

    n = min(len(g["t"]), len(s["t"]))
    ok = True
    print(f"{'':8s} {'catch [s]':>10s} {'final theta':>12s} {'final alpha':>12s} {'max|theta|':>11s} {'max|V|':>7s}")
    for name, d in (("gazebo", g), ("sil", s)):
        c = catch_time(d)
        print(f"{name:8s} {c if c else float('nan'):10.3f} {math.degrees(d['theta'][-1]):11.2f}° "
              f"{math.degrees(d['alpha'][-1]):11.2f}° {math.degrees(np.abs(d['theta']).max()):10.1f}° "
              f"{np.abs(d['V']).max():6.2f}V")
        balanced = (d["bridge"][-1] > 0 and abs(d["alpha"][-1]) < math.radians(2)
                    and abs(d["theta"][-1]) < math.radians(5))
        if c is None or not balanced:
            print(f"  FAIL: {name} does not end balanced")
            ok = False
    cg, cs = catch_time(g), catch_time(s)
    if cg is not None and cs is not None:
        dc = abs(cg - cs)
        print(f"catch time difference: {dc * 1e3:.1f} ms (limit 30 ms)")
        ok &= dc < 0.030
        m = g["t"][:n] < min(cg, cs)
        dth = np.abs(g["theta"][:n] - s["theta"][:n])[m].max()
        dal = np.abs((g["alpha"][:n] - s["alpha"][:n] + np.pi) % (2 * np.pi) - np.pi)[m].max()
        print(f"swing-up, max difference: theta {math.degrees(dth):.2f}°, alpha {math.degrees(dal):.2f}°")
    print("OVERALL:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
