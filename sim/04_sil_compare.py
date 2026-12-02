#!/usr/bin/env python3
"""STEP 4 - Verify the FIRMWARE C code against the Python design.

Part A - back-to-back test (controller level)
    The Python simulation records the measured angles at every tick. The same
    sequence is fed to the C controller (build/host/rip_ctrl_replay) and the
    output voltages are compared sample by sample. Proves that
    firmware/App/control/rip_controller.c == sim/rip_sim/controller.py.

Part B - closed-loop software-in-the-loop (system level)
    build/host/rip_sil runs the complete, unmodified firmware (app, FSM,
    safety, drivers, telemetry, command line, LCD) with a simulated BSP
    against the nonlinear plant. The START button is pressed at t = 0.5 s,
    telemetry is decoded with the same decoder as the live serial monitor.
    The swing-up is bang-bang (sign of dalpha*cos(alpha)), so tiny differences
    (PWM resolution 3.3 mV, float vs double) shift individual switching
    instants; the check is therefore on behaviour: catch time, faults,
    steady-state accuracy.

Outputs: sim/out/sil/{fig_sil_vs_python.png, fig_back_to_back.png, sil_metrics.txt}
"""
from __future__ import annotations

import argparse
import math
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from rip_sim.model import linear_model, lqr  # noqa: E402
from rip_sim.params import PLANT, PRESETS, Scenario  # noqa: E402
from rip_sim.plots import plot_run  # noqa: E402
from rip_sim.simulate import simulate  # noqa: E402
from rip_sim.telemetry import APP_STATES, decode_stream, fault_names  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build" / "host"

# command-line overrides that turn the firmware defaults into each preset
PRESET_OVERRIDES = {
    "original": ["pfl=0", "amax=20", "theta_lim_deg=35", "ktheta=10", "komega=2"],
    "improved": ["pfl=1", "amax=14", "theta_lim_deg=25", "ktheta=60", "komega=15"],
}


def build():
    if not (BUILD / "build.ninja").exists() and not (BUILD / "Makefile").exists():
        subprocess.run(["cmake", "-S", str(ROOT / "host"), "-B", str(BUILD)], check=True)
    subprocess.run(["cmake", "--build", str(BUILD), "--target", "rip_sil", "rip_ctrl_replay"], check=True)


def firmware_preset() -> str:
    hdr = (ROOT / "firmware/App/config/rip_params_autogen.h").read_text()
    return re.search(r'RIP_PRESET_NAME\s+"(\w+)"', hdr).group(1)


def gain(cp):
    A, B = linear_model(PLANT)
    return lqr(A, B, np.array(cp.Q), cp.R)[0].ravel()


# ------------------------------------------------------------------ Part A
def back_to_back(preset: str, out: Path, t_end: float):
    cp = PRESETS[preset]
    ref = simulate(PLANT, cp, gain(cp), Scenario(t_end=t_end, t_start_ctrl=0.2))
    lines = [f"{th:.9g},{al:.9g},{int(en)}" for th, al, en in
             zip(ref["theta_m"], ref["alpha_m_unwrapped"], ref["enabled"])]
    res = subprocess.run([str(BUILD / "rip_ctrl_replay"), *PRESET_OVERRIDES[preset]],
                         input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    c = np.array([[float(v) for v in ln.split(",")] for ln in res.stdout.strip().splitlines()])
    v_c, mode_c, e_c = c[:, 0], c[:, 1], c[:, 2]
    dv = np.abs(v_c - ref["V"])
    n_bad = int(np.sum(dv > 0.01))
    mode_mis = int(np.sum(mode_c != ref["mode"]))
    de = float(np.max(np.abs(e_c - ref["E"])))
    ok = (n_bad <= max(2, len(dv) // 1000)) and mode_mis == 0 and de < 1e-4

    fig, ax = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True)
    ax[0].plot(ref["t"], ref["V"], color="#1f5fa8", lw=1.6, label="Python reference")
    ax[0].plot(ref["t"], v_c, "--", color="#c2410c", lw=1.0, label="firmware C (rip_ctrl_replay)")
    ax[0].set_ylabel("V [V]")
    ax[0].legend(fontsize=8, loc="upper right")
    ax[1].semilogy(ref["t"], np.maximum(dv, 1e-9), color="#4b5563", lw=0.8)
    ax[1].axhline(0.01, color="#b91c1c", lw=0.8)
    ax[1].set_ylabel("|V_C − V_Py| [V]")
    ax[1].set_xlabel("t [s]")
    ax[0].set_title(f"Back-to-back test, preset '{preset}': same inputs -> same outputs")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out / f"fig_back_to_back_{preset}.png", dpi=130)
    plt.close(fig)
    return ok, (f"[A] back-to-back '{preset}': {len(dv)} ticks, median |dV| {np.median(dv):.1e} V, max |dV| {np.max(dv):.1e} V, "
                f"samples |dV|>10 mV: {n_bad}, mode mismatches: {mode_mis}, max|dE| {de:.1e} J -> "
                f"{'PASS' if ok else 'FAIL'}")


# ------------------------------------------------------------------ Part B
def closed_loop(out: Path, t_end: float):
    uart, truth = out / "uart.bin", out / "truth.csv"
    cmd = [str(BUILD / "rip_sil"), "--t-end", str(t_end), "--start", "0.5",
           "--cmd", "0.1:tlm 1", "--cmd", f"{t_end - 0.5}:status",
           "--uart", str(uart), "--truth", str(truth)]
    print("$", " ".join(cmd))
    print(subprocess.run(cmd, check=True, capture_output=True, text=True).stdout)

    smp, texts, crc_err = decode_stream(uart.read_bytes())
    print("firmware UART text:")
    for t in texts:
        print("  >", t.strip())

    tr = np.genfromtxt(truth, delimiter=",", names=True)
    run_idx = np.flatnonzero(smp["app_state"] == 2)
    if len(run_idx) == 0:
        return False, "[B] firmware never entered RUN -> FAIL"
    # telemetry tick k+1 belongs to plant row k (tick counter starts at 1)
    t_start = smp["t"][run_idx[0]] - 1e-3
    preset = firmware_preset()
    cp = PRESETS[preset]
    ref = simulate(PLANT, cp, gain(cp), Scenario(t_end=t_end, t_start_ctrl=t_start))

    n = min(len(tr["t"]), len(smp["t"]))
    mode = np.where(smp["app_state"][:n] == 2, smp["mode"][:n], -1)
    fw = {"t": tr["t"][:n], "theta": tr["theta"][:n], "alpha": tr["alpha"][:n], "V": tr["V"][:n],
          "i": tr["i"][:n], "E": smp["E"][:n], "mode": mode, "metrics": {}}

    def first_balance(m_arr, t_arr):
        k = np.flatnonzero(m_arr == 1)
        return t_arr[k[0]] if len(k) else float("nan")

    tc_fw = first_balance(fw["mode"], fw["t"]) - t_start
    tc_py = first_balance(ref["mode"], ref["t"]) - t_start
    tail = fw["t"] >= t_end - 2.0
    a_ss = math.degrees(np.max(np.abs(fw["alpha"][tail])))
    th_max = math.degrees(np.max(np.abs(fw["theta"])))
    final = APP_STATES[int(smp["app_state"][-1])]
    faults = int(np.max(smp["faults"]))
    ok = (abs(tc_fw - tc_py) < 0.05 and final == "RUN" and faults == 0 and crc_err == 0
          and a_ss < 0.2 and th_max < 45.0)
    plot_run(fw, cp, f"SIL: complete firmware (solid) vs Python design (dashed), preset '{preset}'",
             str(out / "fig_sil_vs_python.png"), overlay=ref, overlay_label="Python reference",
             main_label="firmware (SIL)")
    txt = "\n".join([
        f"[B] closed-loop SIL, preset '{preset}'",
        f"    controller start (button 0.5 s + debounce + arming): {t_start:.3f} s",
        f"    catch time firmware / Python : {tc_fw:.3f} / {tc_py:.3f} s",
        f"    max |theta| firmware         : {th_max:.2f} deg (trip 45)",
        f"    max |V| firmware / Python    : {np.max(np.abs(fw['V'])):.2f} / {np.max(np.abs(ref['V'])):.2f} V",
        f"    steady |alpha| firmware      : {a_ss:.3f} deg",
        f"    final state, faults          : {final}, {fault_names(faults)}",
        f"    telemetry frames / CRC errors: {len(smp['t'])} / {crc_err}",
        f"    -> {'PASS' if ok else 'FAIL'}",
    ])
    return ok, txt


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out" / "sil"))
    ap.add_argument("--t-end", type=float, default=10.0)
    ap.add_argument("--no-build", action="store_true")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    if not args.no_build:
        build()

    results = [back_to_back(p, out, 6.0) for p in PRESETS]
    results.append(closed_loop(out, args.t_end))
    report = "\n".join(r[1] for r in results)
    ok = all(r[0] for r in results)
    report += "\nOVERALL: " + ("PASS - firmware implements the verified design" if ok else "FAIL")
    print(report)
    (out / "sil_metrics.txt").write_text(report + "\n")
    print(f"figures in {out}/")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
