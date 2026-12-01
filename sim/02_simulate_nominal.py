#!/usr/bin/env python3
"""STEP 2 - Nonlinear closed-loop simulation.

  * starts with the pendulum hanging at rest (alpha = pi)
  * swing-up by energy control -> LQR catch at |alpha| < 20 deg
  * a second run applies a "tap" on the pendulum during balance (disturbance rejection)

Outputs (sim/out/):
  fig_4_1_swingup_balance.png    main result
  fig_balance_zoom.png           steady-state balance, quantisation effects
  fig_4_3_disturbance.png        response to a 20 ms torque pulse on the pendulum 
  sim_nominal.csv                time series 
  metrics_nominal.txt            
"""
from __future__ import annotations

import argparse
import csv
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from rip_sim.model import linear_model, lqr  # noqa: E402
from rip_sim.params import DEFAULT_PRESET, PLANT, PRESETS, Scenario  # noqa: E402
from rip_sim.plots import plot_balance_zoom, plot_run  # noqa: E402
from rip_sim.simulate import simulate  # noqa: E402


THESIS = {
    "improved": {
        "t_catch": (2.48, "s", "swing-up time (until |alpha| < 20 deg)"),
        "theta_max_swingup_deg": (27.5, "deg", "max |theta| during swing-up"),
        "theta_max_after_catch_deg": (9.3, "deg", "max |theta| after catch"),
        "arm_settle_s": (0.87, "s", "arm back to centre (|theta| < 2 deg)"),
        "V_max": (7.3, "V", "max |V|"),
        "I_max": (1.9, "A", "max |i|"),
        "alpha_ss_max_deg": (0.07, "deg", "steady-state |alpha|"),
    },
    "original": {
        "t_catch": (1.95, "s", "swing-up time (until |alpha| < 20 deg)"),
        "theta_max_swingup_deg": (36.0, "deg", "max |theta| during swing-up"),
        "theta_max_after_catch_deg": (26.0, "deg", "max |theta| after catch"),
        "arm_settle_s": (2.0, "s", "arm back to centre (|theta| < 2 deg)"),
        "V_max": (7.6, "V", "max |V|"),
        "I_max": (2.0, "A", "max |i|"),
        "alpha_ss_max_deg": (0.03, "deg", "steady-state |alpha|"),
    },
}
REQUIREMENT = {"t_catch": ("<", 5.0), "alpha_ss_max_deg": ("<", 2.0), "theta_max_deg": ("<", 45.0)}


def save_csv(log, path):
    keys = ["t", "theta", "alpha", "dtheta", "dalpha", "theta_m", "alpha_m", "dtheta_est", "dalpha_est",
            "V", "i", "E", "mode", "acc_ref", "braking"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(keys)
        for row in zip(*(log[k] for k in keys)):
            w.writerow([f"{v:.6g}" for v in row])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out"))
    ap.add_argument("--t-end", type=float, default=10.0)
    ap.add_argument("--preset", choices=sorted(PRESETS), default=DEFAULT_PRESET)
    args = ap.parse_args()
    CTRL = PRESETS[args.preset]
    tag = "" if args.preset == DEFAULT_PRESET else f"_{args.preset}"
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    A, B = linear_model(PLANT)
    K = lqr(A, B, np.array(CTRL.Q), CTRL.R)[0].ravel()

    log = simulate(PLANT, CTRL, K, Scenario(t_end=args.t_end))
    m = log["metrics"]
    plot_run(log, CTRL, f"Swing-up + LQR balance [{args.preset}] (nonlinear model, Ts = 1 ms, 8192 cpr)",
             str(out / f"fig_4_1_swingup_balance{tag}.png"))
    plot_balance_zoom(log, str(out / f"fig_balance_zoom{tag}.png"), t_from=args.t_end - 2.0)
    save_csv(log, out / f"sim_nominal{tag}.csv")

    lines = [f"{'metric':<28}{'simulated':>11}{'thesis':>9}  unit  note", "-" * 78]
    for k, (ref, unit, note) in THESIS[args.preset].items():
        v = m.get(k, float("nan"))
        dev = (v - ref) / ref * 100 if ref else 0.0
        lines.append(f"{k:<28}{v:>11.3f}{ref:>9.2f}  {unit:<4}  {note} ({dev:+.0f}%)")
    lines.append("-" * 78)
    lines.append("Requirements (Table 3.1):")
    for k, (op, lim) in REQUIREMENT.items():
        v = m[k]
        ok = v < lim
        lines.append(f"  {k:<26} {v:8.3f} {op} {lim:<6} -> {'PASS' if ok else 'FAIL'}")
    report = "\n".join(lines)
    print(report)
    (out / f"metrics_nominal{tag}.txt").write_text(report + "\n")

    # Disturbance rejection: 20 ms torque pulse on the pendulum at t = 6 s
    tq = 0.02  # N m  (~ a light finger tap)
    sc = Scenario(t_end=args.t_end, disturbance=[(6.0, 0.02, tq)])
    log_d = simulate(PLANT, CTRL, K, sc)
    plot_run(log_d, CTRL, f"Disturbance rejection: {tq*1e3:.0f} mN·m × 20 ms tap on the pendulum at t = 6 s",
             str(out / f"fig_4_3_disturbance{tag}.png"))
    k6 = log_d["t"] >= 6.0
    print(f"\nDisturbance: max |alpha| after tap = {math.degrees(np.max(np.abs(log_d['alpha'][k6]))):.2f} deg, "
          f"max |theta| = {math.degrees(np.max(np.abs(log_d['theta'][k6]))):.2f} deg, "
          f"max |V| = {np.max(np.abs(log_d['V'][k6])):.2f} V, "
          f"still balancing: {log_d['metrics']['success']}")
    print(f"figures + CSV written to {out}/")
    ok = all(m[k] < lim for k, (_, lim) in REQUIREMENT.items()) and m["success"]
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
