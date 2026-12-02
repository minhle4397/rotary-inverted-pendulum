#!/usr/bin/env python3
"""
Real hardware always differs, so this script checks the margin
to the 45 deg arm trip when the true plant differs from the model the
controller uses.

  Part A - single effects (delay, Coulomb friction, kv -10 %, Jr +10 %, Jp0 +5 %, pivot friction)
  Part B - Monte-Carlo: all six plant parameters randomly +-tol at once
           (Jr, Jp0, mp, lp, kv, be), controller keeps the nominal model.

Outputs: sim/out/robustness_table.txt, fig_robust_<preset>_<n>.png, fig_montecarlo_<preset>.png
"""
from __future__ import annotations

import argparse
import sys
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from rip_sim.model import linear_model, lqr  # noqa: E402
from rip_sim.params import PLANT, PRESETS, Scenario  # noqa: E402
from rip_sim.plots import plot_montecarlo, plot_run  # noqa: E402
from rip_sim.simulate import simulate  # noqa: E402

TC = 0.03  # N m arm Coulomb friction -> dead zone Tc/kv ~ 0.24 V
MC_PARAMS = ("Jr", "Jp0", "mp", "lp", "kv", "be")


def gain(cp):
    A, B = linear_model(PLANT)
    return lqr(A, B, np.array(cp.Q), cp.R)[0].ravel()


def single_cases(cp):
    return [
        ("nominal", PLANT, cp, Scenario()),
        ("+1 sample delay", PLANT, cp, Scenario(delay_samples=1)),
        (f"arm Coulomb {TC} Nm, Vdz=0", replace(PLANT, Tc_r=TC), cp, Scenario()),
        (f"arm Coulomb {TC} Nm, Vdz={TC / PLANT.kv:.2f}V", replace(PLANT, Tc_r=TC),
         replace(cp, vdz=TC / PLANT.kv), Scenario()),
        ("kv -10%", PLANT.scaled(kv=0.9), cp, Scenario()),
        ("Jr +10%", PLANT.scaled(Jr=1.1), cp, Scenario()),
        ("Jp0 +5%", PLANT.scaled(Jp0=1.05), cp, Scenario()),
        ("pivot Bp = 2e-4 Nms", replace(PLANT, Bp=2e-4), cp, Scenario()),
    ]


def _mc_one(job):
    preset, tol, seed = job
    cp = PRESETS[preset]
    rng = np.random.default_rng(seed)
    f = {k: float(rng.uniform(1 - tol, 1 + tol)) for k in MC_PARAMS}
    log = simulate(PLANT.scaled(**f), cp, gain(cp), Scenario(t_end=8.0), pp_ctrl=PLANT)
    m = log["metrics"]
    caught = bool(np.any(log["mode"] == 1))
    # failure classes as in thesis Table 4.3
    if m["success"]:
        cls = "ok"
    elif m["fault"]:
        cls = "trip_after_catch" if caught else "trip_in_swingup"
    else:
        cls = "caught_then_lost" if caught else "not_caught_8s"
    return preset, tol, {**m, "factors": f, "class": cls}


def row(name, m):
    if m["success"]:
        return (f"{name:<32}{'yes':>4}{m['t_catch']:>8.2f}{m['theta_max_deg']:>8.1f}{m['V_max']:>8.2f}"
                f"{m['I_max']:>8.2f}{m['alpha_ss_max_deg']:>8.3f}{m['V_ss_rms']:>9.2f}")
    return f"{name:<32}{'NO':>4}{'-':>8}{m['theta_max_deg']:>8.1f}{m['V_max']:>8.2f}{m['I_max']:>8.2f}   fault={m['fault']}"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out"))
    ap.add_argument("--mc", type=int, default=40, help="Monte-Carlo runs per tolerance (0 = skip)")
    ap.add_argument("--tol", type=float, nargs="+", default=[0.05, 0.10])
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    hdr = f"{'case':<32}{'ok':>4}{'t_catch':>8}{'θmax°':>8}{'|V|max':>8}{'|i|max':>8}{'α_ss°':>8}{'Vrms_ss':>9}"
    lines = []
    for preset, cp in PRESETS.items():
        K = gain(cp)
        lines += ["", f"=== Part A, preset '{preset}' ===", hdr, "-" * len(hdr)]
        for i, (name, pp, c, sc) in enumerate(single_cases(cp)):
            log = simulate(pp, c, K, sc, pp_ctrl=PLANT)
            lines.append(row(name, log["metrics"]))
            if i in (0, 3, 4):
                plot_run(log, c, f"[{preset}] {name}", str(out / f"fig_robust_{preset}_{i + 1}.png"))
        print("\n".join(lines[-(len(single_cases(cp)) + 2):]))

    if args.mc > 0:
        jobs = [(p, t, s) for p in PRESETS for t in args.tol for s in range(1, args.mc + 1)]
        with ProcessPoolExecutor() as ex:
            res = list(ex.map(_mc_one, jobs, chunksize=4))
        lines += ["", "=== Part B, Monte-Carlo (all 6 parameters random at once) ===",
                  f"{'preset':<10}{'tol':>6}{'success':>10}{'t_catch mean':>14}{'t_catch worst':>15}"
                  f"{'>45 swing/catch':>17}{'not caught 8 s':>16}{'lost':>6}"]
        for p in PRESETS:
            for t in args.tol:
                rs = [r for (pp, tt, r) in res if pp == p and tt == t]
                ok = [r for r in rs if r["success"]]
                tc = [r["t_catch"] for r in ok] or [float("nan")]
                n = {c: sum(r["class"] == c for r in rs) for c in
                     ("trip_in_swingup", "trip_after_catch", "not_caught_8s", "caught_then_lost")}
                trips = f"{n['trip_in_swingup']} / {n['trip_after_catch']}"
                lines.append(f"{p:<10}{f'±{t*100:.0f}%':>6}{f'{len(ok)}/{len(rs)}':>10}"
                             f"{np.mean(tc):>14.2f}{np.max(tc):>15.2f}"
                             f"{trips:>17}{n['not_caught_8s']:>16}{n['caught_then_lost']:>6}")
                if t == max(args.tol):
                    plot_montecarlo(rs, str(out / f"fig_montecarlo_{p}.png"), f"[{p}] Monte-Carlo ±{t*100:.0f}% on Jr, Jp0, mp, lp, kv, be")
        print("\n".join(lines[-(2 + len(PRESETS) * len(args.tol)):]))
    (out / "robustness_table.txt").write_text("\n".join(lines) + "\n")
    print(f"\nwritten to {out}/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
