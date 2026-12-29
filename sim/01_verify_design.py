#!/usr/bin/env python3
"""STEP 1 - Verify the linear model and the LQR design of Chapter 3.

Checks, against the numbers printed in the thesis:
  (3.50)/(3.51)  A, B  (analytic and finite-difference linearisation of the nonlinear model)
  (3.52)         open-loop poles, controllability
  (3.61)         LQR gain K and closed-loop poles
and (optionally) generates the C headers used by the firmware.

Usage
  python3 sim/01_verify_design.py                    # report + figures in sim/out/
  python3 sim/01_verify_design.py --write-headers    # also regenerate C headers
  python3 sim/01_verify_design.py --write-headers --preset original   # old draft, comparison only
  python3 sim/01_verify_design.py --check-headers    # CI: fail if headers are stale
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import scipy.linalg as sla

sys.path.insert(0, str(Path(__file__).resolve().parent))

from rip_sim import codegen  # noqa: E402
from rip_sim.model import controllability_rank, linear_model, lqr, numeric_jacobian  # noqa: E402
from rip_sim.params import DEFAULT_PRESET, PLANT, PRESETS  # noqa: E402
from rip_sim.plots import plot_linear_step, plot_poles  # noqa: E402

# Values printed in the thesis (Chapter 3, v15)
THESIS = {
    "A[2,1]": 16.16, "A[2,2]": -7.23, "A[3,1]": 62.88, "A[3,2]": -7.38,
    "B[2]": 10.52, "B[3]": 10.74,
    "p_unstable": 7.40, "p_fast": -10.17, "p_slow": -4.46,
    "K0": -3.16, "K1": 37.43, "K2": -3.11, "K3": 5.34,
    "cl_real_fast": -18.61, "cl_complex_re": -5.26, "cl_complex_im": 1.58, "cl_slow": -2.75,
    "omega0": 6.81, "tau_arm": 0.19, "E_hang": -0.378,
}


class Report:
    def __init__(self):
        self.rows, self.fail = [], 0

    def check(self, name, ours, thesis, rtol=0.005, atol=0.011):
        ok = abs(ours - thesis) <= max(atol, rtol * abs(thesis))
        self.fail += 0 if ok else 1
        self.rows.append((name, ours, thesis, "OK" if ok else "MISMATCH"))

    def print(self):
        print(f"{'quantity':<16}{'computed':>14}{'thesis':>12}   status")
        print("-" * 52)
        for n, a, b, s in self.rows:
            print(f"{n:<16}{a:>14.4f}{b:>12.4f}   {s}")
        print("-" * 52)
        print("ALL CHECKS PASSED" if self.fail == 0 else f"{self.fail} MISMATCH(ES)")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(Path(__file__).parent / "out"))
    ap.add_argument("--write-headers", action="store_true")
    ap.add_argument("--check-headers", action="store_true")
    ap.add_argument("--preset", choices=sorted(PRESETS), default=DEFAULT_PRESET,
                    help="controller defaults written into the firmware header")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    np.set_printoptions(precision=4, suppress=True)

    A, B = linear_model(PLANT)
    An, Bn = numeric_jacobian(PLANT)
    print("A (3.50) =\n", A, "\nB^T =", B.T)
    print(f"max |A - A_numeric| = {np.abs(A - An).max():.2e},  max |B - B_numeric| = {np.abs(B - Bn).max():.2e}")
    assert np.allclose(A, An, atol=1e-3) and np.allclose(B, Bn, atol=1e-3), "linearisation mismatch"

    p_ol = np.linalg.eigvals(A)
    rank = controllability_rank(A, B)
    cp = PRESETS[args.preset]  # the gain written into the header must match the preset
    K, S, p_cl = lqr(A, B, np.array(cp.Q), cp.R)
    K = K.ravel()
    print("controllability rank =", rank)
    print("K =", K)
    print("closed-loop poles =", np.sort_complex(p_cl))

    r = Report()
    r.check("A[2,1]", A[2, 1], THESIS["A[2,1]"])
    r.check("A[2,2]", A[2, 2], THESIS["A[2,2]"])
    r.check("A[3,1]", A[3, 1], THESIS["A[3,1]"])
    r.check("A[3,2]", A[3, 2], THESIS["A[3,2]"])
    r.check("B[2]", B[2, 0], THESIS["B[2]"])
    r.check("B[3]", B[3, 0], THESIS["B[3]"])
    pr = np.sort(p_ol.real)
    r.check("p_unstable", pr[-1], THESIS["p_unstable"])
    r.check("p_fast", pr[0], THESIS["p_fast"])
    r.check("p_slow", pr[1], THESIS["p_slow"])
    for i in range(4):
        r.check(f"K{i}", K[i], THESIS[f"K{i}"])
    pc = sorted(p_cl, key=lambda z: z.real)
    cplx = [z for z in pc if abs(z.imag) > 1e-6]
    real = [z.real for z in pc if abs(z.imag) <= 1e-6]
    r.check("cl_real_fast", min(real), THESIS["cl_real_fast"])
    r.check("cl_slow", max(real), THESIS["cl_slow"])
    r.check("cl_complex_re", cplx[0].real, THESIS["cl_complex_re"])
    r.check("cl_complex_im", abs(cplx[0].imag), THESIS["cl_complex_im"])
    r.check("omega0", PLANT.omega0, THESIS["omega0"])
    r.check("tau_arm", PLANT.Jeq / PLANT.be, THESIS["tau_arm"], rtol=0.03)
    r.check("E_hang", -2 * PLANT.mgl, THESIS["E_hang"])
    r.check("controllable", float(rank), 4.0, atol=0)
    print()
    r.print()

    # Extra engineering checks (not in the thesis)
    # Discrete-time sanity check: ZOH discretisation, closed-loop spectral radius < 1
    Ts = cp.Ts
    M = sla.expm(np.block([[A, B], [np.zeros((1, 5))]]) * Ts)
    Ad, Bd = M[:4, :4], M[:4, 4:]
    rho = max(abs(np.linalg.eigvals(Ad - Bd @ K.reshape(1, 4))))
    print(f"\nDiscrete closed loop (Ts = {Ts*1e3:.0f} ms) spectral radius = {rho:.5f}  (< 1 -> stable)")
    # LQR output at the catch angle (compare with vmax: saturates if larger)
    v5 = -K @ np.array([0, math.radians(20), 0, 0])
    print(f"LQR voltage for alpha = 20 deg (catch angle), other states 0: {v5:.2f} V")

    plot_poles(p_ol, p_cl, str(out / "fig_poles.png"))
    # linear closed-loop response from alpha0 = 5 deg
    t = np.arange(0, 3, 1e-3)
    Acl = A - B @ K.reshape(1, 4)
    x = np.array([0, math.radians(5), 0, 0])
    X = np.zeros((len(t), 4))
    Phi = sla.expm(Acl * 1e-3)
    for i in range(len(t)):
        X[i] = x
        x = Phi @ x
    plot_linear_step(t, X, -(X @ K), str(out / "fig_lqr_linear_step.png"))
    print(f"figures written to {out}/")

    if args.write_headers:
        for p in codegen.write_headers(PLANT, PRESETS[args.preset], K, args.preset):
            print("generated", p.relative_to(codegen.ROOT))
    if args.check_headers and not codegen.headers_up_to_date(PLANT, PRESETS[args.preset], K, args.preset):
        print("ERROR: generated files (C headers, Gazebo model) are stale. Run with --write-headers and commit.")
        return 2
    return 0 if r.fail == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
