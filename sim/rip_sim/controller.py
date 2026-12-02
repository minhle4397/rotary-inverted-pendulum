"""Python reference implementation of the discrete controller.

This mirrors ``firmware/App/control/rip_controller.c`` line by line.  The
SIL test (sim/04_sil_compare.py) runs the C firmware and this reference on
the same plant and checks that both agree.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .params import ControllerParams, PlantParams

MODE_SWINGUP = 0
MODE_BALANCE = 1


def wrap_pi(a: float) -> float:
    """Wrap angle to [-pi, pi) (same as ctrl_wrap_pi in the firmware)."""
    a = math.fmod(a + math.pi, 2.0 * math.pi)
    if a < 0.0:
        a += 2.0 * math.pi
    return a - math.pi


def sign1(v: float) -> float:
    """sign() with sign(0) = +1, as required by (3.56)."""
    return 1.0 if v >= 0.0 else -1.0


class FilteredDiff:
    """Backward difference + first-order low-pass, eq. (3.53)."""

    def __init__(self, fc: float, ts: float):
        self.a = math.exp(-2.0 * math.pi * fc * ts)
        self.ts = ts
        self.prev = None
        self.rate = 0.0

    def update(self, x: float) -> float:
        if self.prev is None:
            self.prev = x
        self.rate = self.a * self.rate + (1.0 - self.a) * (x - self.prev) / self.ts
        self.prev = x
        return self.rate


@dataclass
class CtrlOut:
    V: float
    mode: int
    energy: float
    accel_ref: float
    braking: bool


class RipController:
    def __init__(self, cp: ControllerParams, pp: PlantParams, K):
        self.cp, self.pp = cp, pp
        self.K = [float(k) for k in K]
        self.d_theta = FilteredDiff(cp.fc, cp.Ts)
        self.d_alpha = FilteredDiff(cp.fc, cp.Ts)
        self.mode = MODE_SWINGUP
        self.x = [0.0, 0.0, 0.0, 0.0]

    # ---- state estimation (runs every tick, even when motor is off)
    def update_state(self, theta: float, alpha_unwrapped: float):
        dth = self.d_theta.update(theta)
        dal = self.d_alpha.update(alpha_unwrapped)  # differentiate the UNWRAPPED angle
        self.x = [theta, wrap_pi(alpha_unwrapped), dth, dal]
        return self.x

    def reset_mode(self):
        self.mode = MODE_SWINGUP

    # ---- swing-up (3.54)-(3.58)
    def energy(self, alpha, dalpha):
        return 0.5 * self.pp.Jp0 * dalpha * dalpha + self.pp.mgl * (math.cos(alpha) - 1.0)

    def swingup_accel(self, x, E):
        cp = self.cp
        th, al, dth, dal = x
        acc = cp.kE * (cp.Er - E) * sign1(dal * math.cos(al)) - cp.ktheta * th - cp.komega * dth
        acc = max(-cp.amax, min(cp.amax, acc))
        braking = False
        # (3.57) look-ahead braking: moving away from centre and stop distance reaches theta_lim
        if th * dth > 0.0 and abs(th) + dth * dth / (2.0 * cp.amax) >= cp.theta_lim:
            acc = -cp.amax * sign1(th)
            braking = True
        return acc, braking

    def swingup_voltage(self, acc, x):
        pp = self.pp
        th, al, dth, dal = x
        if not self.cp.pfl:
            return (pp.Jeq * acc + pp.be * dth) / pp.kv
        s, c = math.sin(al), math.cos(al)
        mlL = pp.mp * pp.lp * pp.Lr
        m11 = pp.Jeq + pp.Jp0 * s * s
        m12 = -mlL * c
        h1 = 2.0 * pp.Jp0 * s * c * dth * dal + mlL * s * dal * dal
        h2 = -pp.Jp0 * s * c * dth * dth - pp.mgl * s
        tau = (m11 - m12 * m12 / pp.Jp0) * acc + h1 - m12 * h2 / pp.Jp0
        return (tau + pp.be * dth) / pp.kv

    # ---- LQR (3.61)
    def lqr_voltage(self, x):
        return -sum(k * xi for k, xi in zip(self.K, x))

    # ---- output shaping (3.62) + saturation
    def shape(self, v):
        cp = self.cp
        if abs(v) > cp.eps:
            v = v + cp.vdz * sign1(v)
        else:
            v = 0.0
        return max(-cp.vmax, min(cp.vmax, v))

    def compute(self) -> CtrlOut:
        cp = self.cp
        x = self.x
        a_abs = abs(x[1])
        if self.mode == MODE_SWINGUP and a_abs < cp.alpha_catch:
            self.mode = MODE_BALANCE
        elif self.mode == MODE_BALANCE and a_abs > cp.alpha_release:
            self.mode = MODE_SWINGUP

        E = self.energy(x[1], x[3])
        acc, braking = 0.0, False
        if self.mode == MODE_BALANCE:
            v = self.lqr_voltage(x)
        else:
            acc, braking = self.swingup_accel(x, E)
            v = self.swingup_voltage(acc, x)
        return CtrlOut(self.shape(v), self.mode, E, acc, braking)
