"""Rotary inverted pendulum model.

State x = [theta, alpha, dtheta, dalpha]
  theta : arm angle [rad]
  alpha : pendulum angle from upright [rad] (0 = up, pi = hanging)
Input V : motor voltage [V]
"""
from __future__ import annotations

import math

import numpy as np
import scipy.linalg as sla

from .params import PlantParams


def _smooth_sign(v: float, width: float = 1e-3) -> float:
    """Smooth sign used for Coulomb friction (avoids stiff ODE)."""
    return math.tanh(v / width)


def motor_torque(p: PlantParams, V: float, dtheta: float) -> float:
    """Motor torque on the main shaft, eq. (3.46): tau = kv*V - be*dtheta."""
    return p.kv * V - p.be * dtheta


def motor_current(p: PlantParams, V: float, dtheta: float) -> float:
    """Armature current i = (V - ke*u*dtheta)/Rm."""
    return (V - p.ke * p.u * dtheta) / p.Rm


def derivatives(x, V: float, p: PlantParams, tau_motor: float | None = None,
                tau_pend_ext: float = 0.0) -> np.ndarray:
    """Nonlinear equations of motion (3.43), (3.44).

    Mass matrix form  M(alpha) * [ddtheta, ddalpha]^T = r(x, tau)
    """
    th, al, dth, dal = x
    s, c = math.sin(al), math.cos(al)
    mlL = p.mp * p.lp * p.Lr

    tau = motor_torque(p, V, dth) if tau_motor is None else tau_motor
    tau_fr = p.Br * dth + p.Tc_r * _smooth_sign(dth)
    tau_fp = p.Bp * dal + p.Tc_p * _smooth_sign(dal)

    m11 = p.Jeq + p.Jp0 * s * s
    m12 = -mlL * c
    m22 = p.Jp0
    r1 = tau - tau_fr - 2.0 * p.Jp0 * s * c * dth * dal - mlL * s * dal * dal
    r2 = p.Jp0 * s * c * dth * dth + p.mgl * s - tau_fp + tau_pend_ext

    det = m11 * m22 - m12 * m12
    ddth = (r1 * m22 - m12 * r2) / det
    ddal = (m11 * r2 - m12 * r1) / det
    return np.array([dth, dal, ddth, ddal])


def rk4_step(x, V, p, h, **kw):
    k1 = derivatives(x, V, p, **kw)
    k2 = derivatives(x + 0.5 * h * k1, V, p, **kw)
    k3 = derivatives(x + 0.5 * h * k2, V, p, **kw)
    k4 = derivatives(x + h * k3, V, p, **kw)
    return x + (h / 6.0) * (k1 + 2 * k2 + 2 * k3 + k4)


def pendulum_energy(p: PlantParams, alpha: float, dalpha: float) -> float:
    """Pendulum energy, eq. (3.54): E = 1/2 Jp0 dalpha^2 + mp g lp (cos alpha - 1)."""
    return 0.5 * p.Jp0 * dalpha ** 2 + p.mgl * (math.cos(alpha) - 1.0)


# --------------------------------------------------------------------------- linear model
def linear_model(p: PlantParams):
    """Analytic linearisation around upright, eq. (3.50)."""
    mlL = p.mp * p.lp * p.Lr
    JT = p.Jp0 * p.Jeq - mlL ** 2
    b = p.be + p.Br
    A = np.array([
        [0, 0, 1, 0],
        [0, 0, 0, 1],
        [0, p.mp ** 2 * p.lp ** 2 * p.Lr * p.g / JT, -p.Jp0 * b / JT, 0],
        [0, p.mgl * p.Jeq / JT, -mlL * b / JT, 0],
    ])
    B = np.array([[0], [0], [p.Jp0 * p.kv / JT], [mlL * p.kv / JT]])
    return A, B


def numeric_jacobian(p: PlantParams, eps: float = 1e-6):
    """Finite-difference linearisation of the nonlinear model (independent check of (3.50))."""
    x0 = np.zeros(4)
    f0 = derivatives(x0, 0.0, p)
    A = np.zeros((4, 4))
    for i in range(4):
        dx = np.zeros(4)
        dx[i] = eps
        A[:, i] = (derivatives(x0 + dx, 0.0, p) - f0) / eps
    B = ((derivatives(x0, eps, p) - f0) / eps).reshape(4, 1)
    return A, B


def lqr(A, B, Q, R):
    """Continuous LQR, eq. (3.60). Returns K, S, closed-loop poles."""
    Q = np.diag(Q) if np.ndim(Q) == 1 else np.asarray(Q)
    R = np.atleast_2d(R)
    S = sla.solve_continuous_are(A, B, Q, R)
    K = np.linalg.solve(R, B.T @ S)
    return K, S, np.linalg.eigvals(A - B @ K)


def controllability_rank(A, B) -> int:
    n = A.shape[0]
    C = np.hstack([np.linalg.matrix_power(A, i) @ B for i in range(n)])
    return int(np.linalg.matrix_rank(C))
