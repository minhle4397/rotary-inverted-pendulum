"""Closed-loop simulation: nonlinear plant (RK4, 0.2 ms) + discrete controller (1 ms).

  * plant  : (3.43), (3.44) + motor (3.46), RK4 with 0.2 ms step
  * control: Ts = 1 ms, zero-order hold
  * sensing: encoder quantisation 8192 counts/rev, velocity from the filtered
             backward difference (3.53), same as the firmware
"""
from __future__ import annotations

import math
from collections import deque

import numpy as np

from .controller import MODE_BALANCE, RipController, wrap_pi
from .model import motor_current, rk4_step
from .params import ControllerParams, PlantParams, Scenario


def quantize(angle: float, ref: float, res: float) -> float:
    """Encoder model: counts are relative to the angle at power-up (ref)."""
    return ref + round((angle - ref) / res) * res


def simulate(pp: PlantParams, cp: ControllerParams, K, sc: Scenario | None = None,
             pp_ctrl: PlantParams | None = None) -> dict:
    """Run one closed-loop simulation.

    pp      : 'true' plant parameters
    pp_ctrl : parameters the controller *believes* (default = pp). Use different
              values to study model mismatch.
    """
    sc = sc or Scenario()
    ctrl = RipController(cp, pp_ctrl or pp, K)
    res = 2.0 * math.pi / cp.cpr
    n_sub = int(round(cp.Ts / sc.dt_plant))
    n_steps = int(round(sc.t_end / cp.Ts))
    x = np.array(sc.x0, dtype=float)
    ref_th, ref_al = sc.x0[0], sc.x0[1]

    log = {k: np.zeros(n_steps) for k in
           ("t", "theta", "alpha", "dtheta", "dalpha", "theta_m", "alpha_m",
            "alpha_m_unwrapped", "dtheta_est", "dalpha_est", "V", "i", "E", "mode", "acc_ref",
            "braking", "enabled", "fault")}
    vq = deque([0.0] * sc.delay_samples)
    fault = False

    for k in range(n_steps):
        t = k * cp.Ts
        # ---- sensing
        th_m = quantize(x[0], ref_th, res) if sc.quantize else x[0]
        al_m = quantize(x[1], ref_al, res) if sc.quantize else x[1]
        xe = ctrl.update_state(th_m, al_m)

        # ---- safety (hard limit 45 deg -> motor off, latched)
        if abs(xe[0]) > cp.theta_trip:
            fault = True
        enabled = (t >= sc.t_start_ctrl) and not fault
        if enabled:
            out = ctrl.compute()
            v_cmd = out.V
        else:
            ctrl.reset_mode()
            out = None
            v_cmd = 0.0
        vq.append(v_cmd)
        v_applied = vq.popleft()

        # ---- log (values at the sampling instant)
        log["t"][k] = t
        log["theta"][k], log["alpha"][k], log["dtheta"][k], log["dalpha"][k] = x
        log["alpha"][k] = wrap_pi(x[1])
        log["theta_m"][k], log["alpha_m"][k] = th_m, xe[1]
        log["alpha_m_unwrapped"][k] = al_m
        log["dtheta_est"][k], log["dalpha_est"][k] = xe[2], xe[3]
        log["V"][k] = v_applied
        log["i"][k] = motor_current(pp, v_applied, x[2]) if enabled else 0.0
        log["E"][k] = ctrl.energy(xe[1], xe[3])
        log["mode"][k] = out.mode if out else -1
        log["acc_ref"][k] = out.accel_ref if out else 0.0
        log["braking"][k] = out.braking if out else 0
        log["enabled"][k] = enabled
        log["fault"][k] = fault

        # ---- plant integration over one control period (ZOH)
        tau_ext = 0.0
        for (t0, dur, tq) in sc.disturbance:
            if t0 <= t < t0 + dur:
                tau_ext += tq
        for _ in range(n_sub):
            if enabled:
                x = rk4_step(x, v_applied, pp, sc.dt_plant, tau_pend_ext=tau_ext)
            else:  # bridge disabled: motor terminals open -> no torque
                x = rk4_step(x, 0.0, pp, sc.dt_plant, tau_motor=0.0, tau_pend_ext=tau_ext)

    log["metrics"] = metrics(log, cp, sc)
    return log


def metrics(log: dict, cp: ControllerParams, sc: Scenario) -> dict:
    t, mode = log["t"], log["mode"]
    deg = math.degrees
    bal = mode == MODE_BALANCE
    m = {"fault": bool(log["fault"][-1])}
    # catch time = first entry into BALANCE after which it never leaves
    not_bal = np.where(~bal)[0]
    last_not_bal = not_bal[-1] if len(not_bal) else -1
    success = (last_not_bal < len(t) - 1) and not m["fault"]
    m["success"] = bool(success)
    if success:
        k_catch = last_not_bal + 1
        m["t_catch"] = float(t[k_catch] - sc.t_start_ctrl)
        m["n_catch_attempts"] = int(np.sum(np.diff(bal.astype(int)) == 1))
        sw = (mode == 0)
        m["theta_max_swingup_deg"] = deg(np.max(np.abs(log["theta"][sw]))) if sw.any() else 0.0
        m["theta_max_after_catch_deg"] = deg(np.max(np.abs(log["theta"][k_catch:])))
        # arm settling: last time |theta| > 2 deg after catch
        th_after = np.abs(log["theta"][k_catch:])
        idx = np.where(th_after > math.radians(2.0))[0]
        m["arm_settle_s"] = float(t[k_catch + idx[-1]] - t[k_catch]) if len(idx) else 0.0
        tail = t >= t[-1] - 2.0
        m["alpha_ss_max_deg"] = deg(np.max(np.abs(log["alpha"][tail])))
        m["theta_ss_max_deg"] = deg(np.max(np.abs(log["theta"][tail])))
        m["V_ss_rms"] = float(np.sqrt(np.mean(log["V"][tail] ** 2)))
    en = log["enabled"] > 0
    m["V_max"] = float(np.max(np.abs(log["V"][en]))) if en.any() else 0.0
    m["I_max"] = float(np.max(np.abs(log["i"][en]))) if en.any() else 0.0
    m["theta_max_deg"] = deg(np.max(np.abs(log["theta"])))
    return m
