"""Plot helpers (matplotlib, file output only)."""
from __future__ import annotations

import math

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

C_SWING = "#f3e3c3"
C_BAL = "#d5ead7"
C1, C2, C3 = "#1f5fa8", "#c2410c", "#4b5563"


def _shade_modes(ax, t, mode):
    """Background shading: swing-up (beige) / LQR balance (green)."""
    edges = np.flatnonzero(np.diff(mode)) + 1
    segs = np.split(np.arange(len(t)), edges)
    for s in segs:
        if not len(s):
            continue
        m = mode[s[0]]
        if m == 0:
            ax.axvspan(t[s[0]], t[s[-1]], color=C_SWING, lw=0, zorder=0)
        elif m == 1:
            ax.axvspan(t[s[0]], t[s[-1]], color=C_BAL, lw=0, zorder=0)


def plot_run(log: dict, cp, title: str, path: str, overlay: dict | None = None,
             overlay_label: str = "", main_label: str = ""):
    t, mode = log["t"], log["mode"]
    deg = np.degrees
    fig, ax = plt.subplots(5, 1, figsize=(10, 11), sharex=True)
    fig.suptitle(title, fontsize=13, fontweight="bold")

    def ov(a, key, f=lambda v: v):
        if overlay is not None and key in overlay:
            a.plot(overlay["t"], f(overlay[key]), "--", color=C2, lw=1.2, label=overlay_label)

    a = ax[0]
    _shade_modes(a, t, mode)
    a.plot(t, deg(log["alpha"]), color=C1, lw=1.4, label=main_label or "α")
    ov(a, "alpha", deg)
    for y in (20, -20):
        a.axhline(y, color=C3, ls=":", lw=0.8)
    a.set_ylabel("α [deg]\n(0 = upright)")
    a.set_ylim(-200, 200)
    a.set_yticks([-180, -90, -20, 0, 20, 90, 180])

    a = ax[1]
    _shade_modes(a, t, mode)
    a.plot(t, deg(log["theta"]), color=C1, lw=1.4, label=main_label or "θ")
    ov(a, "theta", deg)
    lim, trip = math.degrees(cp.theta_lim), math.degrees(cp.theta_trip)
    for y, s in ((lim, ":"), (-lim, ":"), (trip, "-"), (-trip, "-")):
        a.axhline(y, color="#b91c1c" if abs(y) == trip else C3, ls=s, lw=0.9)
    a.set_ylabel("θ [deg]")
    a.set_ylim(-50, 50)

    a = ax[2]
    _shade_modes(a, t, mode)
    a.plot(t, log["V"], color=C1, lw=1.0, label=main_label or "V")
    ov(a, "V")
    a.axhline(cp.vmax, color="#b91c1c", lw=0.9)
    a.axhline(-cp.vmax, color="#b91c1c", lw=0.9)
    a.set_ylabel("V [V]")
    a.set_ylim(-13.5, 13.5)

    a = ax[3]
    _shade_modes(a, t, mode)
    a.plot(t, log["i"], color=C1, lw=1.0, label=main_label or "i")
    ov(a, "i")
    a.set_ylabel("i [A]")

    a = ax[4]
    _shade_modes(a, t, mode)
    a.plot(t, log["E"] * 1e3, color=C1, lw=1.2, label=main_label or "E")
    ov(a, "E", lambda v: v * 1e3)
    a.axhline(cp.Er * 1e3, color=C3, ls=":", lw=0.8)
    a.set_ylabel("E [mJ]")
    a.set_xlabel("t [s]")

    for a in ax:
        a.grid(alpha=0.3)
    if overlay is not None:
        ax[0].legend(loc="upper right", fontsize=9)
    m = log.get("metrics", {})
    if m.get("success"):
        txt = (f"catch {m['t_catch']:.2f} s | θmax swing {m['theta_max_swingup_deg']:.1f}° | "
               f"θmax after catch {m['theta_max_after_catch_deg']:.1f}° | "
               f"|V|max {m['V_max']:.1f} V | |i|max {m['I_max']:.2f} A | "
               f"α steady ±{m['alpha_ss_max_deg']:.3f}°")
        fig.text(0.5, 0.005, txt, ha="center", fontsize=9, color=C3)
    fig.tight_layout(rect=(0, 0.02, 1, 0.97))
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_balance_zoom(log: dict, path: str, t_from: float):
    """Zoom on steady-state balance: quantisation-limited behaviour."""
    t = log["t"]
    k = t >= t_from
    fig, ax = plt.subplots(3, 1, figsize=(10, 6.5), sharex=True)
    fig.suptitle("Steady-state balance (zoom)", fontsize=12, fontweight="bold")
    ax[0].plot(t[k], np.degrees(log["alpha"][k]), color=C1, lw=1, label="α true")
    ax[0].step(t[k], np.degrees(log["alpha_m"][k]), color=C2, lw=0.8, where="post", label="α measured (8192 cpr)")
    ax[0].set_ylabel("α [deg]")
    ax[0].legend(fontsize=8, loc="upper right")
    ax[1].plot(t[k], np.degrees(log["theta"][k]), color=C1, lw=1)
    ax[1].set_ylabel("θ [deg]")
    ax[2].plot(t[k], log["V"][k], color=C1, lw=0.8)
    ax[2].set_ylabel("V [V]")
    ax[2].set_xlabel("t [s]")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_poles(open_poles, closed_poles, path: str):
    fig, ax = plt.subplots(figsize=(6.5, 4.5))
    ax.axvline(0, color=C3, lw=0.8)
    ax.axhline(0, color=C3, lw=0.8)
    ax.scatter(np.real(open_poles), np.imag(open_poles), marker="x", s=80, color=C2, label="open loop (A)")
    ax.scatter(np.real(closed_poles), np.imag(closed_poles), marker="o", s=60, facecolors="none",
               edgecolors=C1, lw=1.6, label="closed loop (A − BK)")
    for p in open_poles:
        ax.annotate(f"{p.real:+.2f}", (p.real, p.imag), textcoords="offset points", xytext=(4, 8), fontsize=8, color=C2)
    for p in closed_poles:
        lab = f"{p.real:.2f}" + (f"{p.imag:+.2f}j" if abs(p.imag) > 1e-6 else "")
        ax.annotate(lab, (p.real, p.imag), textcoords="offset points", xytext=(4, -12), fontsize=8, color=C1)
    ax.set_xlabel("Re [rad/s]")
    ax.set_ylabel("Im [rad/s]")
    ax.set_title("Pole map (3.52) and closed-loop LQR poles")
    ax.legend(fontsize=9)
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_linear_step(t, X, V, path: str):
    """Linear closed-loop response from an initial pendulum tilt."""
    fig, ax = plt.subplots(2, 1, figsize=(9, 5.5), sharex=True)
    ax[0].plot(t, np.degrees(X[:, 0]), color=C1, label="θ")
    ax[0].plot(t, np.degrees(X[:, 1]), color=C2, label="α")
    ax[0].set_ylabel("angle [deg]")
    ax[0].legend()
    ax[1].plot(t, V, color=C1)
    ax[1].set_ylabel("V [V]")
    ax[1].set_xlabel("t [s]")
    ax[0].set_title("Linear model, LQR closed loop, initial α = 5°")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def plot_montecarlo(results, path: str, title: str = "Monte-Carlo parameter mismatch"):
    ok = [r for r in results if r["success"]]
    fig, ax = plt.subplots(1, 3, figsize=(12, 3.8))
    ax[0].hist([r["t_catch"] for r in ok], bins=20, color=C1)
    ax[0].axvline(5.0, color="#b91c1c", lw=1)
    ax[0].set_xlabel("swing-up time [s]")
    ax[0].set_title("catch time (limit 5 s)")
    ax[1].hist([r["theta_max_deg"] for r in results], bins=20, color=C1)
    ax[1].axvline(45.0, color="#b91c1c", lw=1)
    ax[1].set_xlabel("max |θ| [deg]")
    ax[1].set_title("arm excursion (trip 45°)")
    ax[2].hist([r["V_max"] for r in results], bins=20, color=C1)
    ax[2].set_xlabel("max |V| [V]")
    ax[2].set_title("peak voltage")
    n_ok = len(ok)
    fig.suptitle(f"{title}: {n_ok}/{len(results)} successful", fontweight="bold")
    for a in ax:
        a.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def deg(x):
    return math.degrees(x)
