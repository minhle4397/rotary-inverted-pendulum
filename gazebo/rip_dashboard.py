#!/usr/bin/env python3
"""Live dashboard for the Gazebo simulation, shown next to the Gazebo window.

Subscribes to the topics of the firmware plugin (gazebo/src/rip_firmware_system.cc) and plots,
against simulation time, the pendulum angle alpha, the arm angle theta, the motor voltage, the
motor current and the pendulum energy. The background of every chart shows the controller
phase (swing-up, balance), so the time axis reads as "swing-up phase, then balance phase".

Buttons: run/pause Gazebo, the START/STOP buttons of the board, world reset (reboots the
firmware), save PNG + CSV to sim/out/. The text box sends a command line to the firmware UART
(status, get, set kE 1200, ...); the reply is shown below it.

Needs the Gazebo Python bindings (gz.transport13, gz.msgs10): run it with the system python3,
not the repo .venv. gazebo/run.sh starts it with the right window geometry.

Usage
  python3 gazebo/rip_dashboard.py [--window 20] [--geometry 900x1150+1020+0] [--autoplay]
                                  [--lang vi|en] [--save out.png --duration 8]
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import shutil
import subprocess
import sys
import threading
import time
import warnings
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
warnings.filterwarnings("ignore", message="Unable to import Axes3D")

import matplotlib  # noqa: E402
import numpy as np  # noqa: E402

from rip_sim.params import CTRL, PLANT  # noqa: E402
from rip_sim.telemetry import TYPE_TEXT, FrameDecoder, fault_names  # noqa: E402

try:
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.bytes_pb2 import Bytes
    from gz.msgs10.double_v_pb2 import Double_V
    from gz.msgs10.stringmsg_pb2 import StringMsg
    from gz.msgs10.world_control_pb2 import WorldControl
    from gz.msgs10.world_stats_pb2 import WorldStatistics
    from gz.transport13 import Node
except ImportError as e:  # pragma: no cover
    sys.exit(f"Gazebo Python bindings not found ({e}).\n"
             "Run with the system python3 (/usr/bin/python3) and source /opt/ros/jazzy/setup.bash "
             "or install python3-gz-transport13.")

# Layout of <prefix>/state (gz.msgs.Double_V), same order as StateField in rip_firmware_system.cc
FIELDS = ("t", "theta", "alpha", "dtheta", "dalpha", "V", "i", "E",
          "app_state", "mode", "faults", "i_meas", "E_est")
F = {name: k for k, name in enumerate(FIELDS)}
ST_IDLE, ST_ARMING, ST_RUN, ST_FAULT = 0, 1, 2, 3


def board_define(name: str, default: float) -> float:
    """Read a numeric #define from board_config.h (safety limits are not in params.py)."""
    text = (ROOT / "firmware/App/config/board_config.h").read_text()
    m = re.search(rf"#define\s+{name}\s+\(?\s*([-+0-9.eE]+)f?\s*\)?", text)
    return float(m.group(1)) if m else default


I_TRIP = board_define("SAFETY_I_TRIP_A", 3.5)
E_HANG = -2.0 * PLANT.mgl  # energy of the pendulum hanging at rest [J]

TEXT = {
    "vi": dict(
        title="Con lắc ngược quay · Gazebo + firmware",
        alpha="α  góc con lắc [°]  (0 = thẳng đứng)", theta="θ  góc cánh tay [°]",
        V="V  điện áp động cơ [V]", I="I  dòng điện động cơ [A]", E="E  năng lượng con lắc [J]",
        t="Thời gian mô phỏng t [s]",
        swing="SWING-UP", balance="CÂN BẰNG (LQR)", openloop="OPEN LOOP", fault="FAULT",
        idle="IDLE", arming="ARMING", phase="pha",
        run="Chạy", pause="Tạm dừng", reset="Reset", save="Lưu PNG+CSV", cmd="UART> ",
        catch="bắt", trip="ngắt", brake="hãm", sat="bão hòa", er="thẳng đứng", hang="treo",
        gz_run="Gazebo đang chạy", gz_pause="Gazebo tạm dừng", gz_wait="đang chờ Gazebo…",
        faults="lỗi", none="không", swing_time="Swing-up: START {a:.2f} s → bắt {b:.2f} s  ({d:.2f} s)",
        swing_now="Swing-up từ {a:.2f} s…", hint="Nhấn Chạy (hoặc ▶ trong Gazebo) để bắt đầu",
        saved="đã lưu {p}"),
    "en": dict(
        title="Rotary inverted pendulum · Gazebo + firmware",
        alpha="α  pendulum angle [°]  (0 = upright)", theta="θ  arm angle [°]",
        V="V  motor voltage [V]", I="I  motor current [A]", E="E  pendulum energy [J]",
        t="Simulation time t [s]",
        swing="SWING-UP", balance="BALANCE (LQR)", openloop="OPEN LOOP", fault="FAULT",
        idle="IDLE", arming="ARMING", phase="phase",
        run="Run", pause="Pause", reset="Reset", save="Save PNG+CSV", cmd="UART> ",
        catch="catch", trip="trip", brake="brake", sat="saturation", er="upright", hang="hanging",
        gz_run="Gazebo running", gz_pause="Gazebo paused", gz_wait="waiting for Gazebo…",
        faults="faults", none="none", swing_time="Swing-up: START {a:.2f} s → catch {b:.2f} s  ({d:.2f} s)",
        swing_now="Swing-up since {a:.2f} s…", hint="Press Run (or ▶ in Gazebo) to start",
        saved="saved {p}"),
}

# Colours (dataviz reference palette, light mode)
SERIES = "#257de0"     # categorical slot 1: every chart has a single series
INK, INK2 = "#191919", "#666666"
GRID, AXIS = "#e7e7e7", "#c2c2c2"
PHASE_STYLE = {        # background bands: light tints, always named by a text label
    "swing": "#fde3d5",     # tint of categorical orange
    "balance": "#d4f1e8",   # tint of categorical aqua
    "openloop": "#dce8fa",  # tint of categorical blue
    "fault": "#f8d5d5",     # tint of status critical
}
PHASE_EDGE = {         # the same hues one step stronger, for the phase timeline
    "swing": "#f9c3a6", "balance": "#a8e3d1", "openloop": "#b9d1f5", "fault": "#f0abab",
}


def phase_of(state: float, mode: float) -> str | None:
    if state == ST_FAULT:
        return "fault"
    if state != ST_RUN:
        return None
    return {0: "swing", 1: "balance", 2: "openloop"}.get(int(mode))


class GzLink:
    """gz-transport side: subscriptions (transport threads) and requests."""

    def __init__(self, prefix: str, world: str):
        self.node = Node()
        self.lock = threading.Lock()
        self.rows: list[tuple] = []
        self.replies: list[str] = []
        self.lcd = ""
        self.paused: bool | None = None
        self.rtf = 0.0
        self.dec = FrameDecoder()
        self.control_srv = f"/world/{world}/control"
        self.node.subscribe(Double_V, prefix + "/state", self._on_state)
        self.node.subscribe(Bytes, prefix + "/uart_tx", self._on_uart)
        self.node.subscribe(StringMsg, prefix + "/lcd", self._on_lcd)
        self.node.subscribe(WorldStatistics, f"/world/{world}/stats", self._on_stats)
        self.pub_rx = self.node.advertise(prefix + "/uart_rx", StringMsg)
        self.pub_btn = self.node.advertise(prefix + "/button", StringMsg)

    # --- transport threads
    def _on_state(self, msg):
        with self.lock:
            self.rows.append(tuple(msg.data))

    def _on_uart(self, msg):
        for typ, payload in self.dec.feed(msg.data):
            if typ == TYPE_TEXT:
                lines = payload.decode("ascii", "replace").replace("\r", "\n").split("\n")
                with self.lock:
                    self.replies += [ln.strip() for ln in lines if ln.strip()]
                    del self.replies[:-4]

    def _on_lcd(self, msg):
        self.lcd = msg.data

    def _on_stats(self, msg):
        self.paused, self.rtf = msg.paused, msg.real_time_factor

    # --- GUI thread
    def drain(self) -> list[tuple]:
        with self.lock:
            rows, self.rows = self.rows, []
        return rows

    def last_replies(self) -> list[str]:
        with self.lock:
            return list(self.replies)

    def button(self, name: str):
        self.pub_btn.publish(StringMsg(data=name))

    def command(self, text: str):
        self.pub_rx.publish(StringMsg(data=text))

    def world(self, pause: bool | None = None, reset: bool = False):
        req = WorldControl()
        if pause is not None:
            req.pause = pause
        if reset:
            req.reset.all = True
        # blocking service call: off the GUI thread
        threading.Thread(target=self.node.request,
                         args=(self.control_srv, req, WorldControl, Boolean, 2000), daemon=True).start()

    def gui_ready(self) -> bool:
        """True once the Gazebo GUI scene is up (it publishes the camera pose)."""
        try:
            return "/gui/camera/pose" in self.node.topic_list()
        except Exception:  # pragma: no cover
            return False


class Dashboard:
    def __init__(self, fig, link: GzLink, args):
        self.fig, self.link, self.args = fig, link, args
        self.L = TEXT[args.lang]
        self.rows: list[tuple] = []
        self.run_start: float | None = None  # START of the current run (state -> RUN)
        self.catch_t: float | None = None    # first balance sample of that run
        self.prev_state = ST_IDLE
        self.prev_phase: str | None = None
        self.spans: list = []
        self.t0_wall = time.monotonic()
        self.gui_seen: float | None = None
        self.autoplayed = not args.autoplay
        self.placed = not args.beside_gazebo
        self.last_probe = 0.0
        self.status_note = ""
        self._build()

    # ------------------------------------------------------------------ layout
    def _build(self):
        L, fig = self.L, self.fig
        fig.patch.set_facecolor("white")
        head = fig.add_axes([0.035, 0.905, 0.93, 0.085])
        head.axis("off")
        self.h_title = head.text(0.0, 1.0, L["title"], fontsize=9, color=INK2, va="top")
        self.h_state = head.text(0.0, 0.70, "", fontsize=15, weight="bold", color=INK, va="top",
                                 bbox=dict(boxstyle="round,pad=0.3", fc="#eeeeee", ec="none"))
        self.h_info = head.text(0.0, 0.22, "", fontsize=9.5, color=INK, va="center")
        self.h_phase = head.text(0.0, -0.08, "", fontsize=9.5, color=INK, va="center")
        self.h_lcd = head.text(1.0, 0.45, "", fontsize=11, family="DejaVu Sans Mono", color="#1d2b0c",
                               ha="right", va="center",
                               bbox=dict(boxstyle="round,pad=0.5", fc="#b4cf74", ec="#6f8b37", lw=1.5))

        left, right = 0.085, 0.895
        gs = fig.add_gridspec(5, 1, left=left, right=right, top=0.825, bottom=0.135, hspace=0.42)
        self.axes = [fig.add_subplot(gs[0])]
        self.axes += [fig.add_subplot(gs[k], sharex=self.axes[0]) for k in range(1, 5)]
        # phase timeline above the charts: named segments, same tints as the chart backgrounds
        self.strip = fig.add_axes([left, 0.858, right - left, 0.022], sharex=self.axes[0])
        self.strip.set_ylim(0, 1)
        self.strip.axis("off")
        self.strip.text(-0.01, 0.5, L["phase"], transform=self.strip.transAxes, ha="right", va="center",
                        fontsize=8.5, color=INK2)
        titles = (L["alpha"], L["theta"], L["V"], L["I"], L["E"])
        self.lines = []
        for ax, title in zip(self.axes, titles):
            ax.set_title(title, loc="left", fontsize=9.5, color=INK, pad=3)
            ax.grid(True, color=GRID, lw=0.8)
            ax.set_axisbelow(True)
            for s in ("top", "right"):
                ax.spines[s].set_visible(False)
            for s in ("left", "bottom"):
                ax.spines[s].set_color(AXIS)
            ax.tick_params(colors=INK2, labelsize=8, length=3)
            (ln,) = ax.plot([], [], color=SERIES, lw=2.0, solid_joinstyle="round", solid_capstyle="round", zorder=3)
            self.lines.append(ln)
        for ax in self.axes[:-1]:
            ax.tick_params(labelbottom=False)
        self.axes[-1].set_xlabel(L["t"], fontsize=9, color=INK2)
        self.readouts = [ax.set_title("", loc="right", fontsize=9.5, color=INK, pad=3) for ax in self.axes]

        a_c, th_lim, th_trip = (math.degrees(CTRL.alpha_catch), math.degrees(CTRL.theta_lim),
                                math.degrees(CTRL.theta_trip))
        self._ref(self.axes[0], a_c, f"±{a_c:.0f}°\n{L['catch']}", sym=True)
        self._ref(self.axes[1], th_lim, f"±{th_lim:.0f}° {L['brake']}", sym=True)
        self._ref(self.axes[1], th_trip, f"±{th_trip:.0f}° {L['trip']}", sym=True)
        self._ref(self.axes[2], CTRL.vmax, f"±{CTRL.vmax:.0f} V\n{L['sat']}", sym=True)
        self._ref(self.axes[3], I_TRIP, f"±{I_TRIP:.1f} A\n{L['trip']}", sym=True)
        self._ref(self.axes[4], CTRL.Er, f"Er = {CTRL.Er:.0f} J\n{L['er']}")
        self._ref(self.axes[4], E_HANG, f"{E_HANG:.3f} J\n{L['hang']}")

        self.axes[0].set_ylim(-185, 185)
        self.axes[0].set_yticks([-180, -90, 0, 90, 180])
        self.axes[1].set_ylim(-52, 52)
        self.axes[1].set_yticks([-45, 0, 45])
        self.axes[2].set_ylim(-13.5, 13.5)
        self.axes[2].set_yticks([-12, -6, 0, 6, 12])
        self.axes[3].set_ylim(-4.2, 4.2)
        self.axes[4].set_ylim(E_HANG - 0.06, 0.1)
        self.axes[0].set_xlim(0, self.args.window)

        # controls
        from matplotlib.widgets import Button, TextBox
        y, h = 0.045, 0.04
        specs = [(L["run"], self._on_run, 0.115), ("START", lambda _e: self.link.button("start"), 0.085),
                 ("STOP", lambda _e: self.link.button("stop"), 0.085), (L["reset"], self._on_reset, 0.085),
                 (L["save"], self._on_save, 0.13)]
        x, self.buttons = 0.035, []
        for label, cb, w in specs:
            b = Button(fig.add_axes([x, y, w, h]), label, color="#f3f3f3", hovercolor="#e2e2e2")
            b.label.set_fontsize(9)
            b.on_clicked(cb)
            self.buttons.append(b)
            x += w + 0.008
        self.btn_run = self.buttons[0]
        self.textbox = TextBox(fig.add_axes([x + 0.07, y, 0.965 - x - 0.07, h]), L["cmd"], initial="",
                               color="#ffffff", hovercolor="#f7f7f7")
        self.textbox.label.set_fontsize(9)
        self.textbox.on_submit(self._on_cmd)
        self.reply = fig.text(0.035, 0.012, "", fontsize=8.5, family="DejaVu Sans Mono", color=INK2)

    def _ref(self, ax, y, label, sym=False):
        """Reference line: dashed, secondary ink, named with its value in the right margin (off the data)."""
        for v in ((y, -y) if sym and y != 0 else (y,)):
            ax.axhline(v, color=INK2, lw=1.5, ls=(0, (6, 4)), zorder=2)
        ax.text(1.012, y, label, transform=ax.get_yaxis_transform(), ha="left", va="center",
                fontsize=7.5, color=INK2, linespacing=1.0, clip_on=False)

    # ------------------------------------------------------------------ actions
    def _on_run(self, _e):
        self.link.world(pause=not (self.link.paused is False))

    def _on_reset(self, _e):
        self.link.world(reset=True)

    def _on_cmd(self, text):
        text = text.strip()
        if text:
            self.link.command(text)
            self.textbox.set_val("")

    def _on_save(self, _e):
        out = ROOT / "sim/out"
        out.mkdir(parents=True, exist_ok=True)
        stem = out / time.strftime("gazebo_%Y%m%d_%H%M%S")
        self.save(stem.with_suffix(".png"))
        with open(stem.with_suffix(".csv"), "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(FIELDS)
            w.writerows(self.rows)
        self.status_note = self.L["saved"].format(p=stem.relative_to(ROOT)) + ".png/.csv"

    def save(self, path):
        self.fig.savefig(path, dpi=130, facecolor="white")

    # ------------------------------------------------------------------ data
    def ingest(self):
        for r in self.link.drain():
            if self.rows and r[F["t"]] < self.rows[-1][F["t"]] - 0.05:
                self.rows.clear()  # world reset: a new run starts at t = 0
                self.run_start = self.catch_t = None
                self.prev_state, self.prev_phase = ST_IDLE, None
            st, ph = r[F["app_state"]], phase_of(r[F["app_state"]], r[F["mode"]])
            if st == ST_RUN and self.prev_state != ST_RUN:
                self.run_start, self.catch_t = r[F["t"]], None
            if ph == "balance" and self.prev_phase == "swing" and self.catch_t is None:
                self.catch_t = r[F["t"]]
            self.prev_state, self.prev_phase = st, ph
            self.rows.append(r)
        if len(self.rows) > 400_000:  # ~1 h at 100 Hz
            del self.rows[:100_000]

    # ------------------------------------------------------------------ drawing
    def update(self, _frame=None):
        self.ingest()
        self._autoplay()
        self._beside_gazebo()
        W = self.args.window
        t_now = self.rows[-1][F["t"]] if self.rows else 0.0
        x0, x1 = (0.0, W) if t_now <= W else (t_now - W, t_now)
        n_win = int(W * 110) + 10
        d = np.array(self.rows[-n_win:], dtype=float) if self.rows else np.zeros((0, len(FIELDS)))
        if len(d):
            d = d[d[:, F["t"]] >= x0 - 0.05]
        t = d[:, F["t"]] if len(d) else np.zeros(0)

        alpha = np.degrees(d[:, F["alpha"]]) if len(d) else t
        ta, aa = t, alpha
        if len(alpha) > 1:  # break the line where alpha wraps at +-180 deg
            cut = np.where(np.abs(np.diff(alpha)) > 180.0)[0] + 1
            ta, aa = np.insert(t, cut, np.nan), np.insert(alpha, cut, np.nan)
        self.lines[0].set_data(ta, aa)
        series = [None, np.degrees(d[:, F["theta"]]) if len(d) else t, d[:, F["V"]] if len(d) else t,
                  d[:, F["i"]] if len(d) else t, d[:, F["E"]] if len(d) else t]
        for k in range(1, 5):
            self.lines[k].set_data(t, series[k])
        self.axes[0].set_xlim(x0, x1)
        if len(d):
            e = series[4]
            self.axes[4].set_ylim(min(E_HANG - 0.06, e.min() - 0.03), max(0.1, e.max() + 0.03))
            cur = series[3]
            lim = max(4.2, np.abs(cur).max() * 1.1)
            self.axes[3].set_ylim(-lim, lim)

        self._draw_phases(d)
        self._draw_text(d)
        self.fig.canvas.draw_idle()

    def _draw_phases(self, d):
        for s in self.spans:
            s.remove()
        self.spans = []
        if not len(d):
            return
        t = d[:, F["t"]]
        phases = [phase_of(s, m) for s, m in zip(d[:, F["app_state"]], d[:, F["mode"]])]
        x0, x1 = self.axes[0].get_xlim()
        strip = self.strip
        k = 0
        while k < len(phases):
            j = k
            while j + 1 < len(phases) and phases[j + 1] == phases[k]:
                j += 1
            ph = phases[k]
            if ph is not None:
                a, b = t[k], (t[j + 1] if j + 1 < len(t) else t[j])
                for ax in self.axes:
                    self.spans.append(ax.axvspan(a, b, color=PHASE_STYLE[ph], lw=0, zorder=0))
                self.spans.append(strip.axvspan(a, b, color=PHASE_EDGE[ph], lw=0))
                if (b - a) / max(x1 - x0, 1e-6) > 0.07:  # name only segments wide enough to hold it
                    label = self.L[ph] + (f"  {b - a:.2f} s" if ph == "swing" and j + 1 < len(t) else "")
                    self.spans.append(strip.text((max(a, x0) + min(b, x1)) / 2, 0.5, label, ha="center",
                                                 va="center", fontsize=8.5, weight="bold", color=INK,
                                                 clip_on=True))
            k = j + 1

    def _draw_text(self, d):
        L = self.L
        if len(d):
            r = d[-1]
            st, ph = int(r[F["app_state"]]), phase_of(r[F["app_state"]], r[F["mode"]])
            name = {ST_IDLE: L["idle"], ST_ARMING: L["arming"], ST_RUN: "RUN", ST_FAULT: "FAULT"}[st]
            label = name if ph in (None, "fault") else f"{name} · {L[ph]}"
            self.h_state.set_text(label)
            self.h_state.get_bbox_patch().set_facecolor(PHASE_STYLE.get(ph, "#eeeeee"))
            fl = int(r[F["faults"]])
            gz = {None: L["gz_wait"], True: L["gz_pause"], False: L["gz_run"]}[self.link.paused]
            self.h_info.set_text(f"t = {r[F['t']]:6.2f} s    RTF {self.link.rtf:4.2f}    {gz}    "
                                 f"{L['faults']}: {fault_names(fl) if fl else L['none']}")
            vals = (f"α = {math.degrees(r[F['alpha']]):+7.2f}°", f"θ = {math.degrees(r[F['theta']]):+6.2f}°",
                    f"V = {r[F['V']]:+6.2f} V", f"I = {r[F['i']]:+5.2f} A", f"E = {r[F['E']]:+6.3f} J")
            for txt, v in zip(self.readouts, vals):
                txt.set_text(v)
        else:
            self.h_state.set_text(L["gz_wait"] if self.link.paused is None else L["idle"])
            self.h_info.set_text(L["hint"])
        if self.run_start is not None and self.catch_t is not None:
            self.h_phase.set_text(L["swing_time"].format(a=self.run_start, b=self.catch_t,
                                                         d=self.catch_t - self.run_start))
        elif self.run_start is not None and self.prev_phase == "swing":
            self.h_phase.set_text(L["swing_now"].format(a=self.run_start))
        else:
            self.h_phase.set_text("")
        self.h_lcd.set_text(self.link.lcd or " " * 16 + "\n" + " " * 16)
        self.btn_run.label.set_text(L["pause"] if self.link.paused is False else L["run"])
        replies = self.link.last_replies()
        self.reply.set_text(self.status_note or (" | ".join(replies[-2:]) if replies else ""))

    def _autoplay(self):
        """--autoplay: unpause once the Gazebo GUI is up, so the run starts in view."""
        if self.autoplayed or self.link.paused is None:
            return
        now = time.monotonic()
        if self.gui_seen is None and (self.link.gui_ready() or now - self.t0_wall > 25.0):
            self.gui_seen = now
        if self.gui_seen is not None and now - self.gui_seen > 2.0:
            if self.link.paused:
                self.link.world(pause=False)
            self.autoplayed = True


    def _beside_gazebo(self):
        """--beside-gazebo: once the Gazebo window is mapped, take the screen space to its right.

        The window manager may ignore the position Gazebo asks for, so follow where it really is."""
        now = time.monotonic()
        if self.placed or now - self.last_probe < 0.5:
            return
        self.last_probe = now
        if now - self.t0_wall > 40.0:
            self.placed = True
            return
        gz, root = x11_geometry(["-name", "Gazebo Sim"]), x11_geometry(["-root"])
        if gz and root:
            x, y, w, h = gz
            left = x + w + 2
            if root[2] - left > 400:
                place_window(self.fig, f"{root[2] - left}x{h}+{left}+{max(y - 37, 0)}")
            self.placed = True


def x11_geometry(args: list[str]) -> tuple[int, int, int, int] | None:
    """(x, y, width, height) of an X11 window from xwininfo, None if unknown."""
    if not shutil.which("xwininfo"):
        return None
    try:
        out = subprocess.run(["xwininfo", *args], capture_output=True, text=True, timeout=1).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    vals = [re.search(rf"{k}:\s+(-?\d+)", out) for k in
            ("Absolute upper-left X", "Absolute upper-left Y", "Width", "Height")]
    return tuple(int(v.group(1)) for v in vals) if all(vals) else None


def place_window(fig, geometry: str):
    m = re.fullmatch(r"(\d+)x(\d+)\+(-?\d+)\+(-?\d+)", geometry or "")
    if not m:
        return
    w, h, x, y = map(int, m.groups())
    win = getattr(fig.canvas.manager, "window", None)
    backend = matplotlib.get_backend().lower()
    try:
        if "tk" in backend:
            win.wm_geometry(f"{w}x{h}+{x}+{y}")
        elif "qt" in backend:
            win.resize(w, h)
            win.move(x, y)
    except Exception:  # pragma: no cover - window managers may refuse
        pass


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--prefix", default="/rip", help="topic prefix of the plugin")
    ap.add_argument("--world", default="rotary_pendulum")
    ap.add_argument("--window", type=float, default=20.0, help="visible time span [s]")
    ap.add_argument("--geometry", default="", help="window WxH+X+Y (X11 / XWayland)")
    ap.add_argument("--autoplay", action="store_true", help="unpause Gazebo once its GUI is up")
    ap.add_argument("--beside-gazebo", action="store_true",
                    help="move next to the Gazebo window once it is up (X11 / XWayland, needs xwininfo)")
    ap.add_argument("--lang", choices=TEXT, default="vi")
    ap.add_argument("--save", default="", help="save a PNG once --duration s of sim time are received, then exit")
    ap.add_argument("--duration", type=float, default=8.0)
    args = ap.parse_args()

    if args.save:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    m = re.fullmatch(r"(\d+)x(\d+)\+.*", args.geometry)
    w, h = (int(m.group(1)), int(m.group(2))) if m else (900, 1150)
    fig = plt.figure(figsize=(w / 100, h / 100), dpi=100)
    try:
        fig.canvas.manager.set_window_title("RIP dashboard")
    except Exception:  # pragma: no cover
        pass
    dash = Dashboard(fig, GzLink(args.prefix, args.world), args)

    if args.save:
        t_end = time.monotonic() + args.duration * 3 + 30
        while time.monotonic() < t_end:
            time.sleep(0.1)
            dash.ingest()
            if dash.rows and dash.rows[-1][F["t"]] >= args.duration:
                break
        dash.update()
        dash.save(args.save)
        print(f"saved {args.save} ({len(dash.rows)} samples)")
        return 0

    place_window(fig, args.geometry)
    timer = fig.canvas.new_timer(interval=100)
    timer.add_callback(dash.update)
    timer.start()
    plt.show()
    return 0


if __name__ == "__main__":
    sys.exit(main())
