#!/usr/bin/env python3
"""
PID point-to-point moves for the two-link arm — the "PID" tab of arm_gui.py.

Moves the arm from wherever it is now to a Cartesian point (x, y):
  1. inverse kinematics turns (x, y) into joint targets (θ1, θ2);
  2. one PID loop per joint drives the output-shaft encoder angle to its target.
There is no trajectory planning: each joint's setpoint is a step to its final angle.

Frame (same as the arm drawing): origin at joint 1, +x along link 1 at 0° (the
power-on home), +y 90° counter-clockwise from that. Angles are positive CCW and
θ2 is measured relative to link 1. This assumes the "Invert motor/encoder" boxes
are set so positive degrees really are CCW.

Control law — the steppers are position-input actuators, so the PID output is a
joint speed that is integrated into the step target sent to the board:

    e = θ_target − θ_encoder                        [deg]
    v = Kp·e + Ki·∫e dt − Kd·dθ_encoder/dt          [deg/s]  clamped to the joint's max speed
    u ← u + v·dt                                    [deg]    sent as "M <steps1> <steps2>"

AccelStepper on the Mega is the inner loop that makes the motor follow u, limited by
the joint's max speed and acceleration. u is itself an integrator, so it is not allowed
to run more than LEAD_TICKS·|step speed|·dt + LEAD_MARGIN_DEG ahead of the stepper's
actual step position; otherwise, with a low acceleration setting, u winds up far past
the target while the motor is still accelerating and the arm overshoots badly. Because
the output is integrated, P alone already removes steady-state error from gravity
sag or missed steps (the loop is type 1). Ki adds disturbance rejection but also
overshoot. The derivative acts on the measurement (no kick when the target jumps)
and is low-pass filtered. Inside ±tolerance the output is zero (deadband), which
stops the loop hunting between encoder counts.

Two run modes:
  Simulation — 2-link rigid-body dynamics M(q)q̈ + C(q,q̇)q̇ + G(q) = τ, driven by a
               stiff spring (stepper + belt/gearbox) whose far end follows u with
               AccelStepper-like speed/acceleration limits. The stepper slips (missed
               steps) above a torque limit, and the encoder is quantized. Parameters
               are guesses in SimParams; edit them to match your arm.
  Hardware   — the same loop on the real arm, using encoder reports from the board.

When a move ends, step-response metrics (rise time, % overshoot, settling time, steady-state
error, IAE/ITAE, …) are computed per joint by pid_metrics.py, shown in the tab and its run
history table, and — for hardware runs by default — saved to pid_runs/ with error/response
plots, so different gains can be compared.

Disturbance: band-limited random noise can be added to the step command (hardware and
simulation) to test disturbance rejection — see Disturbance. The PID only sees its effect
through the encoders, like a real load disturbance. While it is on, a run lasts the full
Timeout; then the noise is switched off, the arm settles and the run ends.
"""
from __future__ import annotations

import json
import math
import os
import random
import subprocess
import sys
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

from pid_metrics import (RUNS_DIR, DisturbanceMetrics, StepMetrics, compute_disturbance_metrics,
                         compute_step_metrics, load_summary, save_run)
from pid_metrics import fmt_metric as _f

PID_CONFIG_PATH = Path(__file__).with_name("arm_pid_config.json")

ELBOW_CHOICES = {
    "Auto (least joint motion)": "auto",
    "θ₂ ≥ 0  (elbow bends CCW)": "positive",
    "θ₂ ≤ 0  (elbow bends CW)": "negative",
}
JOINT_COLORS = ("#1a5fb4", "#c64600")

# Anti-windup for the integrated step command u (see module docstring).
LEAD_TICKS = {"sim": 2.0, "hw": 3.0}  # u may lead the step position by this many ticks of travel
                                      # (hardware allows extra for the serial report latency)...
LEAD_MARGIN_DEG = 0.5                 # ...plus this margin, so a stopped motor can start moving

DIST_MAX_DEG = 10.0         # top of the disturbance amount slider (° RMS)
DIST_BW_RANGE = (0.02, 10.0)  # allowed disturbance bandwidth, Hz
DIST_RECOVER_MIN_S = 5.0    # after the noise stops, time allowed to settle (at least 4× settle time)


# =========================================================================== kinematics

def forward_kinematics(t1_deg: float, t2_deg: float, L1: float, L2: float):
    """Elbow and tip positions for joint angles in degrees (lengths in any unit)."""
    t1 = math.radians(t1_deg)
    t12 = math.radians(t1_deg + t2_deg)
    elbow = (L1 * math.cos(t1), L1 * math.sin(t1))
    tip = (elbow[0] + L2 * math.cos(t12), elbow[1] + L2 * math.sin(t12))
    return elbow, tip


def _nearest_in_range(angle: float, ref: float, lo: float, hi: float) -> float | None:
    """The equivalent of `angle` (±360° multiples) inside [lo, hi] closest to `ref`."""
    best = None
    for k in (-2, -1, 0, 1, 2):
        a = angle + 360.0 * k
        if lo - 1e-9 <= a <= hi + 1e-9 and (best is None or abs(a - ref) < abs(best - ref)):
            best = a
    return best


def inverse_kinematics(x: float, y: float, L1: float, L2: float,
                       limits: tuple[tuple[float, float], tuple[float, float]],
                       current: tuple[float, float], elbow: str = "auto") -> tuple[float, float]:
    """Joint angles [deg] that put the tip at (x, y).

    limits  ((min1, max1), (min2, max2)) in degrees
    current present joint angles, used to choose between the two elbow solutions
    elbow   "auto" (least joint motion), "positive" (θ2 ≥ 0) or "negative" (θ2 ≤ 0)
    Raises ValueError if the point is out of reach or needs angles outside the limits.
    """
    r = math.hypot(x, y)
    r_min, r_max = abs(L1 - L2), L1 + L2
    if r > r_max + 1e-9 or r < r_min - 1e-9:
        raise ValueError(f"({x:g}, {y:g}) mm is {r:.1f} mm from joint 1; the arm reaches "
                         f"{r_min:g}–{r_max:g} mm")
    c2 = max(-1.0, min(1.0, (r * r - L1 * L1 - L2 * L2) / (2 * L1 * L2)))
    signs = {"auto": (1, -1), "positive": (1,), "negative": (-1,)}[elbow]
    raw, candidates = [], []
    for sign in signs:
        s2 = sign * math.sqrt(max(0.0, 1 - c2 * c2))
        t2 = math.degrees(math.atan2(s2, c2))
        t1 = math.degrees(math.atan2(y, x) - math.atan2(L2 * s2, L1 + L2 * c2))
        raw.append((t1, t2))
        a1 = _nearest_in_range(t1, current[0], *limits[0])
        a2 = _nearest_in_range(t2, current[1], *limits[1])
        if a1 is not None and a2 is not None:
            candidates.append((a1, a2))
    if not candidates:
        sols = " or ".join(f"(θ₁ {a:+.1f}°, θ₂ {b:+.1f}°)" for a, b in raw)
        (lo1, hi1), (lo2, hi2) = limits
        raise ValueError(f"({x:g}, {y:g}) mm needs {sols}, outside the joint limits "
                         f"J1 {lo1:g}…{hi1:g}°, J2 {lo2:g}…{hi2:g}°")
    return min(candidates, key=lambda c: max(abs(c[0] - current[0]), abs(c[1] - current[1])))


# =========================================================================== PID

@dataclass
class PIDGains:
    kp: float = 4.0   # 1/s    — deg/s of command per deg of error
    ki: float = 0.5   # 1/s²
    kd: float = 0.0   # —      — deg/s of command per deg/s of joint speed


class JointPID:
    """Velocity-output PID with derivative on measurement, deadband and anti-windup."""

    D_FILTER_TAU = 0.1  # s, first-order low-pass on the measured joint speed

    def __init__(self) -> None:
        self.gains = PIDGains()
        self.reset(0.0)

    def reset(self, meas: float) -> None:
        self.integral = 0.0
        self.prev_meas = meas
        self.rate = 0.0
        self.p = self.i = self.d = self.out = 0.0

    def update(self, setpoint: float, meas: float, dt: float, out_limit: float, deadband: float) -> float:
        g = self.gains
        e = setpoint - meas
        alpha = dt / (self.D_FILTER_TAU + dt)
        self.rate += alpha * ((meas - self.prev_meas) / dt - self.rate)
        self.prev_meas = meas

        self.p = g.kp * e
        self.d = -g.kd * self.rate
        if abs(e) <= deadband:                 # on target: hold still, keep the integral
            self.i = g.ki * self.integral
            self.out = 0.0
            return 0.0

        unsat = self.p + g.ki * self.integral + self.d
        # Anti-windup: integrate only while unsaturated, or when the error pulls out of saturation.
        if abs(unsat) < out_limit or unsat * e < 0:
            self.integral += e * dt
        if g.ki > 0:
            cap = out_limit / g.ki
            self.integral = max(-cap, min(cap, self.integral))
        self.i = g.ki * self.integral
        self.out = max(-out_limit, min(out_limit, self.p + self.i + self.d))
        return self.out


# =========================================================================== disturbance

class Disturbance:
    """Random position disturbance for each joint, added to the step command.

    Band-limited (first-order low-pass filtered) white noise — an Ornstein–Uhlenbeck process:
        d ← a·d + σ·√(1 − a²)·N(0, 1),   a = exp(−dt/τ),  τ = 1 / (2π·bandwidth)
    Its steady-state RMS is σ (the "amount") whatever dt is, so it behaves the same on
    hardware (uneven ~50 ms samples) and in simulation. Bandwidth sets how fast it wanders.
    """

    def __init__(self) -> None:
        self.value = [0.0, 0.0]

    def reset(self) -> None:
        self.value = [0.0, 0.0]

    def step(self, dt: float, amount: float, bandwidth_hz: float, joints: list[bool]) -> None:
        a = math.exp(-dt * 2 * math.pi * bandwidth_hz)
        kick = amount * math.sqrt(max(0.0, 1 - a * a))
        for i in range(2):
            noise = random.gauss(0.0, 1.0) * kick if (joints[i] and amount > 0) else 0.0
            self.value[i] = a * self.value[i] + noise   # with the amount at 0 it decays smoothly


# =========================================================================== simulator

@dataclass
class SimParams:
    """Guesses for the simulated arm. Edit to match your hardware."""
    m_link1: float = 0.10       # kg, link 1 structure (uniform rod)
    m_elbow: float = 0.30       # kg, point mass at the end of link 1 (joint-2 motor, pulleys, bolts)
    m_link2: float = 0.06       # kg, link 2 structure (uniform rod)
    m_tip: float = 0.05         # kg, point mass at the tip (end effector / payload)
    stiffness: tuple[float, float] = (300.0, 150.0)  # N·m/rad, stepper + belt + gearbox seen at the joint
    damping: tuple[float, float] = (0.4, 0.15)       # N·m·s/rad at the joint
    torque_limit: tuple[float, float] = (1.2, 0.6)   # N·m at the joint before the stepper slips
    gravity: bool = True        # True: arm moves in a vertical plane with −y down
    g: float = 9.81
    dt: float = 0.0005          # s, integration step


def _link_props(m_rod: float, m_end: float, L: float) -> tuple[float, float, float]:
    """Mass, COM distance from the joint, and inertia about the COM of a rod with a point mass at its end."""
    m = m_rod + m_end
    if m <= 0:
        return 0.0, 0.0, 0.0
    lc = (m_rod * L / 2 + m_end * L) / m
    inertia = m_rod * L * L / 12 + m_rod * (L / 2 - lc) ** 2 + m_end * (L - lc) ** 2
    return m, lc, inertia


class ArmSimulator:
    """Planar 2-link arm driven through stiff springs by position-commanded steppers."""

    def __init__(self, joints, params: SimParams, start_deg: list[float]):
        self.joints = joints
        self.p = params
        self.L1 = joints[0].link_mm / 1000.0
        self.L2 = joints[1].link_mm / 1000.0
        self.m1, self.lc1, self.I1 = _link_props(params.m_link1, params.m_elbow, self.L1)
        self.m2, self.lc2, self.I2 = _link_props(params.m_link2, params.m_tip, self.L2)
        self.t = 0.0
        self.q = [math.radians(a) for a in start_deg]
        self.qd = [0.0, 0.0]
        # Start at rest in equilibrium: each stepper is wound up by G/k so the encoder reads start_deg.
        G = self._gravity(self.q)
        self.motor = [start_deg[i] + math.degrees(G[i] / params.stiffness[i]) for i in range(2)]  # step count, deg
        self.motor_v = [0.0, 0.0]
        self.target = list(self.motor)
        self.slip = [0.0, 0.0]            # rotor offset from the step count after missed steps, deg
        self.slip_events = [0, 0]
        # One electrical cycle (4 full steps) of the motor, seen at the joint.
        self.slip_cycle = [4.0 * j.microsteps / j.steps_per_deg for j in joints]

    def _gravity(self, q) -> tuple[float, float]:
        if not self.p.gravity:
            return 0.0, 0.0
        g = self.p.g
        g2 = self.m2 * self.lc2 * g * math.cos(q[0] + q[1])
        return (self.m1 * self.lc1 + self.m2 * self.L1) * g * math.cos(q[0]) + g2, g2

    def set_command(self, deg: list[float]) -> None:
        self.target = list(deg)

    def step(self, duration: float) -> None:
        n = max(1, int(math.ceil(duration / self.p.dt)))
        h = duration / n
        for _ in range(n):
            self._substep(h)
        self.t += duration

    def _substep(self, h: float) -> None:
        p = self.p
        tau = [0.0, 0.0]
        for i, j in enumerate(self.joints):
            # Step count chases the target like AccelStepper: speed and acceleration limited.
            err = self.target[i] - self.motor[i]
            v = self.motor_v[i]
            v_des = math.copysign(min(j.max_speed, math.sqrt(2 * j.accel * abs(err))), err)
            v += max(-j.accel * h, min(j.accel * h, v_des - v))
            if abs(err) <= abs(v) * h and abs(v) <= 2 * j.accel * h:
                self.motor[i], v = self.target[i], 0.0
            else:
                self.motor[i] += v * h
            self.motor_v[i] = v

            # Drive spring between the stepper's field angle and the link.
            k = p.stiffness[i]
            delta = math.radians(self.motor[i] + self.slip[i]) - self.q[i]
            if abs(k * delta) > p.torque_limit[i]:
                # Past pull-out torque: the rotor falls back into the nearest detent (missed steps).
                cyc = math.radians(self.slip_cycle[i])
                n = round(delta / cyc)
                if n:
                    self.slip[i] -= n * self.slip_cycle[i]
                    self.slip_events[i] += abs(n)
                    delta -= n * cyc
            tau[i] = max(-p.torque_limit[i], min(p.torque_limit[i], k * delta)) - p.damping[i] * self.qd[i]

        # M(q) q̈ + C(q, q̇) q̇ + G(q) = τ
        q1, q2 = self.q
        qd1, qd2 = self.qd
        c2, s2 = math.cos(q2), math.sin(q2)
        m1, m2, lc1, lc2, L1 = self.m1, self.m2, self.lc1, self.lc2, self.L1
        M11 = m1 * lc1 ** 2 + m2 * (L1 ** 2 + lc2 ** 2 + 2 * L1 * lc2 * c2) + self.I1 + self.I2
        M12 = m2 * (lc2 ** 2 + L1 * lc2 * c2) + self.I2
        M22 = m2 * lc2 ** 2 + self.I2
        hh = m2 * L1 * lc2 * s2
        G1, G2 = self._gravity(self.q)
        r1 = tau[0] - (-hh * qd2 * qd1 - hh * (qd1 + qd2) * qd2) - G1
        r2 = tau[1] - (hh * qd1 * qd1) - G2
        det = M11 * M22 - M12 * M12
        qdd1 = (M22 * r1 - M12 * r2) / det
        qdd2 = (-M12 * r1 + M11 * r2) / det
        # Semi-implicit Euler (stable for the stiff drive springs at this step size).
        self.qd = [qd1 + qdd1 * h, qd2 + qdd2 * h]
        self.q = [q1 + self.qd[0] * h, q2 + self.qd[1] * h]

    def joint_deg(self) -> list[float]:
        return [math.degrees(a) for a in self.q]

    def encoder_deg(self) -> list[float]:
        out = []
        for a, j in zip(self.q, self.joints):
            cpd = j.counts_per_deg
            out.append(math.floor(math.degrees(a) * cpd + 0.5) / cpd)
        return out


# =========================================================================== live plot

def _nice_step(span: float, n: int) -> float:
    raw = max(span, 1e-9) / max(n, 1)
    mag = 10 ** math.floor(math.log10(raw))
    for m in (1, 2, 2.5, 5, 10):
        if raw <= m * mag:
            return m * mag
    return 10 * mag


class StripChart(tk.Canvas):
    """Minimal stacked time-series plot (no matplotlib needed).

    panels: list of dicts {"title", "unit", "series": [(times, values, color, dash, label)],
                           "zero": bool, "band": float | None, "min_span": float}
    """

    def __init__(self, parent, **kw):
        super().__init__(parent, bg="white", highlightthickness=1, highlightbackground="#ccc", **kw)
        self.panels: list[dict] = []
        self.t_max = 5.0
        self.bind("<Configure>", lambda _e: self.redraw())

    def plot(self, panels: list[dict], t_max: float) -> None:
        self.panels = panels
        self.t_max = max(t_max, 1e-3)
        self.redraw()

    def redraw(self) -> None:
        self.delete("all")
        w, h = self.winfo_width(), self.winfo_height()
        if w < 150 or h < 100:
            return
        if not self.panels:
            self.create_text(w / 2, h / 2, text="Run a move to see the live plot", fill="#999")
            return
        small = ("TkDefaultFont", 8)
        Lm, Rm, Tm, Bm, gap = 64, 14, 10, 32, 30
        n = len(self.panels)
        ph = (h - Tm - Bm - gap * (n - 1)) / n
        pw = w - Lm - Rm
        t_max = self.t_max
        t_step = _nice_step(t_max, 8)

        def X(t):
            return Lm + pw * t / t_max

        for k, panel in enumerate(self.panels):
            y0 = Tm + k * (ph + gap)
            y1 = y0 + ph
            vals = [v for s in panel["series"] for v in s[1]]
            lo, hi = (min(vals), max(vals)) if vals else (-1.0, 1.0)
            band = panel.get("band")
            if panel.get("zero"):
                lo, hi = min(lo, 0.0), max(hi, 0.0)
            if band:
                lo, hi = min(lo, -band), max(hi, band)
            min_span = panel.get("min_span", 1.0)
            if hi - lo < min_span:
                mid = (hi + lo) / 2
                lo, hi = mid - min_span / 2, mid + min_span / 2
            pad = (hi - lo) * 0.08
            lo, hi = lo - pad, hi + pad

            def Y(v, lo=lo, hi=hi, y1=y1):
                return y1 - ph * (v - lo) / (hi - lo)

            if band:
                self.create_rectangle(Lm, Y(band), Lm + pw, Y(-band), fill="#e6f4e6", outline="")
            step = _nice_step(hi - lo, 4)
            for m in range(math.ceil(lo / step), math.floor(hi / step) + 1):
                v = round(m * step, 10)
                yy = Y(v)
                self.create_line(Lm, yy, Lm + pw, yy, fill="#eeeeee")
                self.create_text(Lm - 6, yy, text=f"{v:g}", anchor="e", fill="#666", font=small)
            for m in range(int(t_max / t_step + 1e-9) + 1):
                tt = round(m * t_step, 10)
                xx = X(tt)
                self.create_line(xx, y0, xx, y1, fill="#f3f3f3")
                if k == n - 1:
                    self.create_text(xx, y1 + 4, text=f"{tt:g}", anchor="n", fill="#666", font=small)
            if lo < 0 < hi:
                self.create_line(Lm, Y(0), Lm + pw, Y(0), fill="#999")
            self.create_rectangle(Lm, y0, Lm + pw, y1, outline="#bbb")
            self.create_text(Lm + 6, y0 + 4, anchor="nw", text=panel["title"],
                             font=("TkDefaultFont", 9, "bold"), fill="#333")
            self.create_text(16, (y0 + y1) / 2, text=panel.get("unit", ""), angle=90, fill="#666", font=small)

            for ts, vs, color, dash, _label in panel["series"]:
                if len(ts) < 2:
                    continue
                stride = max(1, len(ts) // max(int(pw), 1))
                coords: list[float] = []
                for idx in range(0, len(ts), stride):
                    coords += [X(ts[idx]), Y(vs[idx])]
                coords += [X(ts[-1]), Y(vs[-1])]
                self.create_line(*coords, fill=color, width=2 if dash is None else 1.5, dash=dash)

            lx = Lm + pw - 8                       # legend, right-aligned
            for _ts, _vs, color, dash, label in reversed(panel["series"]):
                tid = self.create_text(lx, y0 + 6, text=label, anchor="ne", fill="#444", font=small)
                x_left = self.bbox(tid)[0]
                self.create_line(x_left - 22, y0 + 12, x_left - 4, y0 + 12, fill=color, width=2, dash=dash)
                lx = x_left - 32
        self.create_text(Lm + pw / 2, h - 4, text="time (s)", anchor="s", fill="#666", font=small)


# =========================================================================== GUI tab

class PIDTab(ttk.Frame):
    """The PID tab. `app` is the ArmApp from arm_gui.py; ArmApp calls tick() every TICK_MS."""

    def __init__(self, parent, app):
        super().__init__(parent, padding=8)
        self.app = app
        self.pids = [JointPID(), JointPID()]
        self.sim_params = SimParams()
        self.sim: ArmSimulator | None = None
        self.running = False
        self.run_mode = "sim"
        self.joints = None                       # joint configs captured at the start of a run
        self.target_deg: list[float] | None = None
        self.target_xy = (0.0, 0.0)
        self.preview_deg: list[float] | None = None
        self.cmd_deg = [0.0, 0.0]
        self.last_out = [0.0, 0.0]
        self.last_meas = [0.0, 0.0]
        self.tol, self.settle, self.timeout = 0.3, 0.5, 20.0
        self.t = 0.0
        self._ticks = 0
        self._view_geom = None
        self.metrics: list[StepMetrics] | None = None   # of the last finished run
        self.run_gains: list[dict] = []                  # gains at the start of the run
        self.gains_changed = False                       # gains edited during the run
        self._save_results: list[tuple[str, str]] = []   # ("ok"|"error", text) from the save thread
        self._save_lock = threading.Lock()
        self.dist = Disturbance()
        self.dist_metrics: list[DisturbanceMetrics | None] = [None, None]
        self.applied_dist = [0.0, 0.0]   # disturbance actually added to the last command sent
        self.recovering = False          # noise switched off at the end of a disturbance test
        self.dist_used = False
        self._reset_log()
        self._build(self._load_cfg())
        self.after(200, self._preview_ik)

    @property
    def controls_hardware(self) -> bool:
        """True while a PID move owns the real arm (ArmApp suspends sliders and auto-correction)."""
        return self.running and self.run_mode == "hw"

    # ---------------------------------------------------------------- config

    def _load_cfg(self) -> dict:
        cfg = {"x": 150.0, "y": 120.0, "elbow": "auto", "mode": "sim", "gravity": True,
               "tol": 0.3, "settle": 0.5, "timeout": 20.0, "plot": "error",
               "save_hw": True, "save_sim": False,
               "dist_amp": 0.0, "dist_bw": 0.5, "dist_joints": [True, True],
               "gains": [asdict(PIDGains()), asdict(PIDGains())]}
        if PID_CONFIG_PATH.exists():
            try:
                raw = json.loads(PID_CONFIG_PATH.read_text())
                for key in cfg:
                    if key in raw:
                        cfg[key] = raw[key]
                cfg["gains"] = [asdict(PIDGains(**{k: float(v) for k, v in g.items()
                                                   if k in PIDGains.__dataclass_fields__}))
                                for g in cfg["gains"][:2]]
                if len(cfg["gains"]) != 2:
                    raise ValueError("need gains for two joints")
            except (OSError, ValueError, TypeError, AttributeError) as e:
                print(f"Ignoring bad PID config {PID_CONFIG_PATH}: {e}")
                cfg["gains"] = [asdict(PIDGains()), asdict(PIDGains())]
        return cfg

    def save(self) -> None:
        def num(var, default):
            try:
                return float(var.get())
            except ValueError:
                return default
        data = {
            "x": num(self.x_var, 150.0), "y": num(self.y_var, 120.0),
            "elbow": ELBOW_CHOICES.get(self.elbow_var.get(), "auto"),
            "mode": self.mode_var.get(), "gravity": self.gravity_var.get(),
            "tol": num(self.tol_var, 0.3), "settle": num(self.settle_var, 0.5),
            "timeout": num(self.timeout_var, 20.0), "plot": self.plot_var.get(),
            "save_hw": self.save_hw_var.get(), "save_sim": self.save_sim_var.get(),
            "dist_amp": round(self.dist_amp_var.get(), 2), "dist_bw": self._dist_bandwidth(),
            "dist_joints": [v.get() for v in self.dist_joint_vars],
            "gains": [{k: num(v, d) for k, v, d in zip(("kp", "ki", "kd"), row, (4.0, 0.5, 0.0))}
                      for row in self.gain_vars],
        }
        try:
            PID_CONFIG_PATH.write_text(json.dumps(data, indent=2))
        except OSError as e:
            self.app._log(f"Could not save PID config: {e}")

    # ---------------------------------------------------------------- UI

    def _build(self, cfg: dict) -> None:
        pad = {"padx": 4, "pady": 2}
        left = ttk.Frame(self)
        left.pack(side="left", fill="y")
        right = ttk.Frame(self)
        right.pack(side="left", fill="both", expand=True, padx=(10, 0))

        # --- target point
        tf = ttk.LabelFrame(left, text="Target point (mm)", padding=6)
        tf.pack(fill="x")
        self.x_var = tk.StringVar(value=f"{cfg['x']:g}")
        self.y_var = tk.StringVar(value=f"{cfg['y']:g}")
        ttk.Label(tf, text="X").grid(row=0, column=0, sticky="w", **pad)
        xe = ttk.Entry(tf, textvariable=self.x_var, width=9)
        xe.grid(row=0, column=1, sticky="w", **pad)
        ttk.Label(tf, text="Y").grid(row=0, column=2, sticky="w", **pad)
        ye = ttk.Entry(tf, textvariable=self.y_var, width=9)
        ye.grid(row=0, column=3, sticky="w", **pad)
        for e in (xe, ye):
            e.bind("<Return>", lambda _e: self._preview_ik())
        ttk.Label(tf, text="Elbow").grid(row=1, column=0, sticky="w", **pad)
        elbow_label = next((k for k, v in ELBOW_CHOICES.items() if v == cfg["elbow"]), next(iter(ELBOW_CHOICES)))
        self.elbow_var = tk.StringVar(value=elbow_label)
        ec = ttk.Combobox(tf, textvariable=self.elbow_var, values=list(ELBOW_CHOICES), state="readonly", width=26)
        ec.grid(row=1, column=1, columnspan=3, sticky="w", **pad)
        ec.bind("<<ComboboxSelected>>", lambda _e: self._preview_ik())
        ttk.Button(tf, text="Solve IK", command=self._preview_ik).grid(row=2, column=0, columnspan=2,
                                                                      sticky="w", **pad)
        self.ik_var = tk.StringVar()
        ttk.Label(tf, textvariable=self.ik_var, foreground="#555", wraplength=330, justify="left").grid(
            row=3, column=0, columnspan=4, sticky="w", **pad)

        # --- run mode
        mf = ttk.LabelFrame(left, text="Run on", padding=6)
        mf.pack(fill="x", pady=(8, 0))
        self.mode_var = tk.StringVar(value=cfg["mode"] if cfg["mode"] in ("sim", "hw") else "sim")
        ttk.Radiobutton(mf, text="Simulation", value="sim", variable=self.mode_var).grid(
            row=0, column=0, sticky="w", **pad)
        ttk.Radiobutton(mf, text="Hardware (encoder feedback)", value="hw", variable=self.mode_var).grid(
            row=0, column=1, sticky="w", **pad)
        self.gravity_var = tk.BooleanVar(value=bool(cfg["gravity"]))
        ttk.Checkbutton(mf, text="Simulate gravity (arm in a vertical plane, −y down)",
                        variable=self.gravity_var).grid(row=1, column=0, columnspan=2, sticky="w", **pad)

        # --- gains and settings
        gf = ttk.LabelFrame(left, text="PID gains  (output = joint speed in °/s)", padding=6)
        gf.pack(fill="x", pady=(8, 0))
        for c, head in enumerate(("", "Kp [1/s]", "Ki [1/s²]", "Kd [–]")):
            ttk.Label(gf, text=head, foreground="#555").grid(row=0, column=c, **pad)
        self.gain_vars: list[list[tk.StringVar]] = []
        for i in range(2):
            ttk.Label(gf, text=f"Joint {i + 1}", foreground=JOINT_COLORS[i]).grid(row=i + 1, column=0,
                                                                                sticky="w", **pad)
            row = []
            for c, key in enumerate(("kp", "ki", "kd")):
                v = tk.StringVar(value=f"{cfg['gains'][i][key]:g}")
                ttk.Entry(gf, textvariable=v, width=8).grid(row=i + 1, column=c + 1, **pad)
                row.append(v)
            self.gain_vars.append(row)
        self.tol_var = tk.StringVar(value=f"{cfg['tol']:g}")
        self.settle_var = tk.StringVar(value=f"{cfg['settle']:g}")
        self.timeout_var = tk.StringVar(value=f"{cfg['timeout']:g}")
        for r, (label, var) in enumerate((("Tolerance / deadband (°)", self.tol_var),
                                          ("Settle time (s)", self.settle_var),
                                          ("Timeout (s)", self.timeout_var)), start=3):
            ttk.Label(gf, text=label).grid(row=r, column=0, columnspan=2, sticky="w", **pad)
            ttk.Entry(gf, textvariable=var, width=8).grid(row=r, column=2, sticky="w", **pad)
        ttk.Button(gf, text="Apply gains", command=self._apply_gains).grid(row=6, column=0, columnspan=2,
                                                                          sticky="w", **pad)
        ttk.Label(gf, text="(applies live during a move)", foreground="#888").grid(
            row=6, column=2, columnspan=2, sticky="w", **pad)

        # --- disturbance
        df = ttk.LabelFrame(left, text="Disturbance  (random noise acting on the joints)", padding=6)
        df.pack(fill="x", pady=(8, 0))
        ttk.Label(df, text="Amount (° RMS)").grid(row=0, column=0, sticky="sw", **pad)
        try:
            amp0 = min(max(float(cfg["dist_amp"]), 0.0), DIST_MAX_DEG)
        except (TypeError, ValueError):
            amp0 = 0.0
        self.dist_amp_var = tk.DoubleVar(value=amp0)
        tk.Scale(df, from_=0.0, to=DIST_MAX_DEG, resolution=0.1, orient="horizontal",
                 variable=self.dist_amp_var, length=190, command=lambda _v: self._on_dist_change()
                 ).grid(row=0, column=1, columnspan=3, sticky="we", **pad)
        ttk.Label(df, text="Bandwidth (Hz)").grid(row=1, column=0, sticky="w", **pad)
        self.dist_bw_var = tk.StringVar(value=f"{cfg['dist_bw']:g}")
        ttk.Entry(df, textvariable=self.dist_bw_var, width=6).grid(row=1, column=1, sticky="w", **pad)
        joints_on = list(cfg["dist_joints"])[:2] if isinstance(cfg["dist_joints"], list) else [True, True]
        self.dist_joint_vars = [tk.BooleanVar(value=bool(v)) for v in (joints_on + [True, True])[:2]]
        for i, v in enumerate(self.dist_joint_vars):
            ttk.Checkbutton(df, text=f"J{i + 1}", variable=v).grid(row=1, column=2 + i, sticky="w", **pad)
        ttk.Label(df, text="0 = off. Added to the step command, so the PID only sees it through the "
                           "encoders. Changes apply live. While it's on, a run lasts the full Timeout, "
                           "then the noise stops and the arm settles.",
                  foreground="#888", wraplength=330, justify="left").grid(row=2, column=0, columnspan=4,
                                                                          sticky="w", **pad)

        # --- run / stop
        rf = ttk.Frame(left, padding=(0, 8, 0, 0))
        rf.pack(fill="x")
        self.run_btn = ttk.Button(rf, text="Move to point", command=self.start)
        self.run_btn.pack(side="left")
        ttk.Button(rf, text="Stop", command=lambda: self.stop("Stopped by user")).pack(side="left", padx=8)
        self.status_var = tk.StringVar(value="Idle")
        ttk.Label(left, textvariable=self.status_var, wraplength=340, justify="left").pack(anchor="w", pady=(4, 0))

        # --- performance reports
        sf = ttk.LabelFrame(left, text="Performance reports", padding=6)
        sf.pack(fill="x", pady=(8, 0))
        self.save_hw_var = tk.BooleanVar(value=bool(cfg["save_hw"]))
        self.save_sim_var = tk.BooleanVar(value=bool(cfg["save_sim"]))
        ttk.Checkbutton(sf, text="Save a report for each hardware run", variable=self.save_hw_var,
                        command=self.save).pack(anchor="w")
        ttk.Checkbutton(sf, text="Save a report for each simulation run", variable=self.save_sim_var,
                        command=self.save).pack(anchor="w")
        ttk.Label(sf, text="Each report: pid_runs/<run>/report.png (error + response plots and "
                           "metrics table), metrics.csv, data.csv; all runs in pid_runs/summary.csv",
                  foreground="#888", wraplength=330, justify="left").pack(anchor="w", pady=(2, 4))
        ttk.Button(sf, text="Open reports folder", command=self._open_reports).pack(anchor="w")

        # --- top of right column: readouts (left) and workspace view (right)
        top = ttk.Frame(right)
        top.pack(fill="x")
        info = ttk.Frame(top)
        info.pack(side="left", fill="both", expand=True)
        vf = ttk.Frame(top)
        vf.pack(side="right", padx=(8, 0))
        ttk.Label(vf, text="Workspace — click to pick a point", foreground="#555").pack(anchor="w")
        self.view = tk.Canvas(vf, width=250, height=210, bg="white", highlightthickness=1,
                              highlightbackground="#ccc")
        self.view.pack()
        self.view.bind("<Configure>", lambda _e: self._draw_view())
        self.view.bind("<Button-1>", self._on_view_click)

        mono = ("TkFixedFont", 10)
        self.read_vars = [tk.StringVar(value=f"J{i + 1}  —") for i in range(2)]
        for i, v in enumerate(self.read_vars):
            ttk.Label(info, textvariable=v, font=mono, foreground=JOINT_COLORS[i]).pack(anchor="w")
        self.result_var = tk.StringVar()
        ttk.Label(info, textvariable=self.result_var, foreground="#333", justify="left",
                  wraplength=520).pack(anchor="w", pady=(6, 4))
        ttk.Label(info, text="Arm view: solid = arm now (blue real, green simulated), grey dashed = target pose, "
                             "red × = target point", foreground="#888", wraplength=520,
                  justify="left").pack(anchor="w", side="bottom")
        pf = ttk.Frame(right)
        pf.pack(fill="x")
        ttk.Label(pf, text="Plot:").pack(side="left")
        self.plot_var = tk.StringVar(value=cfg["plot"] if cfg["plot"] in ("error", "angle") else "error")
        ttk.Radiobutton(pf, text="Error (target − encoder)", value="error", variable=self.plot_var,
                        command=self._redraw_plot).pack(side="left", padx=6)
        ttk.Radiobutton(pf, text="Target vs encoder", value="angle", variable=self.plot_var,
                        command=self._redraw_plot).pack(side="left")
        self.chart = StripChart(right, width=560, height=320)
        self.chart.pack(fill="both", expand=True, pady=(4, 0))

        # --- run history: one row per joint per run, newest first
        hf = ttk.LabelFrame(right, text="Run history — performance by gains (newest first)", padding=4)
        hf.pack(fill="x", pady=(6, 0))
        cols = [("run", "Run", 112), ("mode", "Mode", 40), ("joint", "J", 24), ("kp", "Kp", 44),
                ("ki", "Ki", 44), ("kd", "Kd", 44), ("step", "Step °", 56), ("rise", "Rise s", 56),
                ("os", "OS %", 50), ("settle", "Settle s", 60), ("ess", "Ess °", 56), ("iae", "IAE", 56),
                ("dist", "Dist °", 48), ("erms", "RMS e °", 56), ("outcome", "Outcome", 90)]
        self.history = ttk.Treeview(hf, columns=[c for c, *_ in cols], show="headings", height=6)
        for c, head, width in cols:
            self.history.heading(c, text=head)
            self.history.column(c, width=width, anchor="center", stretch=c == "outcome")
        sb = ttk.Scrollbar(hf, orient="vertical", command=self.history.yview)
        self.history.configure(yscrollcommand=sb.set)
        self.history.pack(side="left", fill="x", expand=True)
        sb.pack(side="left", fill="y")
        self.history.bind("<Double-1>", self._open_history_row)
        for row in load_summary():
            self._add_history_row(row)

    # ---------------------------------------------------------------- inputs

    def _read_settings(self) -> tuple[list[PIDGains], float, float, float]:
        def num(var, name):
            try:
                f = float(var.get())
            except ValueError:
                raise ValueError(f"{name} must be a number") from None
            if not math.isfinite(f):
                raise ValueError(f"{name} must be finite")
            return f

        gains = []
        for i, row in enumerate(self.gain_vars):
            vals = [num(v, f"Joint {i + 1} {n}") for v, n in zip(row, ("Kp", "Ki", "Kd"))]
            if any(v < 0 for v in vals):
                raise ValueError(f"Joint {i + 1}: gains must be ≥ 0")
            if vals[0] == 0 and vals[1] == 0:
                raise ValueError(f"Joint {i + 1}: Kp or Ki must be greater than 0")
            gains.append(PIDGains(*vals))
        tol = num(self.tol_var, "Tolerance")
        settle = num(self.settle_var, "Settle time")
        timeout = num(self.timeout_var, "Timeout")
        res = max(1 / j.counts_per_deg for j in self.app.joints)
        if tol < res:
            raise ValueError(f"Tolerance must be at least one encoder count ({res:.3f}°), "
                             f"or the loop can never settle")
        if settle < 0 or timeout <= 0:
            raise ValueError("Settle time must be ≥ 0 and timeout > 0")
        return gains, tol, settle, timeout

    def _read_xy(self) -> tuple[float, float]:
        try:
            return float(self.x_var.get()), float(self.y_var.get())
        except ValueError:
            raise ValueError("X and Y must be numbers (mm)") from None

    def _solve(self) -> tuple[float, float]:
        x, y = self._read_xy()
        j1, j2 = self.app.joints
        return inverse_kinematics(x, y, j1.link_mm, j2.link_mm,
                                  ((j1.min_deg, j1.max_deg), (j2.min_deg, j2.max_deg)),
                                  tuple(self._current_angles()),
                                  ELBOW_CHOICES.get(self.elbow_var.get(), "auto"))

    def _preview_ik(self) -> None:
        try:
            t1, t2 = self._solve()
            self.preview_deg = [t1, t2]
            self.ik_var.set(f"IK: θ₁ = {t1:+.2f}°,  θ₂ = {t2:+.2f}°")
        except ValueError as e:
            self.preview_deg = None
            self.ik_var.set(str(e))
        self._draw_view()

    def _apply_gains(self) -> None:
        try:
            gains, tol, settle, timeout = self._read_settings()
        except ValueError as e:
            messagebox.showerror("Invalid PID settings", str(e))
            return
        for pid, g in zip(self.pids, gains):
            pid.gains = g                      # keeps the integrator state
        self.tol, self.settle, self.timeout = tol, settle, timeout
        self.save()
        if self.running:
            self.gains_changed = True          # the run's metrics no longer belong to one gain set
            self.status_var.set(self.status_var.get().split("  ·")[0] + "  · gains updated")

    def _current_angles(self) -> list[float]:
        """Where the arm is now: encoder if connected, else step count, else the last simulated pose."""
        app = self.app
        if app.ready and app.link.connected:
            if app.enc_counts is not None:
                return [j.enc_to_deg(c) for j, c in zip(app.joints, app.enc_counts)]
            return [j.steps_to_deg(s) for j, s in zip(app.joints, app.actual_steps)]
        if self.sim is not None:
            return self.sim.encoder_deg()
        return [0.0, 0.0]

    # ---------------------------------------------------------------- run control

    def start(self) -> None:
        if self.running:
            return
        app = self.app
        try:
            target = self._solve()
            gains, tol, settle, timeout = self._read_settings()
        except ValueError as e:
            messagebox.showerror("Can't start PID move", str(e))
            return
        try:
            float(self.dist_bw_var.get())
        except ValueError:
            messagebox.showerror("Can't start PID move", "Disturbance bandwidth must be a number (Hz)")
            return
        mode = self.mode_var.get()
        if mode == "hw":
            if not (app.link.connected and app.ready):
                messagebox.showerror("Not connected", "Connect to the board first, or choose Simulation.")
                return
            if not app.enabled:
                messagebox.showerror("Motors disabled", "Enable the motors first.")
                return
            if app.enc_counts is None:
                messagebox.showerror("No encoders", "The board isn't reporting encoder counts.")
                return
            if any(app.moving):
                messagebox.showwarning("Arm moving", "Wait for the arm to stop first.")
                return
            meas = [j.enc_to_deg(c) for j, c in zip(app.joints, app.enc_counts)]
            self.cmd_deg = [j.steps_to_deg(s) for j, s in zip(app.joints, app.actual_steps)]
            self.prev_step_pos = list(self.cmd_deg)
            self.last_sample = app.last_report_time
            self.t0 = time.time()
        else:
            self.sim_params.gravity = self.gravity_var.get()
            self.sim = ArmSimulator(app.joints, self.sim_params, self._current_angles())
            meas = self.sim.encoder_deg()
            self.cmd_deg = list(self.sim.motor)
            self.last_time = time.monotonic()

        self.joints = app.joints
        for pid, g, m in zip(self.pids, gains, meas):
            pid.gains = g
            pid.reset(m)
        self.tol, self.settle, self.timeout = tol, settle, timeout
        self.target_deg = list(target)
        self.preview_deg = list(target)
        self.target_xy = self._read_xy()
        self.run_gains = [asdict(g) for g in gains]
        self.gains_changed = False
        self.run_started = datetime.now()
        self.metrics = None
        self.dist_metrics = [None, None]
        self.dist.reset()
        self.applied_dist = [0.0, 0.0]
        self.recovering = False
        self.dist_used = False
        self.dist_start_amp = self.dist_amp_var.get()
        self.dist_max_amp = 0.0
        self.dist_amp_changed = False
        self.inside_since: float | None = None
        self.last_out = [0.0, 0.0]
        self.t = 0.0
        self._reset_log()
        self._record(0.0, meas)
        self.run_mode = mode
        self.running = True
        self.run_btn.configure(state="disabled")
        self.result_var.set("")
        self.status_var.set(f"{'Simulating' if mode == 'sim' else 'Moving'}: "
                            f"θ₁ {meas[0]:+.2f}° → {target[0]:+.2f}°,  θ₂ {meas[1]:+.2f}° → {target[1]:+.2f}°")
        self.save()
        if mode == "hw":
            app._update_controls()
            app._log(f"PID: moving to ({self.target_xy[0]:g}, {self.target_xy[1]:g}) mm = "
                     f"({target[0]:+.2f}°, {target[1]:+.2f}°)")
        self._redraw_plot()

    def stop(self, reason: str, halt: bool = True, finished: bool = False) -> None:
        """End the move. halt: tell the board to decelerate (hardware). finished: reached target."""
        if not self.running:
            return
        was_hw = self.run_mode == "hw"
        self.running = False
        self.run_btn.configure(state="normal")
        self.status_var.set(reason)
        if was_hw:
            if finished:
                self.app._resume_manual_after_pid()
            else:
                if halt and self.app.link.connected:
                    self.app.link.send("S")
                self.app._update_controls()
            self.app._log(f"PID: {reason}")
        outcome = ("reached target" if finished else
                   "timed out" if reason.startswith("Timed out") else "stopped early")
        if self.dist_used:
            outcome = ("disturbance test complete" if finished else f"{outcome} (disturbance test)")
        self._finish_run(outcome)
        self._update_result()
        self._redraw_plot()
        self._draw_view()

    def tick(self) -> None:
        """Called by ArmApp every TICK_MS."""
        self._ticks += 1
        self._poll_save_results()
        if not self.running:
            if self._ticks % 4 == 0:
                self._draw_view()
            return

        if self.run_mode == "sim":
            now = time.monotonic()
            dt = min(max(now - self.last_time, 1e-3), 0.2)
            self.last_time = now
            # The step position includes the disturbance; the anti-windup clamp needs it without.
            self._control(self.sim.encoder_deg(), dt,
                          [m - d for m, d in zip(self.sim.motor, self.applied_dist)], self.sim.motor_v)
            self._advance_disturbance(dt)
            self.sim.set_command(self._command_with_disturbance())
            self.sim.step(dt)
            self.t += dt
            meas = self.sim.encoder_deg()
        else:
            app = self.app
            if not (app.link.connected and app.ready and app.enabled):
                self.stop("Stopped: board disconnected or motors disabled", halt=False)
                return
            if app.enc_counts is None or app.last_report_time <= self.last_sample:
                if time.time() - max(self.last_sample, self.t0) > 1.0:
                    self.stop("Stopped: no encoder reports from the board for 1 s")
                return                          # wait for a fresh encoder sample
            dt = min(max(app.last_report_time - self.last_sample, 1e-3), 0.3)
            self.last_sample = app.last_report_time
            meas = [j.enc_to_deg(c) for j, c in zip(app.joints, app.enc_counts)]
            step_pos = [j.steps_to_deg(s) for j, s in zip(self.joints, app.actual_steps)]
            step_vel = [(p - q) / dt for p, q in zip(step_pos, self.prev_step_pos)]
            self.prev_step_pos = step_pos
            self._control(meas, dt, [p - d for p, d in zip(step_pos, self.applied_dist)], step_vel)
            self._advance_disturbance(dt)
            steps = [j.deg_to_steps(u) for j, u in zip(self.joints, self._command_with_disturbance())]
            app.link.send(f"M {steps[0]} {steps[1]}")
            self.t = app.last_report_time - self.t0

        self._record(self.t, meas)
        self._update_readouts(meas)
        self._redraw_plot()
        if self._ticks % 2 == 0:
            self._draw_view()
        self._check_done(meas)

    def _control(self, meas: list[float], dt: float, step_pos: list[float], step_vel: list[float]) -> None:
        """One PID update. step_pos/step_vel: the stepper's actual step position [deg] and speed [deg/s]."""
        for i, j in enumerate(self.joints):
            v = self.pids[i].update(self.target_deg[i], meas[i], dt, j.max_speed, self.tol)
            u = self.cmd_deg[i] + v * dt
            lead = LEAD_TICKS[self.run_mode] * abs(step_vel[i]) * dt + LEAD_MARGIN_DEG
            u = min(max(u, step_pos[i] - lead), step_pos[i] + lead)
            self.cmd_deg[i] = min(max(u, j.min_deg), j.max_deg)
            self.last_out[i] = v

    def _check_done(self, meas: list[float]) -> None:
        if self._dist_on():
            # The arm can't settle while being pushed around: run for the full Timeout, then
            # switch the noise off and let it settle (the recovery phase).
            self.inside_since = None
            if self.t >= self.timeout:
                self.recovering = True
                self.recover_until = self.t + max(DIST_RECOVER_MIN_S, 4 * self.settle)
                self.status_var.set(f"Disturbance test: noise off at {self.t:.1f} s — letting the arm settle…")
                if self.run_mode == "hw":
                    self.app._log("PID: disturbance test time up — noise off, settling")
            return
        errs = [self.target_deg[i] - meas[i] for i in range(2)]
        if all(abs(e) <= self.tol for e in errs):
            if self.inside_since is None:
                self.inside_since = self.t
            elif self.t - self.inside_since >= self.settle:
                what = "Disturbance test complete — settled" if self.dist_used else "Reached target"
                self.stop(f"{what} — inside ±{self.tol:g}° from t = {self.inside_since:.2f} s",
                          finished=True)
                return
        else:
            self.inside_since = None
        if self.recovering and self.t >= self.recover_until:
            self.stop(f"Timed out: didn't settle within {self.recover_until - self.timeout:.0f} s "
                      f"after the disturbance stopped")
        elif not self.recovering and self.t >= self.timeout:
            self.stop(f"Timed out after {self.timeout:g} s without settling — try more Kp/Ki "
                      f"or a larger tolerance")

    # ---------------------------------------------------------------- disturbance

    def _dist_bandwidth(self) -> float:
        try:
            bw = float(self.dist_bw_var.get())
        except ValueError:
            bw = 0.5
        return min(max(bw, DIST_BW_RANGE[0]), DIST_BW_RANGE[1]) if math.isfinite(bw) else 0.5

    def _dist_on(self) -> bool:
        """Noise is being injected now (amount > 0 on at least one joint, not in recovery)."""
        return (self.running and not self.recovering and self.dist_amp_var.get() > 0
                and any(v.get() for v in self.dist_joint_vars))

    def _on_dist_change(self) -> None:
        if self.running and abs(self.dist_amp_var.get() - self.dist_start_amp) > 1e-9:
            self.dist_amp_changed = True

    def _advance_disturbance(self, dt: float) -> None:
        if self.recovering:
            self.dist.reset()                  # noise off: hand the arm a clean command to settle on
            return
        on = self._dist_on()
        amount = self.dist_amp_var.get() if on else 0.0
        self.dist.step(dt, amount, self._dist_bandwidth(), [v.get() for v in self.dist_joint_vars])
        if on:
            self.dist_used = True
            self.dist_max_amp = max(self.dist_max_amp, amount)

    def _command_with_disturbance(self) -> list[float]:
        """PID command plus disturbance, kept inside the joint limits. Records what was applied."""
        out = []
        for i, j in enumerate(self.joints):
            c = min(max(self.cmd_deg[i] + self.dist.value[i], j.min_deg), j.max_deg)
            self.applied_dist[i] = c - self.cmd_deg[i]
            out.append(c)
        return out

    # ---------------------------------------------------------------- performance metrics

    def _finish_run(self, outcome: str) -> None:
        """Compute step-response metrics for the run that just ended, record and save them."""
        if len(self.log_t) < 3 or self.log_t[-1] <= 0:
            self.metrics = None
            return
        self.metrics = [compute_step_metrics(self.log_t, self.log_meas[i], self.target_deg[i],
                                             self.tol, self.settle) for i in range(2)]
        self.dist_metrics = [compute_disturbance_metrics(self.log_t, self.log_e[i], self.log_dist[i],
                                                         self.log_dist_on, self.metrics[i].settling_band_deg)
                             if self.dist_used else None for i in range(2)]
        info = self._run_info(outcome)
        for i, m in enumerate(self.metrics):
            self._add_history_row({
                "run": info["run"], "mode": info["mode"], "joint": i + 1, **info["gains"][i],
                "step_deg": f"{m.step_deg:+.2f}", "rise_time_s": _f(m.rise_time_s, "{:.3f}"),
                "overshoot_pct": _f(m.overshoot_pct, "{:.1f}"),
                "settling_time_s": _f(m.settling_time_s, "{:.3f}"),
                "ss_error_deg": f"{m.ss_error_deg:+.3f}", "iae": f"{m.iae:.3f}",
                "dist_amp_deg": (f"{self.dist_max_amp:g}" if self.dist_used and info["disturbance"]["joints"][i]
                                 else ""),
                "err_rms_deg": (f"{self.dist_metrics[i].err_rms_deg:.3f}" if self.dist_metrics[i] else ""),
                "outcome": info["outcome"]})
        if not (self.save_hw_var.get() if self.run_mode == "hw" else self.save_sim_var.get()):
            return
        series = {"target": self.log_sp, "encoder": self.log_meas, "error": self.log_e, "cmd": self.log_cmd,
                  "dist": self.log_dist}
        series = {k: [list(s) for s in v] for k, v in series.items()}
        series["dist_on"] = list(self.log_dist_on)
        data = (info, list(self.log_t), series, list(self.metrics), list(self.dist_metrics))

        def work():
            try:
                folder = save_run(*data)
                result = ("ok", f"Report saved: pid_runs/{folder.name}/report.png")
            except Exception as e:       # report to the GUI rather than dying silently in the thread
                result = ("error", f"Could not save run report: {e}")
            with self._save_lock:
                self._save_results.append(result)

        # Plotting takes ~1 s; keep the GUI (and a following hardware move) responsive.
        threading.Thread(target=work, daemon=True).start()

    def _run_info(self, outcome: str) -> dict:
        j1, j2 = self.joints
        _, tip = forward_kinematics(self.last_meas[0], self.last_meas[1], j1.link_mm, j2.link_mm)
        notes = []
        if self.gains_changed:
            notes.append("gains were changed during the run; metrics are for the starting gains")
        if self.dist_used:
            notes.append("overshoot/peak/settling include the disturbance — compare clean step response "
                         "with noise off, rejection with the disturbance rows")
        if self.dist_used and self.dist_amp_changed:
            notes.append("disturbance amount was changed during the run")
        if self.run_mode == "sim":
            notes.append(f"simulation, gravity {'on' if self.sim_params.gravity else 'off'}")
        info = {
            "run": self.run_started.strftime("%Y%m%d-%H%M%S"),
            "timestamp": self.run_started.strftime("%Y-%m-%d %H:%M:%S"),
            "mode": self.run_mode,
            "outcome": outcome + (" (gains changed)" if self.gains_changed else ""),
            "gains": self.run_gains,
            "target_xy": list(self.target_xy),
            "target_deg": list(self.target_deg),
            "tol_deg": self.tol, "settle_window_s": self.settle, "timeout_s": self.timeout,
            "duration_s": self.log_t[-1],
            "tip_error_mm": math.hypot(tip[0] - self.target_xy[0], tip[1] - self.target_xy[1]),
            "joints": [{"ratio": j.ratio, "microsteps": j.microsteps, "max_speed_dps": j.max_speed,
                        "accel_dps2": j.accel, "link_mm": j.link_mm, "encoder_ppr": j.encoder_ppr}
                       for j in self.joints],
            "notes": "; ".join(notes),
            "disturbance": ({"amplitude_deg_rms_at_start": self.dist_start_amp,
                             "max_amplitude_deg_rms": self.dist_max_amp,
                             "bandwidth_hz": self._dist_bandwidth(),
                             "joints": [v.get() for v in self.dist_joint_vars],
                             "applied_to": "step command (position disturbance at the motor)"}
                            if self.dist_used else None),
        }
        if self.run_mode == "sim" and self.sim is not None:
            info["slip_events"] = list(self.sim.slip_events)
        return info

    def _poll_save_results(self) -> None:
        with self._save_lock:
            results, self._save_results = self._save_results, []
        for kind, text in results:
            self.app._log(f"PID: {text}")
            if not self.running:
                self.status_var.set(self.status_var.get().split("\n")[0] + "\n" + text)
            if kind == "error":
                messagebox.showerror("Report not saved", text)

    def _add_history_row(self, row: dict) -> None:
        values = [row.get("run", ""), row.get("mode", ""), row.get("joint", ""),
                  row.get("kp", ""), row.get("ki", ""), row.get("kd", ""), row.get("step_deg", ""),
                  row.get("rise_time_s", "") or "—", row.get("overshoot_pct", "") or "—",
                  row.get("settling_time_s", "") or "—", row.get("ss_error_deg", ""),
                  row.get("iae", ""), row.get("dist_amp_deg", "") or "—",
                  row.get("err_rms_deg", "") or "—", row.get("outcome", "")]
        self.history.insert("", 0, values=[f"{v:g}" if isinstance(v, float) else v for v in values],
                            tags=(row.get("folder", ""),))

    def _open_path(self, path: Path) -> None:
        try:
            if sys.platform == "darwin":
                subprocess.Popen(["open", str(path)])
            elif os.name == "nt":
                os.startfile(path)  # type: ignore[attr-defined]
            else:
                subprocess.Popen(["xdg-open", str(path)])
        except OSError as e:
            messagebox.showerror("Can't open", str(e))

    def _open_reports(self) -> None:
        RUNS_DIR.mkdir(exist_ok=True)
        self._open_path(RUNS_DIR)

    def _open_history_row(self, _event) -> None:
        """Double-click a history row: open that run's report (if it was saved)."""
        sel = self.history.selection()
        if not sel:
            return
        run = str(self.history.item(sel[0], "values")[0])
        matches = sorted(RUNS_DIR.glob(f"{run}_*/report.png")) if RUNS_DIR.exists() else []
        if matches:
            self._open_path(matches[-1])
        else:
            messagebox.showinfo("No report", "That run wasn't saved (or its report is still being written). "
                                             "Turn on saving in 'Performance reports'.")

    # ---------------------------------------------------------------- logging / display

    def _reset_log(self) -> None:
        self.log_t: list[float] = []
        self.log_e = [[], []]
        self.log_sp = [[], []]
        self.log_meas = [[], []]
        self.log_cmd = [[], []]
        self.log_dist = [[], []]
        self.log_dist_on: list[bool] = []

    def _record(self, t: float, meas: list[float]) -> None:
        self.last_meas = list(meas)
        self.log_t.append(t)
        for i in range(2):
            e = self.target_deg[i] - meas[i]
            self.log_e[i].append(e)
            self.log_sp[i].append(self.target_deg[i])
            self.log_meas[i].append(meas[i])
            self.log_cmd[i].append(self.cmd_deg[i])
            self.log_dist[i].append(self.applied_dist[i])
        self.log_dist_on.append(self._dist_on())

    def _update_readouts(self, meas: list[float]) -> None:
        for i in range(2):
            e = self.target_deg[i] - meas[i]
            self.read_vars[i].set(f"J{i + 1}  target {self.target_deg[i]:+7.2f}°  enc {meas[i]:+7.2f}°  "
                                  f"err {e:+6.2f}°  cmd {self.cmd_deg[i]:+7.2f}°  out {self.last_out[i]:+5.1f}°/s"
                                  + (f"  dist {self.applied_dist[i]:+5.2f}°" if self.dist_used else ""))

    def _update_result(self) -> None:
        if not self.log_t:
            return
        meas = self.last_meas
        j1, j2 = self.joints
        _, tip = forward_kinematics(meas[0], meas[1], j1.link_mm, j2.link_mm)
        tip_err = math.hypot(tip[0] - self.target_xy[0], tip[1] - self.target_xy[1])
        lines = []
        if self.metrics:
            for i, m in enumerate(self.metrics):
                lines.append(f"Joint {i + 1}: rise {_f(m.rise_time_s, '{:.2f} s')}, "
                             f"overshoot {_f(m.overshoot_pct, '{:.1f} %')} ({_f(m.overshoot_deg, '{:.2f}°')}), "
                             f"settling {_f(m.settling_time_s, '{:.2f} s')} (±{m.settling_band_deg:.2f}°), "
                             f"steady-state error {m.ss_error_deg:+.2f}°, IAE {m.iae:.2f}°·s")
        else:
            lines += [f"Joint {i + 1}: final error {self.target_deg[i] - meas[i]:+.2f}°" for i in range(2)]
        for i, dm in enumerate(self.dist_metrics):
            if dm:
                ratio = f", rejection ratio {dm.rejection_ratio:.2f}" if dm.rejection_ratio is not None else ""
                lines.append(f"Joint {i + 1} under disturbance ({dm.window_s:.1f} s): error RMS "
                             f"{dm.err_rms_deg:.2f}°, max {dm.err_max_deg:.2f}° vs disturbance RMS "
                             f"{dm.dist_rms_deg:.2f}°{ratio}")
        lines.append(f"Tip at ({tip[0]:.1f}, {tip[1]:.1f}) mm — {tip_err:.2f} mm from the target point")
        if self.run_mode == "sim" and self.sim is not None and any(self.sim.slip_events):
            lines.append(f"Simulated missed-step events: J1 {self.sim.slip_events[0]}, "
                         f"J2 {self.sim.slip_events[1]} (torque limit exceeded)")
        self.result_var.set("\n".join(lines))

    def _redraw_plot(self) -> None:
        if not self.log_t:
            self.chart.plot([], 5.0)
            return
        t = self.log_t
        panels = []
        for i in range(2):
            if self.plot_var.get() == "error":
                panels.append({"title": f"Joint {i + 1} error  (target − encoder)", "unit": "deg",
                               "series": ([(t, self.log_dist[i], "#7a4ea8", (3, 2), "disturbance")]
                                          if any(self.log_dist[i]) else [])
                                         + [(t, self.log_e[i], JOINT_COLORS[i], None, "error")],
                               "zero": True, "band": self.tol, "min_span": 4 * self.tol})
            else:
                panels.append({"title": f"Joint {i + 1} angle", "unit": "deg",
                               "series": [(t, self.log_sp[i], "#888888", (6, 4), "target"),
                                          (t, self.log_cmd[i], "#b0b0b0", (2, 3), "step cmd"),
                                          (t, self.log_meas[i], JOINT_COLORS[i], None, "encoder")],
                               "min_span": 2.0})
        self.chart.plot(panels, max(t[-1], 2.0))

    def _display_angles(self) -> list[float]:
        app_live = self.app.ready and self.app.link.connected
        if self.sim is not None and ((self.running and self.run_mode == "sim") or not app_live):
            return self.sim.joint_deg()
        return self._current_angles()

    def _draw_view(self) -> None:
        c = self.view
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 60 or h < 60:
            return
        j1, j2 = self.app.joints
        L1, L2 = j1.link_mm, j2.link_mm
        ox, oy = w / 2, h / 2
        s = (min(w, h) / 2 - 12) / (L1 + L2)
        self._view_geom = (ox, oy, s)
        ro, ri = (L1 + L2) * s, abs(L1 - L2) * s
        c.create_oval(ox - ro, oy - ro, ox + ro, oy + ro, outline="#cfd8e3", fill="#f6f9fd")
        c.create_oval(ox - ri, oy - ri, ox + ri, oy + ri, outline="#cfd8e3", fill="white")
        c.create_line(ox, oy, ox + ro + 8, oy, fill="#ccc", arrow="last")
        c.create_line(ox, oy, ox, oy - ro - 8, fill="#ccc", arrow="last")
        c.create_text(ox + ro + 4, oy + 8, text="x", fill="#999")
        c.create_text(ox + 8, oy - ro - 4, text="y", fill="#999")

        def draw(t1, t2, color, width, dash=None):
            (ex, ey), (tx, ty) = forward_kinematics(t1, t2, L1, L2)
            pts = [ox, oy, ox + ex * s, oy - ey * s, ox + tx * s, oy - ty * s]
            c.create_line(*pts, fill=color, width=width, dash=dash, capstyle="round", joinstyle="round")
            for x, y in ((pts[0], pts[1]), (pts[2], pts[3])):
                c.create_oval(x - 4, y - 4, x + 4, y + 4, fill="white", outline=color, width=2)

        if self.preview_deg is not None:
            draw(*self.preview_deg, "#9a9a9a", 5, dash=(6, 4))
        a = self._display_angles()
        draw(a[0], a[1], "#26a269" if self.sim is not None and a == self.sim.joint_deg() else "#1a5fb4", 5)
        try:
            x, y = self._read_xy()
            px, py = ox + x * s, oy - y * s
            c.create_line(px - 6, py - 6, px + 6, py + 6, fill="#c01c28", width=2)
            c.create_line(px - 6, py + 6, px + 6, py - 6, fill="#c01c28", width=2)
        except ValueError:
            pass
        label = "simulated arm" if self.sim is not None and a == self.sim.joint_deg() else "real arm"
        c.create_text(6, 6, anchor="nw", text=label, fill="#888", font=("TkDefaultFont", 8))

    def _on_view_click(self, ev) -> None:
        if self._view_geom is None or self.running:
            return
        ox, oy, s = self._view_geom
        self.x_var.set(f"{round((ev.x - ox) / s * 2) / 2:g}")
        self.y_var.set(f"{round((oy - ev.y) / s * 2) / 2:g}")
        self._preview_ik()