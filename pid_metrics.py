#!/usr/bin/env python3
"""
Step-response performance metrics and saved run reports for the PID tab (arm_pid.py).

Every PID move is a step in each joint's setpoint, from the encoder angle at the start
(y0) to the IK target (r). For each joint, from the encoder samples y(t):

  Rise time        10 % → 90 % of the step (linear interpolation between samples)
  Delay time       0 → 50 % of the step
  Peak time        time of the largest excursion past the target (only if it overshoots)
  Overshoot        (peak − r) / |r − y0| · 100 %, and in degrees
  Settling time    time after which |e| stays inside the settling band until the run ends.
                   Band = ±2 % of the step, widened to the PID tolerance if that is larger
                   (a ±2 % band can be finer than one encoder count on small moves).
  Final error      r − y at the last sample
  Steady-state err mean of r − y over the last settle-window seconds of the run
  Max |error|      after the response first reaches the target (0 if it never does)
  IAE / ISE / ITAE ∫|e| dt, ∫e² dt, ∫t·|e| dt  — single-number costs for comparing gains

Disturbance runs (random noise added to the step command, see arm_pid.Disturbance) also get,
over the window where the noise was on and the joint had first reached its settling band:
  Disturbance RMS / peak   of the applied disturbance (commanded, in joint degrees)
  Error RMS / max |error|  while the noise was acting
  Rejection ratio          error RMS / disturbance RMS — 1 ≈ no rejection, smaller is better

Reports are written to pid_runs/<timestamp>_<mode>_<gains>/:
  report.png   error and response plots for both joints, plus the metrics table
  metrics.csv  the metrics table
  data.csv     the raw time series (target, encoder, error, step command, disturbance per joint)
  info.json    run settings: gains, target, tolerance, outcome, …
and one row per joint is appended to pid_runs/summary.csv for comparing gains across runs.
"""
from __future__ import annotations

import csv
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

RUNS_DIR = Path(__file__).with_name("pid_runs")
SUMMARY_PATH = RUNS_DIR / "summary.csv"
SETTLE_PCT = 2.0          # settling band as % of the step size (min: the PID tolerance)
JOINT_COLORS = ("#1a5fb4", "#c64600")


@dataclass
class StepMetrics:
    start_deg: float
    target_deg: float
    step_deg: float
    rise_time_s: float | None
    delay_time_s: float | None
    peak_time_s: float | None
    peak_deg: float | None
    overshoot_pct: float | None
    overshoot_deg: float | None
    settling_band_deg: float
    settling_time_s: float | None
    final_error_deg: float
    ss_error_deg: float
    max_error_after_target_deg: float
    iae: float
    ise: float
    itae: float


@dataclass
class DisturbanceMetrics:
    t_start_s: float
    t_end_s: float
    window_s: float
    dist_rms_deg: float
    dist_peak_deg: float
    err_rms_deg: float
    err_max_deg: float
    rejection_ratio: float | None


# (field, label, unit, format) — order of the metrics table in the report and metrics.csv
TABLE_ROWS = [
    ("start_deg", "Start angle", "°", "{:+.2f}"),
    ("target_deg", "Target angle", "°", "{:+.2f}"),
    ("step_deg", "Step size", "°", "{:+.2f}"),
    ("rise_time_s", "Rise time (10–90 %)", "s", "{:.3f}"),
    ("delay_time_s", "Delay time (to 50 %)", "s", "{:.3f}"),
    ("peak_time_s", "Peak time", "s", "{:.3f}"),
    ("overshoot_pct", "Percent overshoot", "%", "{:.1f}"),
    ("overshoot_deg", "Overshoot", "°", "{:.2f}"),
    ("settling_band_deg", "Settling band (±)", "°", "{:.2f}"),
    ("settling_time_s", "Settling time", "s", "{:.3f}"),
    ("final_error_deg", "Final error", "°", "{:+.3f}"),
    ("ss_error_deg", "Steady-state error", "°", "{:+.3f}"),
    ("max_error_after_target_deg", "Max |error| after reaching target", "°", "{:.2f}"),
    ("iae", "IAE  ∫|e|dt", "°·s", "{:.3f}"),
    ("ise", "ISE  ∫e²dt", "°²·s", "{:.3f}"),
    ("itae", "ITAE  ∫t|e|dt", "°·s²", "{:.3f}"),
]
DIST_ROWS = [
    ("window_s", "Disturbance window (on and settled)", "s", "{:.2f}"),
    ("dist_rms_deg", "Disturbance RMS (applied)", "°", "{:.3f}"),
    ("dist_peak_deg", "Disturbance peak", "°", "{:.2f}"),
    ("err_rms_deg", "Error RMS under disturbance", "°", "{:.3f}"),
    ("err_max_deg", "Max |error| under disturbance", "°", "{:.2f}"),
    ("rejection_ratio", "Rejection ratio (error RMS / disturbance RMS)", "", "{:.2f}"),
]


def fmt_metric(value, fmt: str) -> str:
    return "—" if value is None else fmt.format(value)


def _crossing_time(t: list[float], yn: list[float], level: float) -> float | None:
    """First time the normalized response reaches `level` (linear interpolation)."""
    for k, v in enumerate(yn):
        if v >= level:
            if k == 0:
                return t[0]
            v0 = yn[k - 1]
            frac = (level - v0) / (v - v0) if v != v0 else 1.0
            return t[k - 1] + frac * (t[k] - t[k - 1])
    return None


def compute_step_metrics(t: list[float], y: list[float], target: float, tol: float,
                         settle_window: float) -> StepMetrics:
    """Metrics for one joint. t [s] from the start of the move, y = encoder angle [deg]."""
    if len(t) != len(y) or not t:
        raise ValueError("need matching, non-empty time and angle series")
    y0 = y[0]
    step = target - y0
    e = [target - v for v in y]

    # Integral costs (trapezoid; samples may be unevenly spaced on hardware)
    iae = ise = itae = 0.0
    for k in range(1, len(t)):
        dt = t[k] - t[k - 1]
        iae += 0.5 * (abs(e[k]) + abs(e[k - 1])) * dt
        ise += 0.5 * (e[k] ** 2 + e[k - 1] ** 2) * dt
        itae += 0.5 * (t[k] * abs(e[k]) + t[k - 1] * abs(e[k - 1])) * dt

    band = max(SETTLE_PCT / 100.0 * abs(step), tol)
    last_out = max((k for k, v in enumerate(e) if abs(v) > band), default=-1)
    if last_out == -1:
        settling = t[0]
    elif last_out == len(e) - 1:
        settling = None                      # still outside the band when the run ended
    else:
        settling = t[last_out + 1]

    t_end = t[-1]
    window = [v for tt, v in zip(t, e) if tt >= t_end - settle_window] or [e[-1]]
    ss = sum(window) / len(window)

    rise = delay = peak_t = peak = os_pct = os_deg = None
    max_after = 0.0
    if abs(step) > tol:                      # a real step: response-shape metrics make sense
        yn = [(v - y0) / step for v in y]    # 0 at the start, 1 at the target
        t10, t50, t90 = (_crossing_time(t, yn, lv) for lv in (0.1, 0.5, 0.9))
        if t10 is not None and t90 is not None:
            rise = t90 - t10
        delay = t50
        k_pk = max(range(len(yn)), key=lambda k: yn[k])
        excess = yn[k_pk] - 1.0
        os_pct = max(0.0, excess * 100.0)
        os_deg = max(0.0, excess * abs(step))
        if excess > 0:
            peak_t, peak = t[k_pk], y[k_pk]
        t100 = _crossing_time(t, yn, 1.0)
        if t100 is not None:
            max_after = max(abs(v) for tt, v in zip(t, e) if tt >= t100)

    return StepMetrics(start_deg=y0, target_deg=target, step_deg=step, rise_time_s=rise,
                       delay_time_s=delay, peak_time_s=peak_t, peak_deg=peak, overshoot_pct=os_pct,
                       overshoot_deg=os_deg, settling_band_deg=band, settling_time_s=settling,
                       final_error_deg=e[-1], ss_error_deg=ss, max_error_after_target_deg=max_after,
                       iae=iae, ise=ise, itae=itae)


def compute_disturbance_metrics(t: list[float], e: list[float], d: list[float], on: list[bool],
                                band: float) -> DisturbanceMetrics | None:
    """Disturbance rejection for one joint: samples where the noise was on (on[k]), from the
    first such sample where |e| was inside the settling band (i.e. after the step transient)."""
    start = next((k for k in range(len(t)) if on[k] and abs(e[k]) <= band), None)
    if start is None:
        return None
    idx = [k for k in range(start, len(t)) if on[k]]
    if len(idx) < 3:
        return None
    rms = lambda xs: math.sqrt(sum(x * x for x in xs) / len(xs))
    d_rms = rms([d[k] for k in idx])
    e_rms = rms([e[k] for k in idx])
    return DisturbanceMetrics(t_start_s=t[idx[0]], t_end_s=t[idx[-1]], window_s=t[idx[-1]] - t[idx[0]],
                              dist_rms_deg=d_rms, dist_peak_deg=max(abs(d[k]) for k in idx),
                              err_rms_deg=e_rms, err_max_deg=max(abs(e[k]) for k in idx),
                              rejection_ratio=e_rms / d_rms if d_rms > 1e-9 else None)


# =========================================================================== saving

SUMMARY_FIELDS = ["run", "timestamp", "mode", "outcome", "joint", "kp", "ki", "kd", "tol_deg",
                  "target_x_mm", "target_y_mm", "duration_s", "tip_error_mm",
                  *(f for f, *_ in TABLE_ROWS), "dist_amp_deg", "dist_bw_hz",
                  *(f for f, *_ in DIST_ROWS), "notes", "folder"]


def _g(v: float) -> str:
    return f"{v:g}".replace("-", "m")


def run_folder_name(info: dict) -> str:
    gains = "_".join(f"J{i + 1}-{_g(g['kp'])}-{_g(g['ki'])}-{_g(g['kd'])}" for i, g in enumerate(info["gains"]))
    dist = info.get("disturbance")
    suffix = f"_dist{_g(dist['max_amplitude_deg_rms'])}" if dist else ""
    return f"{info['run']}_{info['mode']}_{gains}{suffix}"


def _migrate_summary() -> None:
    """Rewrite summary.csv with the current columns if it was written by an older version."""
    with open(SUMMARY_PATH, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames == SUMMARY_FIELDS:
            return
        rows = list(reader)
    with open(SUMMARY_PATH, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)


def save_run(info: dict, t: list[float], series: dict, metrics: list[StepMetrics],
             dist_metrics: list[DisturbanceMetrics | None] | None = None) -> Path:
    """Write the run folder and append to summary.csv. Returns the folder.

    info    run settings (see PIDTab._run_info); must include "run" (timestamp id) and "mode"
    series  per-joint lists: {"target", "encoder", "error", "cmd", "dist": [[..], [..]]}
            plus "dist_on": [bool, ...] (noise active at that sample)
    """
    dist_metrics = dist_metrics or [None, None]
    folder = RUNS_DIR / run_folder_name(info)
    folder.mkdir(parents=True, exist_ok=True)

    with open(folder / "data.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_s"] + [f"j{i + 1}_{k}_deg" for i in range(2)
                              for k in ("target", "encoder", "error", "step_cmd", "disturbance")]
                   + ["disturbance_on"])
        for n, tt in enumerate(t):
            w.writerow([f"{tt:.4f}"] + [f"{series[k][i][n]:.4f}" for i in range(2)
                                        for k in ("target", "encoder", "error", "cmd", "dist")]
                       + [int(series["dist_on"][n])])

    with open(folder / "metrics.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["metric", "unit", "joint_1", "joint_2"])
        for i, g in enumerate(("kp", "ki", "kd")):
            w.writerow([g.capitalize(), "", info["gains"][0][g], info["gains"][1][g]])
        for field, label, unit, fmt in TABLE_ROWS:
            w.writerow([label, unit] + [fmt_metric(getattr(m, field), fmt) for m in metrics])
        if any(dist_metrics):
            for field, label, unit, fmt in DIST_ROWS:
                w.writerow([label, unit] + [fmt_metric(getattr(dm, field) if dm else None, fmt)
                                            for dm in dist_metrics])

    (folder / "info.json").write_text(json.dumps(
        {**info, "metrics": [asdict(m) for m in metrics],
         "disturbance_metrics": [asdict(dm) if dm else None for dm in dist_metrics]}, indent=2))

    new_file = not SUMMARY_PATH.exists()
    if not new_file:
        _migrate_summary()
    dist = info.get("disturbance") or {}
    with open(SUMMARY_PATH, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=SUMMARY_FIELDS)
        if new_file:
            w.writeheader()
        for i, m in enumerate(metrics):
            row = {"run": info["run"], "timestamp": info["timestamp"], "mode": info["mode"],
                   "outcome": info["outcome"], "joint": i + 1, **info["gains"][i],
                   "tol_deg": info["tol_deg"], "target_x_mm": info["target_xy"][0],
                   "target_y_mm": info["target_xy"][1], "duration_s": f"{info['duration_s']:.3f}",
                   "tip_error_mm": f"{info['tip_error_mm']:.3f}", "notes": info.get("notes", ""),
                   "folder": folder.name}
            for field, _label, _unit, fmt in TABLE_ROWS:
                v = getattr(m, field)
                row[field] = "" if v is None else fmt.format(v).lstrip("+")
            if dist:
                row["dist_amp_deg"] = dist["max_amplitude_deg_rms"] if dist["joints"][i] else 0
                row["dist_bw_hz"] = dist["bandwidth_hz"]
            dm = dist_metrics[i]
            for field, _label, _unit, fmt in DIST_ROWS:
                v = getattr(dm, field) if dm else None
                row[field] = "" if v is None else fmt.format(v)
            w.writerow(row)

    try:
        _plot_report(folder / "report.png", info, t, series, metrics, dist_metrics)
    except ImportError:
        (folder / "report_missing.txt").write_text("Install matplotlib (pip install matplotlib) "
                                                   "to get report.png plots.\n")
    return folder


def load_summary(limit: int = 300) -> list[dict]:
    """The most recent rows of summary.csv (oldest first)."""
    if not SUMMARY_PATH.exists():
        return []
    try:
        with open(SUMMARY_PATH, newline="") as f:
            return list(csv.DictReader(f))[-limit:]
    except (OSError, csv.Error):
        return []


def _plot_report(path: Path, info: dict, t, series, metrics: list[StepMetrics],
                 dist_metrics: list[DisturbanceMetrics | None] | None = None) -> None:
    from matplotlib.figure import Figure   # no pyplot: safe alongside Tk and in a thread

    fig = Figure(figsize=(12, 13 if any(dist_metrics) else 11), dpi=110, layout="constrained")
    gs = fig.add_gridspec(3, 2, height_ratios=[1, 1, 1.25])
    mode = "Hardware" if info["mode"] == "hw" else "Simulation"
    x, y = info["target_xy"]
    dist_metrics = dist_metrics or [None, None]
    dist = info.get("disturbance")
    if dist:
        info = {**info, "notes": "; ".join(filter(None, [
            f"disturbance {dist['max_amplitude_deg_rms']:g}° RMS, {dist['bandwidth_hz']:g} Hz, on "
            + " & ".join(f"J{k + 1}" for k in range(2) if dist["joints"][k]), info.get("notes", "")]))}
    fig.suptitle(f"PID run {info['timestamp']}  ·  {mode}  ·  target ({x:g}, {y:g}) mm  ·  {info['outcome']}"
                 + (f"\n{info['notes']}" if info.get("notes") else ""), fontsize=12, fontweight="bold")

    for i, m in enumerate(metrics):
        g = info["gains"][i]
        color = JOINT_COLORS[i]
        gains_txt = f"Kp={g['kp']:g}  Ki={g['ki']:g}  Kd={g['kd']:g}"

        # --- error
        ax = fig.add_subplot(gs[0, i])
        ax.axhspan(-m.settling_band_deg, m.settling_band_deg, color="#2ca02c", alpha=0.12,
                   label=f"settling band ±{m.settling_band_deg:.2f}°")
        ax.axhline(0, color="#888", lw=0.8)
        if any(series["dist"][i]):
            ax.plot(t, series["dist"][i], color="#7a4ea8", lw=0.9, alpha=0.8, label="disturbance (applied)")
        dm = dist_metrics[i]
        if dm:
            ax.axvspan(dm.t_start_s, dm.t_end_s, color="#7a4ea8", alpha=0.06,
                       label=f"under noise: error RMS {dm.err_rms_deg:.2f}°"
                             + (f", ratio {dm.rejection_ratio:.2f}" if dm.rejection_ratio is not None else ""))
        ax.plot(t, series["error"][i], color=color, lw=1.6, label="error (target − encoder)")
        if m.settling_time_s is not None:
            ax.axvline(m.settling_time_s, color="#2ca02c", ls="--", lw=1,
                       label=f"settled {m.settling_time_s:.2f} s")
        ax.set_title(f"Joint {i + 1} error   ({gains_txt})", fontsize=10)
        ax.set_xlabel("time (s)")
        ax.set_ylabel("error (°)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="best")

        # --- response
        ax = fig.add_subplot(gs[1, i])
        ax.plot(t, series["target"][i], color="#555", ls="--", lw=1.2, label="target")
        ax.plot(t, series["cmd"][i], color="#aaa", ls=":", lw=1.2, label="step command")
        ax.plot(t, series["encoder"][i], color=color, lw=1.6, label="encoder")
        if abs(m.step_deg) > 0:
            for lv in (0.1, 0.9):
                ax.axhline(m.start_deg + lv * m.step_deg, color="#ccc", lw=0.8)
        if m.rise_time_s is not None:
            yn = [(v - m.start_deg) / m.step_deg for v in series["encoder"][i]]
            tc = [_crossing_time(t, yn, lv) for lv in (0.1, 0.9)]
            ax.plot(tc, [m.start_deg + lv * m.step_deg for lv in (0.1, 0.9)], "o", color="#7a4ea8", ms=5,
                    label=f"10 % / 90 %: rise {m.rise_time_s:.2f} s")
        if m.peak_time_s is not None:
            ax.plot([m.peak_time_s], [m.peak_deg], "v", color="#c01c28",
                    label=f"peak {m.overshoot_pct:.1f} % OS @ {m.peak_time_s:.2f} s")
        if m.settling_time_s is not None:
            ax.axvline(m.settling_time_s, color="#2ca02c", ls="--", lw=1)
        ax.set_title(f"Joint {i + 1} response", fontsize=10)
        ax.set_xlabel("time (s)")
        ax.set_ylabel("angle (°)")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="best")

    # --- metrics table
    ax = fig.add_subplot(gs[2, :])
    ax.axis("off")
    rows = [["Kp / Ki / Kd", ""] + [f"{g['kp']:g} / {g['ki']:g} / {g['kd']:g}" for g in info["gains"]]]
    rows += [[label, unit] + [fmt_metric(getattr(m, field), fmt) for m in metrics]
             for field, label, unit, fmt in TABLE_ROWS]
    if any(dist_metrics):
        rows += [[label, unit] + [fmt_metric(getattr(dm, field) if dm else None, fmt) for dm in dist_metrics]
                 for field, label, unit, fmt in DIST_ROWS]
    rows.append(["Tip error at end", "mm", f"{info['tip_error_mm']:.2f}", ""])
    rows.append(["Run duration", "s", f"{info['duration_s']:.2f}", ""])
    if info.get("slip_events"):
        rows.append(["Simulated missed-step events", ""] + [str(n) for n in info["slip_events"]])
    table = ax.table(cellText=rows, colLabels=["Metric", "Unit", "Joint 1", "Joint 2"],
                     colWidths=[0.42, 0.1, 0.24, 0.24], loc="upper center", cellLoc="center")
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1, 1.25)
    for (r, c), cell in table.get_celld().items():
        if c == 0:
            cell.set_text_props(ha="left")
            cell.PAD = 0.02
        if r == 0:
            cell.set_text_props(fontweight="bold")
            cell.set_facecolor("#e8eef7")
    fig.savefig(path)
