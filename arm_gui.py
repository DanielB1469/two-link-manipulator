#!/usr/bin/env python3
"""
Two-link arm controller GUI.

Talks to arm_controller/arm_controller.ino on an Arduino Mega 2560 + RAMPS 1.4
over USB serial. Joint 1 = X driver, joint 2 = Y driver.

Wherever the arm sits when the Mega powers up (or resets) is 0 deg / home for
both joints. Note that opening the serial port resets a Mega, so every
connect re-homes at the current position.

The "PID" tab (arm_pid.py, must sit next to this file) moves the arm to an (x, y)
point via inverse kinematics and one PID loop per joint on the encoders, either
in simulation or on the real arm, with live error plots and tunable gains.

Run:   python arm_gui.py        (requires: pip install -r requirements.txt)
"""
from __future__ import annotations

import json
import math
import queue
import re
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
import tkinter as tk
from tkinter import messagebox, ttk

import serial
import serial.tools.list_ports

from arm_pid import PIDTab

CONFIG_PATH = Path(__file__).with_name("arm_config.json")
BAUD = 115200
TICK_MS = 50                 # how often target updates are sent to the Arduino
BOOT_WAIT_S = 2.5            # how long to wait for "READY" before asking the board where it is
MEGA_SAFE_STEP_RATE = 4000   # steps/s per motor AccelStepper handles comfortably with 2 motors

# Missed-step auto-correction (stepper count re-synced to the output-shaft encoder)
CORRECT_SETTLE_S = 0.3       # error must persist this long while idle before correcting
CORRECT_HOLDOFF_S = 1.0      # minimum time between corrections of one joint
MAX_AUTO_CORRECT_DEG = 10.0  # max an idle joint is auto-returned after being pushed (commanded moves: no limit)
MOVE_REPORT_DELAY_S = 0.15   # a position report this long after a move command reflects it

RATIO_RE = re.compile(r"^\s*(\d+(?:\.\d+)?|\.\d+)\s*:\s*(\d+(?:\.\d+)?|\.\d+)\s*$")


def parse_ratio(text: str) -> float:
    """'x : y' -> motor turns per output-shaft turn (x / y)."""
    m = RATIO_RE.match(text)
    if not m:
        raise ValueError(f"reduction must look like 'x : y' (e.g. '5 : 1'), got {text!r}")
    x, y = float(m.group(1)), float(m.group(2))
    if x <= 0 or y <= 0:
        raise ValueError("reduction values must be greater than zero")
    return x / y


@dataclass
class JointConfig:
    ratio: str = "1 : 1"        # motor turns : output turns
    steps_per_rev: int = 200    # full steps per motor revolution
    microsteps: int = 16        # RAMPS jumper setting
    min_deg: float = -90.0      # output-shaft bounds, relative to power-on home
    max_deg: float = 90.0
    max_speed: float = 60.0     # output-shaft deg/s
    accel: float = 120.0        # output-shaft deg/s^2
    invert: bool = False
    link_mm: float = 150.0      # used for the drawing and the PID tab's inverse kinematics
    
    encoder_ppr: int = 600      # output-shaft encoder pulses per rev (x4 decoded)
    encoder_invert: bool = False
    tol_deg: float = 1.0        # step-vs-encoder error that counts as missed steps

    @property
    def steps_per_deg(self) -> float:
        return self.steps_per_rev * self.microsteps * parse_ratio(self.ratio) / 360.0

    @property
    def counts_per_deg(self) -> float:
        return self.encoder_ppr * 4 / 360.0

    def enc_to_deg(self, counts: int) -> float:
        return (-counts if self.encoder_invert else counts) / self.counts_per_deg

    def deg_to_steps(self, deg: float) -> int:
        return int(round(deg * self.steps_per_deg))

    def steps_to_deg(self, steps: float) -> float:
        return steps / self.steps_per_deg

    @property
    def min_steps(self) -> int:
        return math.ceil(self.min_deg * self.steps_per_deg - 1e-9)

    @property
    def max_steps(self) -> int:
        return math.floor(self.max_deg * self.steps_per_deg + 1e-9)

    @property
    def speed_steps(self) -> float:
        return self.max_speed * self.steps_per_deg

    @property
    def accel_steps(self) -> float:
        return self.accel * self.steps_per_deg

    def validate(self, name: str) -> None:
        try:
            parse_ratio(self.ratio)
        except ValueError as e:
            raise ValueError(f"{name}: {e}") from None
        if self.steps_per_rev <= 0 or self.microsteps <= 0:
            raise ValueError(f"{name}: steps/rev and microstepping must be positive")
        if self.min_deg >= self.max_deg:
            raise ValueError(f"{name}: min angle must be less than max angle")
        if not (self.min_deg <= 0 <= self.max_deg):
            raise ValueError(f"{name}: bounds must include 0° (the power-on home position)")
        if self.max_speed <= 0 or self.accel <= 0:
            raise ValueError(f"{name}: speed and acceleration must be positive")
        if self.link_mm <= 0:
            raise ValueError(f"{name}: link length must be positive")
        if self.encoder_ppr <= 0:
            raise ValueError(f"{name}: encoder PPR must be positive")
        enc_res = 1 / self.counts_per_deg
        if self.tol_deg < 2 * enc_res:
            raise ValueError(f"{name}: missed-step tolerance must be at least {2 * enc_res:.2f}° "
                             f"(two encoder counts)")


# (attribute, label, type) for the per-joint settings form
FORM_FIELDS = [
    ("ratio", "Reduction (motor : output)", str),
    ("steps_per_rev", "Motor steps / rev", int),
    ("microsteps", "Microstepping", int),
    ("min_deg", "Min angle (°)", float),
    ("max_deg", "Max angle (°)", float),
    ("max_speed", "Max speed (°/s)", float),
    ("accel", "Acceleration (°/s²)", float),
    ("link_mm", "Link length (mm)", float),
    ("encoder_ppr", "Encoder PPR (output shaft)", int),
    ("tol_deg", "Missed-step tolerance (°)", float),
]


def load_config() -> dict:
    cfg = {"port": "", "closed_loop": True, "joints": [JointConfig(link_mm=150.0), JointConfig(link_mm=120.0)]}
    if CONFIG_PATH.exists():
        try:
            raw = json.loads(CONFIG_PATH.read_text())
            cfg["port"] = raw.get("port", "")
            cfg["closed_loop"] = bool(raw.get("closed_loop", True))
            joints = []
            for i, j in enumerate(raw.get("joints", [])[:2]):
                jc = JointConfig(**{k: v for k, v in j.items() if k in JointConfig.__dataclass_fields__})
                jc.validate(f"Joint {i + 1}")
                joints.append(jc)
            if len(joints) == 2:
                cfg["joints"] = joints
        except (OSError, ValueError, TypeError) as e:
            print(f"Ignoring bad config file {CONFIG_PATH}: {e}")
    return cfg


def save_config(port: str, joints: list[JointConfig], closed_loop: bool) -> None:
    data = {"port": port, "closed_loop": closed_loop, "joints": [asdict(j) for j in joints]}
    CONFIG_PATH.write_text(json.dumps(data, indent=2))


class SerialLink:
    """Owns the serial port. A background thread pushes received lines into `inbox`."""

    def __init__(self, inbox: queue.Queue):
        self.inbox = inbox
        self.ser: serial.Serial | None = None
        self._lock = threading.Lock()
        self._running = False

    @property
    def connected(self) -> bool:
        return self.ser is not None and self.ser.is_open

    def open(self, port: str) -> None:
        self.ser = serial.Serial(port, BAUD, timeout=0.1)
        self._running = True
        threading.Thread(target=self._read_loop, args=(self.ser,), daemon=True).start()

    def close(self) -> None:
        self._running = False
        if self.ser is not None:
            try:
                self.ser.close()
            except (serial.SerialException, OSError):
                pass
        self.ser = None

    def send(self, line: str) -> None:
        if not self.connected:
            return
        try:
            with self._lock:
                self.ser.write((line + "\n").encode("ascii"))
        except (serial.SerialException, OSError) as e:
            self.inbox.put(("error", str(e)))

    def _read_loop(self, ser: serial.Serial) -> None:
        buf = bytearray()
        while self._running:
            try:
                chunk = ser.read(ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if self._running:
                    self.inbox.put(("error", str(e)))
                return
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                text = line.decode("ascii", "replace").strip()
                if text:
                    self.inbox.put(("line", text))


class ArmApp:
    def __init__(self, root: tk.Tk):
        self.root = root
        root.title("Two-Link Arm Controller")
        root.minsize(1100, 760)

        cfg = load_config()
        self.joints: list[JointConfig] = cfg["joints"]
        self.saved_port: str = cfg["port"]
        self.closed_loop = tk.BooleanVar(value=cfg["closed_loop"])

        self.inbox: queue.Queue = queue.Queue()
        self.link = SerialLink(self.inbox)

        # Board state
        self.ready = False            # handshake done and config pushed
        self.enabled = False
        self.actual_steps = [0, 0]
        self.moving = [False, False]
        self.last_sent: tuple[int, int] | None = None
        self.connect_time = 0.0
        self.probe_sent = False
        self.tick_count = 0

        # Encoder state
        self.enc_counts: list[int] | None = None   # None until the firmware reports encoders
        self.enc_bad = [0, 0]                       # invalid-transition counters from the board
        self.last_report_time = 0.0                 # when the last "P" report arrived
        self.move_sent_time = [0.0, 0.0]            # when each joint last got a new target
        self._reset_encoder_tracking()

        self._build_ui()
        self._refresh_ports()
        self._refresh_joint_widgets()
        self._update_controls()

        root.protocol("WM_DELETE_WINDOW", self._on_close)
        root.after(20, self._process_inbox)
        root.after(TICK_MS, self._tick)

    # ------------------------------------------------------------------ UI

    def _build_ui(self) -> None:
        pad = {"padx": 6, "pady": 3}

        # --- connection bar
        conn = ttk.Frame(self.root, padding=(8, 8, 8, 0))
        conn.pack(fill="x")
        ttk.Label(conn, text="Port:").pack(side="left")
        self.port_var = tk.StringVar()
        self.port_combo = ttk.Combobox(conn, textvariable=self.port_var, width=34)
        self.port_combo.pack(side="left", padx=4)
        ttk.Button(conn, text="Refresh", command=self._refresh_ports).pack(side="left")
        self.connect_btn = ttk.Button(conn, text="Connect", command=self._toggle_connect)
        self.connect_btn.pack(side="left", padx=8)
        self.status_var = tk.StringVar(value="Disconnected")
        ttk.Label(conn, textvariable=self.status_var, foreground="#555").pack(side="left", padx=8)

        # --- tabs: Manual (sliders) and PID (point-to-point moves, arm_pid.py)
        self.notebook = ttk.Notebook(self.root)
        self.notebook.pack(fill="both", expand=True, padx=8, pady=8)
        manual = ttk.Frame(self.notebook)
        self.notebook.add(manual, text="Manual")
        self.pid = PIDTab(self.notebook, self)
        self.notebook.add(self.pid, text="PID")

        body = ttk.Frame(manual, padding=8)
        body.pack(fill="both", expand=True)
        left = ttk.Frame(body)
        left.pack(side="left", fill="both", expand=True)
        right = ttk.Frame(body)
        right.pack(side="left", fill="both", padx=(8, 0))

        # --- joint panels
        joints_row = ttk.Frame(left)
        joints_row.pack(fill="x")
        self.form_vars: list[dict[str, tk.Variable]] = []
        self.info_vars: list[tk.StringVar] = []
        self.sliders: list[tk.Scale] = []
        self.slider_vars: list[tk.DoubleVar] = []
        self.min_lbl_vars: list[tk.StringVar] = []
        self.max_lbl_vars: list[tk.StringVar] = []
        self.target_vars: list[tk.StringVar] = []
        self.actual_vars: list[tk.StringVar] = []
        self.goto_vars: list[tk.StringVar] = []
        self.enc_vars: list[tk.StringVar] = []
        self.enc_labels: list[ttk.Label] = []

        for i, name in enumerate(["Joint 1  (X driver)", "Joint 2  (Y driver, relative to link 1)"]):
            lf = ttk.LabelFrame(joints_row, text=name, padding=8)
            lf.pack(side="left", fill="both", expand=True, padx=(0 if i == 0 else 8, 0))

            vars_: dict[str, tk.Variable] = {}
            for r, (attr, label, _typ) in enumerate(FORM_FIELDS):
                ttk.Label(lf, text=label).grid(row=r, column=0, sticky="w", **pad)
                v = tk.StringVar()
                ttk.Entry(lf, textvariable=v, width=12).grid(row=r, column=1, sticky="ew", **pad)
                vars_[attr] = v
            inv, enc_inv = tk.BooleanVar(), tk.BooleanVar()
            ttk.Checkbutton(lf, text="Invert motor", variable=inv).grid(
                row=len(FORM_FIELDS), column=0, sticky="w", **pad)
            ttk.Checkbutton(lf, text="Invert encoder", variable=enc_inv).grid(
                row=len(FORM_FIELDS), column=1, sticky="w", **pad)
            vars_["invert"] = inv
            vars_["encoder_invert"] = enc_inv
            self.form_vars.append(vars_)

            info = tk.StringVar()
            ttk.Label(lf, textvariable=info, foreground="#666", wraplength=330, justify="left").grid(
                row=len(FORM_FIELDS) + 1, column=0, columnspan=2, sticky="w", **pad)
            self.info_vars.append(info)

            # Output-shaft position slider (integer steps; labels show degrees)
            sf = ttk.Frame(lf)
            sf.grid(row=len(FORM_FIELDS) + 2, column=0, columnspan=2, sticky="ew", pady=(10, 0))
            ttk.Label(sf, text="Output shaft position", font=("TkDefaultFont", 11, "bold")).pack(anchor="w")
            sv = tk.DoubleVar(value=0)
            scale = tk.Scale(sf, variable=sv, orient="horizontal", resolution=1, showvalue=False,
                             length=330, command=lambda _v, i=i: self._on_slider(i))
            scale.pack(fill="x")
            # Releasing the slider always (re)sends its position, measured from the encoder.
            scale.bind("<ButtonRelease-1>", lambda _e, i=i: self.force_move.__setitem__(i, True))
            ends = ttk.Frame(sf)
            ends.pack(fill="x")
            mn, mx = tk.StringVar(), tk.StringVar()
            ttk.Label(ends, textvariable=mn, foreground="#888").pack(side="left")
            ttk.Label(ends, textvariable=mx, foreground="#888").pack(side="right")
            tv, av = tk.StringVar(), tk.StringVar(value="Stepper: —")
            ttk.Label(sf, textvariable=tv).pack(anchor="w")
            ttk.Label(sf, textvariable=av, foreground="#1a5fb4").pack(anchor="w")
            ev = tk.StringVar(value="Encoder: —")
            el = ttk.Label(sf, textvariable=ev, foreground="#26a269")
            el.pack(anchor="w")
            self.enc_vars.append(ev)
            self.enc_labels.append(el)
            gf = ttk.Frame(sf)
            gf.pack(anchor="w", pady=(4, 0))
            gv = tk.StringVar()
            ge = ttk.Entry(gf, textvariable=gv, width=9)
            ge.pack(side="left")
            ge.bind("<Return>", lambda _e, i=i: self._goto_angle(i))
            ttk.Button(gf, text="Go to °", command=lambda i=i: self._goto_angle(i)).pack(side="left", padx=4)

            self.sliders.append(scale)
            self.slider_vars.append(sv)
            self.min_lbl_vars.append(mn)
            self.max_lbl_vars.append(mx)
            self.target_vars.append(tv)
            self.actual_vars.append(av)
            self.goto_vars.append(gv)

        # --- action buttons
        actions = ttk.Frame(left, padding=(0, 10, 0, 0))
        actions.pack(fill="x")
        ttk.Button(actions, text="Apply settings", command=self._apply_settings).pack(side="left")
        self.enable_btn = ttk.Button(actions, text="Disable motors", command=self._toggle_enable)
        self.enable_btn.pack(side="left", padx=8)
        self.home_btn = ttk.Button(actions, text="Go home (0°, 0°)", command=self._go_home)
        self.home_btn.pack(side="left")
        self.zero_btn = ttk.Button(actions, text="Set current as zero", command=self._zero_here)
        self.zero_btn.pack(side="left", padx=8)
        ttk.Checkbutton(actions, text="Closed loop (positions follow encoder)", variable=self.closed_loop,
                        command=self._on_closed_loop_toggled).pack(side="left", padx=8)
        self.stop_btn = tk.Button(actions, text="STOP", command=self._stop, fg="white", bg="#c01c28",
                                  activebackground="#a51d2d", font=("TkDefaultFont", 12, "bold"), width=8)
        self.stop_btn.pack(side="right")
        self.root.bind("<Escape>", lambda _e: self._stop())

        # --- log
        lf = ttk.LabelFrame(left, text="Serial log", padding=4)
        lf.pack(fill="both", expand=True, pady=(10, 0))
        self.log = tk.Text(lf, height=7, state="disabled", font=("Menlo", 10))
        self.log.pack(fill="both", expand=True)

        # --- arm drawing
        ttk.Label(right, text="Arm view  (grey = target, blue = stepper count, green = encoder)").pack(anchor="w")
        self.canvas = tk.Canvas(right, width=420, height=420, bg="white", highlightthickness=1,
                                highlightbackground="#ccc")
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _e: self._draw_arm())

    def _log(self, text: str) -> None:
        self.log.configure(state="normal")
        self.log.insert("end", f"{time.strftime('%H:%M:%S')}  {text}\n")
        if int(self.log.index("end-1c").split(".")[0]) > 500:
            self.log.delete("1.0", "100.0")
        self.log.see("end")
        self.log.configure(state="disabled")

    def _refresh_ports(self) -> None:
        ports = list(serial.tools.list_ports.comports())
        names = [p.device for p in ports]
        self.port_combo["values"] = names
        if self.port_var.get() in names:
            return
        if self.saved_port in names:
            self.port_var.set(self.saved_port)
            return
        for p in ports:  # prefer something that looks like an Arduino
            desc = f"{p.device} {p.description} {p.manufacturer or ''}".lower()
            if any(k in desc for k in ("arduino", "usbmodem", "usbserial", "ch340", "wch")):
                self.port_var.set(p.device)
                return
        if names:
            self.port_var.set(names[0])

    def _refresh_joint_widgets(self) -> None:
        """Push self.joints into the form fields, slider ranges and info labels."""
        for i, j in enumerate(self.joints):
            for attr, _label, _typ in FORM_FIELDS:
                self.form_vars[i][attr].set(str(getattr(j, attr)))
            self.form_vars[i]["invert"].set(j.invert)
            self.form_vars[i]["encoder_invert"].set(j.encoder_invert)
            self.sliders[i].configure(from_=j.min_steps, to=j.max_steps)
            self.min_lbl_vars[i].set(f"{j.min_deg:g}°")
            self.max_lbl_vars[i].set(f"{j.max_deg:g}°")
            rate = j.speed_steps
            warn = "  ⚠ above ~4000 steps/s the Mega may miss steps" if rate > MEGA_SAFE_STEP_RATE else ""
            self.info_vars[i].set(
                f"{j.steps_per_deg:.3f} steps/° · {1 / j.steps_per_deg:.4f}°/step\n"
                f"Range {j.min_steps} … {j.max_steps} steps · top speed {rate:.0f} steps/s{warn}\n"
                f"Encoder {j.encoder_ppr * 4} counts/rev · {1 / j.counts_per_deg:.3f}°/count")
            self._on_slider(i)

    def _update_controls(self) -> None:
        live = self.ready and self.link.connected
        self.enable_btn.configure(text="Disable motors" if self.enabled else "Enable motors",
                                  state="normal" if live else "disabled")
        pid_busy = self.pid.controls_hardware
        for b in (self.home_btn, self.zero_btn):
            b.configure(state="normal" if live and self.enabled and not pid_busy else "disabled")

    # ------------------------------------------------------------ helpers

    def _slider_steps(self, i: int) -> int:
        return int(round(self.slider_vars[i].get()))

    def _set_sliders_steps(self, steps: list[int]) -> None:
        for i, s in enumerate(steps):
            j = self.joints[i]
            self.slider_vars[i].set(max(j.min_steps, min(j.max_steps, s)))
            self._on_slider(i)
        # Treat this as already commanded so syncing the sliders never causes motion.
        self.last_sent = (self._slider_steps(0), self._slider_steps(1))

    def _on_slider(self, i: int) -> None:
        j = self.joints[i]
        s = self._slider_steps(i)
        self.target_vars[i].set(f"Target: {j.steps_to_deg(s):+.2f}°   ({s} steps)")
        self._draw_arm()

    def _goto_angle(self, i: int) -> None:
        j = self.joints[i]
        try:
            deg = float(self.goto_vars[i].get())
        except ValueError:
            messagebox.showerror("Invalid angle", "Enter a number in degrees.")
            return
        if not (j.min_deg <= deg <= j.max_deg):
            messagebox.showwarning("Out of bounds",
                                   f"Joint {i + 1} is limited to {j.min_deg:g}° … {j.max_deg:g}°; clamping.")
        self.slider_vars[i].set(max(j.min_steps, min(j.max_steps, j.deg_to_steps(deg))))
        self._on_slider(i)
        self.force_move[i] = True   # move even if the slider was already at this angle

    def _push_config(self) -> None:
        for n, j in enumerate(self.joints, start=1):
            self.link.send(f"I {n} {int(j.invert)}")
            self.link.send(f"L {n} {j.min_steps} {j.max_steps}")
            self.link.send(f"V {n} {j.speed_steps:.2f} {j.accel_steps:.2f}")

    # ---------------------------------------------------------- serial I/O

    def _toggle_connect(self) -> None:
        if self.link.connected:
            self._disconnect("Disconnected")
            return
        port = self.port_var.get().strip()
        if not port:
            messagebox.showerror("No port", "Select the Arduino's serial port.")
            return
        try:
            self.link.open(port)
        except (serial.SerialException, OSError) as e:
            messagebox.showerror("Connection failed", str(e))
            return
        self.saved_port = port
        self.ready = False
        self.probe_sent = False
        self.connect_time = time.time()
        self.connect_btn.configure(text="Disconnect")
        self.status_var.set(f"Connected to {port} — waiting for board…")
        self._log(f"Opened {port} @ {BAUD}")
        self._update_controls()

    def _disconnect(self, reason: str) -> None:
        if self.pid.controls_hardware:
            self.pid.stop(f"Stopped: {reason.lower()}", halt=False)
        self.link.close()
        self.ready = False
        self.enabled = False
        self.connect_btn.configure(text="Connect")
        self.status_var.set(reason)
        for v in self.actual_vars:
            v.set("Stepper: —")
        for v in self.enc_vars:
            v.set("Encoder: —")
        self.enc_counts = None
        self._update_controls()
        self._draw_arm()

    def _on_board_ready(self, steps: list[int], fresh_boot: bool) -> None:
        self.actual_steps = list(steps)
        self._push_config()
        self._set_sliders_steps(steps)
        self.ready = True
        self.status_var.set(f"Ready on {self.saved_port}" +
                            ("  — power-on position is home (0°, 0°)" if fresh_boot else ""))
        self._update_controls()

    def _process_inbox(self) -> None:
        try:
            while True:
                kind, payload = self.inbox.get_nowait()
                if kind == "error":
                    self._log(f"Serial error: {payload}")
                    self._disconnect("Connection lost")
                else:
                    self._handle_line(payload)
        except queue.Empty:
            pass
        self.root.after(20, self._process_inbox)

    def _handle_line(self, line: str) -> None:
        parts = line.split()
        tag = parts[0]
        try:
            if tag == "READY":
                self._log("Board booted — current position set as home")
                self.enabled = True
                self._reset_encoder_tracking()
                self._on_board_ready([0, 0], fresh_boot=True)
            elif tag == "P" and len(parts) >= 6:
                steps = [int(parts[1]), int(parts[2])]
                self.moving = [parts[3] == "1", parts[4] == "1"]
                self.last_report_time = time.time()
                was_enabled = self.enabled
                self.enabled = parts[5] == "1"
                if not self.ready:
                    self._log(f"Board already running at steps {steps}")
                    self._on_board_ready(steps, fresh_boot=False)
                self.actual_steps = steps
                for i, j in enumerate(self.joints):
                    self.actual_vars[i].set(f"Stepper: {j.steps_to_deg(steps[i]):+.2f}°   ({steps[i]} steps)"
                                            + ("  moving" if self.moving[i] else ""))
                if len(parts) >= 10:
                    self._update_encoders([int(parts[6]), int(parts[7])], [int(parts[8]), int(parts[9])])
                if was_enabled != self.enabled:
                    self._update_controls()
                self._draw_arm()
            elif tag == "STOPPED" and len(parts) >= 3:
                self._log(line)
                self._set_sliders_steps([int(parts[1]), int(parts[2])])
            elif tag == "OK" and len(parts) >= 2 and parts[1] == "Z":
                self._log("Current position set as zero (steppers and encoders)")
                self.actual_steps = [0, 0]
                if self.enc_counts is not None:
                    self.enc_counts = [0, 0]
                self.enc_bad = [0, 0]
                self.corr_last_err = [None, None]
                self.corr_disabled = [False, False]
                self.agree_deg = [0.0, 0.0]
                self._set_sliders_steps([0, 0])
            else:
                self._log(line)
        except ValueError:
            self._log(f"Unparsed: {line}")

    def _tick(self) -> None:
        self.pid.tick()   # PID tab: simulation step, or the hardware control loop
        if self.link.connected:
            if self.ready:
                # While a PID move owns the arm, the sliders don't send targets.
                if self.enabled and not self.pid.controls_hardware:
                    target = (self._slider_steps(0), self._slider_steps(1))
                    changed = [self.last_sent is None or target[i] != self.last_sent[i] or self.force_move[i]
                               for i in range(2)]
                    if any(changed):
                        now = time.time()
                        for i in range(2):
                            if changed[i]:
                                self._presync_for_move(i)
                                self.move_sent_time[i] = now
                                self.commanded[i] = True
                                self.force_move[i] = False
                        self.link.send(f"M {target[0]} {target[1]}")
                        self.last_sent = target
                # Poll every tick during a PID move so the loop gets fresh encoder samples.
                if self.tick_count % 2 == 0 or self.pid.controls_hardware:
                    self.link.send("Q")
            elif not self.probe_sent and time.time() - self.connect_time > BOOT_WAIT_S:
                # No READY seen (board didn't reset on connect) — ask where it is instead.
                self.link.send("Q")
                self.probe_sent = True
        self.tick_count += 1
        self.root.after(TICK_MS, self._tick)

    # ------------------------------------------------------------ encoders

    def _reset_encoder_tracking(self) -> None:
        self.enc_seen = [False, False]          # encoder has reported motion since boot
        self.corr_disabled = [False, False]     # auto-correct suspended for this joint
        self.corr_last_err: list[float | None] = [None, None]
        self.corr_last_time = [0.0, 0.0]
        self.err_since: list[float | None] = [None, None]
        self.agree_deg: list[float | None] = [0.0, 0.0]  # last idle angle where stepper == encoder
        self.commanded = [False, False]    # a user move is in progress / not yet confirmed by encoder
        self.force_move = [False, False]   # re-send target even if unchanged (Go home / Go to)
        self.big_err_logged = [False, False]

    def _joint_error_deg(self, i: int) -> float | None:
        """Stepper-count angle minus encoder angle, or None without encoder data."""
        if self.enc_counts is None:
            return None
        j = self.joints[i]
        return j.steps_to_deg(self.actual_steps[i]) - j.enc_to_deg(self.enc_counts[i])

    def _update_encoders(self, counts: list[int], bad: list[int]) -> None:
        self.enc_counts = counts
        for i, j in enumerate(self.joints):
            if counts[i] != 0:
                self.enc_seen[i] = True
            if bad[i] > self.enc_bad[i]:
                self._log(f"Joint {i + 1} encoder: {bad[i] - self.enc_bad[i]} invalid transition(s) — "
                          f"electrical noise or shaft spinning too fast; counts may be off")
            self.enc_bad[i] = bad[i]

            err = self._joint_error_deg(i)
            over = abs(err) > j.tol_deg
            self.enc_vars[i].set(f"Encoder: {j.enc_to_deg(counts[i]):+.2f}°   ({counts[i]} counts)   "
                                 f"error {err:+.2f}°" + ("  ⚠" if over and not self.moving[i] else ""))
            self.enc_labels[i].configure(foreground="#c01c28" if over and not self.moving[i] else "#26a269")
            self._check_missed_steps(i, err)

    def _check_missed_steps(self, i: int, err: float) -> None:
        """While a joint is idle, re-sync its step counter to the encoder if they disagree."""
        if self.pid.controls_hardware:
            self.err_since[i] = None   # the PID loop is correcting from the encoder itself
            return
        j = self.joints[i]
        if abs(err) <= j.tol_deg:
            self.err_since[i] = None
            self.big_err_logged[i] = False
            if not self.moving[i]:
                self.corr_last_err[i] = None    # in agreement: any earlier correction worked
                self.agree_deg[i] = j.enc_to_deg(self.enc_counts[i])
                self.commanded[i] = False       # the commanded move has landed on target
            return
        if (self.moving[i] or not self.closed_loop.get() or not (self.ready and self.enabled)
                or self.corr_disabled[i]):
            self.err_since[i] = None
            return
        if not self.enc_seen[i]:
            if self.err_since[i] is None:
                self._log(f"Joint {i + 1}: encoder hasn't moved since power-on — check wiring. "
                          f"Using the step count only for this joint.")
                self.err_since[i] = time.time()   # only log once per episode
            return

        now = time.time()
        if now - self.corr_last_time[i] < CORRECT_HOLDOFF_S:
            return                              # let the previous correction play out
        if self.err_since[i] is None:
            self.err_since[i] = now
            return
        if now - self.err_since[i] < CORRECT_SETTLE_S:
            return
        self.err_since[i] = None

        if not self.commanded[i] and abs(err) > MAX_AUTO_CORRECT_DEG:
            # Arm was pushed a long way while holding still. Don't swing it back on our own;
            # the next command (Go home, slider, Go to) will move it from the encoder position.
            if not self.big_err_logged[i]:
                self._log(f"Joint {i + 1}: pushed {-err:+.1f}° off position — not auto-returning more than "
                          f"{MAX_AUTO_CORRECT_DEG:g}°. Send a position (e.g. Go home) to move it.")
                self.big_err_logged[i] = True
            return
        if not self._encoder_usable(i):
            return
        prev = self.corr_last_err[i]
        if prev is not None and abs(err) > 0.5 * abs(prev):
            self._pause_closed_loop(i, f"correction isn't converging (error {prev:+.2f}° → {err:+.2f}°). "
                                       f"Joint may be blocked or the encoder reversed")
            return

        self._log(f"Joint {i + 1}: missed steps detected (error {err:+.2f}°) — moving to encoder target")
        self._sync_to_encoder(i)
        self.force_move[i] = True               # next tick re-sends this joint's target from the true position
        self.corr_last_err[i] = err
        self.corr_last_time[i] = now

    def _encoder_usable(self, i: int) -> bool:
        """Safety checks before trusting the encoder over the step count. Pauses closed loop if not."""
        j = self.joints[i]
        # Since the last point where stepper and encoder agreed, both should have moved the
        # same way (missed steps only make the encoder fall short). Opposite = reversed wiring.
        ref = self.agree_deg[i]
        if ref is not None:
            d_step = j.steps_to_deg(self.actual_steps[i]) - ref
            d_enc = j.enc_to_deg(self.enc_counts[i]) - ref
            if d_step * d_enc < 0 and abs(d_enc) > j.tol_deg:
                self._pause_closed_loop(i, f"encoder moved {d_enc:+.1f}° while the motor moved {d_step:+.1f}° — "
                                           f"encoder looks reversed (tick 'Invert encoder')")
                return False
        return True

    def _pause_closed_loop(self, i: int, reason: str) -> None:
        self.corr_disabled[i] = True
        self._log(f"Joint {i + 1}: {reason}. Closed loop paused for this joint "
                  f"(re-tick the checkbox or Apply settings to resume).")

    def _sync_to_encoder(self, i: int) -> None:
        """Set the joint's step counter to the encoder angle, so targets are measured from it."""
        j = self.joints[i]
        self.actual_steps[i] = j.deg_to_steps(j.enc_to_deg(self.enc_counts[i]))
        self.link.send(f"C {i + 1} {self.actual_steps[i]}")

    def _presync_for_move(self, i: int) -> None:
        """Before a new target is sent, measure it from the encoder instead of the step count."""
        if not self.closed_loop.get() or self.corr_disabled[i] or not self.enc_seen[i]:
            return
        err = self._joint_error_deg(i)
        j = self.joints[i]
        if err is None or abs(err) * j.counts_per_deg < 1:
            return                               # already within one encoder count
        # The board refuses C while a joint runs; only sync when a fresh report says it's idle.
        if self.moving[i] or self.last_report_time < self.move_sent_time[i] + MOVE_REPORT_DELAY_S:
            return
        if not self._encoder_usable(i):
            return
        if abs(err) > j.tol_deg:
            self._log(f"Joint {i + 1}: stepper was {err:+.2f}° off the encoder — target measured from encoder")
        self._sync_to_encoder(i)

    def _resume_manual_after_pid(self) -> None:
        """Hand the arm back to the sliders where a finished PID move left it, without moving it."""
        for i, j in enumerate(self.joints):
            err = self._joint_error_deg(i)
            if err is not None and self.enc_seen[i] and abs(err) > j.tol_deg and not self.moving[i]:
                self._log(f"Joint {i + 1}: step count was {err:+.2f}° off the encoder after the PID move "
                          f"— synced to encoder")
                self._sync_to_encoder(i)
            if self.enc_counts is not None:
                self.agree_deg[i] = j.enc_to_deg(self.enc_counts[i])
        self.corr_last_err = [None, None]
        self.err_since = [None, None]
        self.commanded = [False, False]
        self._set_sliders_steps(self.actual_steps)
        self._update_controls()

    def _on_closed_loop_toggled(self) -> None:
        self.corr_disabled = [False, False]
        self.corr_last_err = [None, None]
        self._save()

    # ------------------------------------------------------------- actions

    def _read_form(self, i: int) -> JointConfig:
        kw = {}
        for attr, label, typ in FORM_FIELDS:
            raw = self.form_vars[i][attr].get().strip()
            try:
                kw[attr] = typ(raw)
            except ValueError:
                raise ValueError(f"Joint {i + 1}: '{label}' is not a valid {typ.__name__}: {raw!r}") from None
        kw["invert"] = bool(self.form_vars[i]["invert"].get())
        kw["encoder_invert"] = bool(self.form_vars[i]["encoder_invert"].get())
        cfg = JointConfig(**kw)
        cfg.validate(f"Joint {i + 1}")
        return cfg

    def _apply_settings(self) -> None:
        if self.pid.running:
            messagebox.showwarning("PID move running", "Stop the PID move before changing settings.")
            return
        try:
            new = [self._read_form(0), self._read_form(1)]
        except ValueError as e:
            messagebox.showerror("Invalid settings", str(e))
            return

        live = self.ready and self.link.connected
        rescale = [abs(n.steps_per_deg - o.steps_per_deg) > 1e-12 for n, o in zip(new, self.joints)]
        if live and any(rescale) and any(self.moving):
            messagebox.showwarning("Arm moving", "Wait for the arm to stop before changing the reduction "
                                                 "or step settings.")
            return

        # Keep the same physical target angles across a change of units.
        target_deg = [self.joints[i].steps_to_deg(self._slider_steps(i)) for i in range(2)]
        if live:
            for i in range(2):
                if rescale[i]:
                    # The arm hasn't moved, but its angle now maps to a different step count.
                    deg = self.joints[i].steps_to_deg(self.actual_steps[i])
                    self.actual_steps[i] = new[i].deg_to_steps(deg)
                    self.link.send(f"C {i + 1} {self.actual_steps[i]}")

        self.joints = new
        self._refresh_joint_widgets()
        for i in range(2):
            j = self.joints[i]
            self.slider_vars[i].set(max(j.min_steps, min(j.max_steps, j.deg_to_steps(target_deg[i]))))
            self._on_slider(i)
        if live:
            self._push_config()
            self.last_sent = None  # resend the target in the new units

        self.corr_disabled = [False, False]
        self.corr_last_err = [None, None]
        self.agree_deg = [None, None]  # encoder direction/scale may have changed
        self._save()
        self._log("Settings applied" + (" and sent to board" if live else " (will be sent on connect)"))
        if any(j.speed_steps > MEGA_SAFE_STEP_RATE for j in self.joints):
            messagebox.showwarning("High step rate", "A joint's max speed needs more than ~4000 steps/s. "
                                   "The Mega may not keep up — lower the speed or microstepping.")

    def _toggle_enable(self) -> None:
        if self.enabled:
            if self.pid.controls_hardware:
                self.pid.stop("Stopped: motors disabled", halt=False)
            self.link.send("E 0")
            self.enabled = False
        else:
            # The arm may have been moved by hand while unpowered. The encoders saw it, so
            # re-sync the step counters to them; otherwise hold wherever the counters say.
            for i, j in enumerate(self.joints):
                err = self._joint_error_deg(i)
                if err is not None and self.enc_seen[i] and abs(err) > j.tol_deg:
                    self.actual_steps[i] = j.deg_to_steps(j.enc_to_deg(self.enc_counts[i]))
                    self.link.send(f"C {i + 1} {self.actual_steps[i]}")
                    self._log(f"Joint {i + 1}: moved {-err:+.2f}° while disabled — synced to encoder")
                if self.enc_counts is not None:
                    self.agree_deg[i] = j.enc_to_deg(self.enc_counts[i])
            self.corr_disabled = [False, False]
            self.corr_last_err = [None, None]
            self._set_sliders_steps(self.actual_steps)
            self.link.send("E 1")
            self.enabled = True
        self._update_controls()

    def _go_home(self) -> None:
        for v in self.slider_vars:
            v.set(0)
        for i in range(2):
            self._on_slider(i)
            self.force_move[i] = True   # move even if the sliders already read 0

    def _zero_here(self) -> None:
        if any(self.moving):
            messagebox.showwarning("Arm moving", "Stop the arm before setting zero.")
            return
        if messagebox.askyesno("Set zero", "Make the arm's current position the new home (0°, 0°)?\n"
                                           "Angle bounds will then be measured from here."):
            self.link.send("Z")

    def _stop(self) -> None:
        self.pid.stop("Stopped (STOP / Esc)", halt=False)
        if self.link.connected:
            self.link.send("S")

    # ------------------------------------------------------------- drawing

    def _draw_arm(self) -> None:
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 50 or h < 50:
            return
        j1, j2 = self.joints
        L1, L2 = j1.link_mm, j2.link_mm
        ox, oy = w / 2, h / 2
        s = (min(w, h) / 2 - 20) / (L1 + L2)

        r = (L1 + L2) * s
        c.create_oval(ox - r, oy - r, ox + r, oy + r, outline="#e0e0e0", dash=(3, 4))
        r1 = L1 * s
        extent = min(j1.max_deg - j1.min_deg, 359.9)
        c.create_arc(ox - r1, oy - r1, ox + r1, oy + r1, start=j1.min_deg, extent=extent,
                     style="pieslice", outline="", fill="#eef3fb")
        c.create_line(ox - 8, oy, ox + r + 10, oy, fill="#ccc", arrow="last")  # 0° reference

        def fk(t1_deg: float, t2_deg: float):
            t1 = math.radians(t1_deg)
            t12 = math.radians(t1_deg + t2_deg)
            x1, y1 = ox + L1 * s * math.cos(t1), oy - L1 * s * math.sin(t1)
            x2, y2 = x1 + L2 * s * math.cos(t12), y1 - L2 * s * math.sin(t12)
            return (x1, y1), (x2, y2)

        def draw(t1, t2, color, width, dash=None):
            (x1, y1), (x2, y2) = fk(t1, t2)
            c.create_line(ox, oy, x1, y1, x2, y2, fill=color, width=width, dash=dash,
                          capstyle="round", joinstyle="round")
            for x, y in ((ox, oy), (x1, y1)):
                c.create_oval(x - 5, y - 5, x + 5, y + 5, fill="white", outline=color, width=2)
            c.create_oval(x2 - 3, y2 - 3, x2 + 3, y2 + 3, fill=color, outline=color)

        t_target = [self.joints[i].steps_to_deg(self._slider_steps(i)) for i in range(2)]
        draw(*t_target, "#9a9a9a", 6, dash=(6, 4))
        if self.ready:
            t_actual = [self.joints[i].steps_to_deg(self.actual_steps[i]) for i in range(2)]
            draw(*t_actual, "#1a5fb4", 6)
        if self.ready and self.enc_counts is not None:
            t_enc = [self.joints[i].enc_to_deg(self.enc_counts[i]) for i in range(2)]
            draw(*t_enc, "#26a269", 3)

    # --------------------------------------------------------------- close

    def _save(self) -> None:
        try:
            save_config(self.saved_port, self.joints, self.closed_loop.get())
        except OSError as e:
            self._log(f"Could not save config: {e}")

    def _on_close(self) -> None:
        self._save()
        self.pid.save()
        self.link.close()
        self.root.destroy()


def main() -> None:
    root = tk.Tk()
    try:
        ttk.Style().theme_use("clam")
    except tk.TclError:
        pass
    ArmApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()