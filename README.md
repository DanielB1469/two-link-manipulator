# Two-Link Arm Controller

A Python/Tkinter GUI (`arm_gui.py`) runs on the PC and sends commands over USB serial to an Arduino Mega 2560 with a RAMPS 1.4 shield (`arm_controller/arm_controller.ino`).

| Joint | RAMPS socket | STEP | DIR | EN | Encoder A | Encoder B |
|-------|--------------|------|-----|----|-----------|-----------|
| 1 (shoulder) | X | 54 | 55 | 38 | D2 | D3 |
| 2 (elbow, measured relative to link 1) | Y | 60 | 61 | 56 | D18 | D19 |

Each output shaft has a 600 PPR quadrature encoder, read in x4 mode (2400 counts/rev, 0.15° per count). Every encoder pin is a hardware interrupt pin, so every edge of both channels is counted.

On the RAMPS, these pins are the signal pins of the endstop headers: D2 = X-max, D3 = X-min, D18 = Z-min, D19 = Z-max. Each header also has 5 V and GND, which can power the encoder. The pins use internal pull-ups. Open-collector encoders on long cables also need external 1–4.7 kΩ pull-ups to 5 V.

D18 and D19 are the Serial1 pins, so Serial1 can't be used for anything else. For TMC2209 UART later, use Serial2 (D16/D17) or Serial3 (D14/D15) instead.

## Setup

1. **Arduino:** open `arm_controller/arm_controller.ino` in the Arduino IDE and install **AccelStepper** (by Mike McCauley) from the Library Manager. Select *Arduino Mega 2560* and upload.
2. **Python:** run `pip install -r requirements.txt`, then `python arm_gui.py`.

## Usage

- **Home:** wherever the arm is when the Mega powers up or resets counts as 0° for both joints. Opening the serial port resets the Mega, so each time you **Connect**, the arm's current position becomes home. Put the arm in its home pose before connecting.
- **Reduction (motor : output):** the number of motor turns for a given number of output-shaft turns. `5 : 1` means the motor turns 5 times for each output turn. For belts and gears, this is `output teeth : motor teeth`, so a 20T motor pulley driving a 60T pulley is `60 : 20` (or `3 : 1`).
- **Min / max angle:** the output-shaft bounds, measured from home. They must include 0°. The slider's range in steps is worked out from these bounds, the reduction, the steps per revolution and the microstepping. The Arduino also enforces the bounds as soft limits.
- **Microstepping** must match the jumpers under each driver (16 when all three jumpers are fitted on A4988/DRV8825).
- **Invert direction:** tick this if a joint moves the wrong way. In the drawing, positive angles are counter-clockwise.
- **Apply settings** sends the settings to the board and saves them to `arm_config.json`. If you change the reduction or step settings, the arm's current angle is kept.
- **STOP** (or the Esc key) decelerates both joints to a stop. **Set current as zero** makes the current pose the new home.
- **Encoders:** each joint shows three positions: the stepper count (blue), the encoder angle (green) and the difference between them. If the encoder angle runs the opposite way to the motor, tick **Invert encoder**.
  - **Re-enabling the motors** after the arm was moved by hand re-syncs the step counters from the encoders.
  - **Closed loop (positions follow encoder)** is on by default. Every commanded angle (slider, *Go to °*, *Go home*) is measured from the encoder, not the step count:
    - **Before each move:** if the step count has drifted from the encoder, the GUI resets the joint's step counter to the encoder reading, so the move starts from the true position.
    - **After each move:** if the joint ends up more than its *missed-step tolerance* away from the target by the encoder, because steps were missed during the move, the GUI re-syncs and moves again. There's no size limit on this correction.
    - **Repeat commands always move:** *Go home*, *Go to °* and releasing the slider always send the move, even if the target hasn't changed. So after pushing the arm by hand, *Go home* brings it back.
    - **When the arm is pushed while idle:** pushes of up to 10° are corrected automatically, so the arm holds its position. For larger pushes the GUI logs a message and waits for your next command, rather than swinging the arm back on its own.
  - Closed loop pauses for a joint (with a message in the log) if the encoder seems reversed or a correction doesn't reduce the error. That joint then uses the step count only, until you re-tick the checkbox or click Apply settings. If the encoder hasn't moved since power-on, that joint uses the step count only and logs a warning.
- Keep each motor's top speed under about 4000 steps/s. The GUI shows the step rate for each joint and warns you when it is too high.

## PID tab: performance reports

When a PID move ends, whether it reached the target, timed out or was stopped, the tab works out these step-response figures for each joint from the encoder data. The full definitions are in [pid_metrics.py](pid_metrics.py).

| Metric | Definition |
|---|---|
| Rise time | 10 % → 90 % of the step |
| Delay time | 0 → 50 % of the step |
| Peak time and percent overshoot | (peak − target) / step size · 100 %, also given in degrees |
| Settling time | after this time the error stays inside ±2 % of the step size, or the PID tolerance if that's larger |
| Final and steady-state error | steady-state = mean error over the last *settle time* seconds |
| Max \|error\| after reaching target | largest error once the joint first reaches the target |
| IAE, ISE, ITAE | ∫\|e\|dt, ∫e²dt, ∫t\|e\|dt: single-number costs for comparing gains |

The figures appear below the plot, and each run adds one row per joint to the **Run history** table. Double-click a row to open that run's report.

**Saved reports.** Every **hardware** run is saved by default. Saving **simulation** runs is optional; tick the box under *Performance reports* to turn it on. Each run gets a folder `pid_runs/<date-time>_<hw|sim>_J1-<Kp>-<Ki>-<Kd>_J2-…/` containing:
- `report.png`: error and response plots for both joints, marked with the settling band, the 10 %/90 % points, the peak and the settling time, plus the full metrics table.
- `metrics.csv`: the metrics table.
- `data.csv`: the raw time series (target, encoder, error and step command for each joint).
- `info.json`: the gains, target, tolerance, outcome and joint settings.

`pid_runs/summary.csv` gains one row per joint per run, with the gains and every metric. Open it in a spreadsheet and sort or filter by Kp/Ki/Kd to compare tunings.

If you change the gains during a run, the run is marked "(gains changed)". Its metrics are recorded against the gains it started with.

## PID tab: disturbance testing

The **Disturbance** box adds random noise to the joints during a PID move. It works on the real arm and in simulation.

- **How it's applied:** the noise is added to the step command sent to the motors, so each joint is pushed off where the PID is holding it. The PID never sees the noise directly; it only sees the result through the encoders, like a real load disturbance.
- **Kind of noise:** band-limited random noise, specifically an Ornstein–Uhlenbeck process: d ← a·d + σ·√(1−a²)·N(0,1), with a = exp(−2π·bandwidth·dt).
- **Amount (° RMS):** a slider from 0 to 10°, where 0 means off. You can change it during a run.
- **Bandwidth (Hz):** how quickly the noise wanders. 0.5 Hz is slow pushing; 2–5 Hz is fast jitter. On the real arm, the stepper's speed and acceleration limits also smooth the noise.
- **J1 / J2:** choose which joints get noise.

**How a noise run goes:** the joints can't settle while the noise is on, so a run lasts the full **Timeout**. The noise then switches off, the arm settles, and the run ends with the outcome *disturbance test complete*.

**What's reported for each joint**, over the period when the noise was on and the joint had already reached its target:

| Metric | Meaning |
|---|---|
| Disturbance RMS / peak | size of the noise actually applied |
| Error RMS / max \|error\| | how far the joint was pushed off target |
| Rejection ratio | error RMS ÷ disturbance RMS. About 1 means no rejection; smaller is better |

These figures appear in the tab, in the run history (*Dist °* and *RMS e °* columns), in `report.png` (where the noise is drawn on the error plots), and in `summary.csv`. Folder names end in `_dist<amount>`. A joint with its noise turned off still reports its error RMS, which shows how much the other joint's motion disturbs it.

In a noise run, the overshoot, peak and settling figures include the effect of the noise. To compare clean step responses, do a run with the noise at 0. To compare disturbance rejection between gain sets, use the same amount and bandwidth each time.

## Serial protocol (115200 baud, one command per line)

| Command | Meaning | Reply |
|---|---|---|
| `M s1 s2` | move both joints to absolute step targets | none |
| `V j spd acc` | max speed (steps/s) and acceleration (steps/s²) for joint j | `OK V j` |
| `L j min max` | soft limits in steps for joint j | `OK L j` |
| `I j 0/1` | invert the direction of joint j | `OK I j` |
| `E 0/1` | disable or enable the drivers | `OK E n` |
| `S` | decelerate to a stop | `STOPPED t1 t2` |
| `Z` | make the current position zero (step counters and encoders) | `OK Z` |
| `C j steps` | set the step counter of joint j | `OK C j` |
| `Q` | query the position | `P p1 p2 run1 run2 enabled enc1 enc2 bad1 bad2` |

`bad1` and `bad2` count invalid encoder transitions, where both encoder channels changed between two interrupts. A rising count means an edge was missed, usually because of electrical noise on the encoder wires.

The board prints `READY` when it boots. Errors come back as `ERR …`.
