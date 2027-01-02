# Cascade PID vs LQR

[Issue #5](https://github.com/danielpapa1166/MiniRobi/issues/5) is implemented
by `viz/compare.py`. It runs the existing C++ nonlinear simulator twice with
temporary config copies, selecting cascade PID (mode 2) and LQR (mode 3).
Both copies force all velocity commands to zero; every other scenario and
plant setting is identical. The source config and gains are left unchanged.
This harness compares stationary disturbance recovery. LQR now also supports
[moving references](lqr-tracking.md), but this comparison deliberately retains
the original stationary benchmark and its zero-reference metric definitions.

Install NumPy, Matplotlib and Pillow for plots and GIF export:

```sh
python3 -m pip install numpy matplotlib pillow
```

Build once, then reproduce the comparison with one command:

```sh
cmake -S . -B build
cmake --build build -j
python3 viz/compare.py
```

The command saves `docs/comparison.png`, prints a Markdown metrics table, and
writes `cascade.csv`, `lqr.csv`, `metrics.csv` and `metrics.md` under
`build/comparison/`. Each simulator CSV includes its effective config in the
header. Paths default to this repository, even when invoked from elsewhere.
Use `--sim`, `--config`, `--plot` and `--output-dir` to change them; `--show`
also opens the figure interactively. The default saves plots without a GUI.
When changing plant parameters, rate or Q/R, first regenerate and check LQR
gains as described in [the LQR guide](lqr.md).

![Nominal controller comparison](comparison.png)

The supplied scenario starts at `x = 0`, `theta = 0.1 rad`, with zero velocity
and pitch rate. A `1.5 rad/s` pitch-rate kick occurs at `1.5 s`. The run lasts
12 s at 200 Hz with five RK4 substeps per period. Torque is the combined
torque of both motors, clamped to `0.294 N*m`.

| Metric | Cascade PID | LQR |
|---|---:|---:|
| Run status | completed | completed |
| Lean settling after push (s) | 1.090 | 0.855 |
| Velocity settling after push (s) | 2.950 | 2.155 |
| Velocity excursion / overshoot (m/s) | 0.292812 | 0.204977 |
| Peak absolute lean (rad) | 0.100000 | 0.100000 |
| Peak absolute torque (N*m) | 0.100000 | 0.107364 |
| RMS torque (N*m) | 0.00699675 | 0.00419189 |
| Final position offset (m) | -2.37739e-6 | -1.48453e-9 |
| Time at torque clamp (%) | 0 | 0 |

Settling means the signal enters an absolute band and remains inside it for
the entire rest of the recorded run, with at least 0.5 s observed in band.
Default bands are `+/-0.005 rad` for lean and `+/-0.01 m/s` for velocity;
`--lean-band` and `--velocity-band` override them. Times are measured from
the last disturbance (the push here), rather than from the start of the run.
Off-grid pushes use their actual application tick. Without a push, settling
is measured from the initial state. A late push with insufficient observation
time reports `not settled`.

For a zero velocity reference, percentage overshoot is undefined. The table
reports the largest absolute velocity excursion in m/s over the whole run.
Peak lean and peak torque also cover the entire run, including the initial
condition. RMS torque is time weighted over the logged duration using each
zero-order-held command; the final row has no subsequent interval and is
excluded from this integral. Final position is signed. Clamp time uses the
same hold intervals, with a relative tolerance of `1e-6` at the limit.
Runs that fall, finish early, miss control ticks or exceed the torque clamp
are marked as failed and never claim settling. The command still saves
finite failure traces and metrics, then exits nonzero. Nonfinite or malformed
logs are rejected with an error.

For these gains, LQR settles lean about 22% sooner and velocity about 27%
sooner after the push. Peak velocity is about 30% lower and RMS torque about
40% lower, at the cost of a roughly 7% larger peak torque. Both controllers
reach nearly zero position in this ideal scenario. LQR explicitly feeds back
position; the cascade's velocity integral also reflects displacement from
its initial state when velocity sensing is ideal and its integral is not
limited. This nominal result alone does not establish their response to
sensor bias or a changed position reference.

The cascade exposes five gains (`kp`, `ki`, `kd`, `kv`, `kiv`), with inner
`ki = 0` here, plus the outer lean clamp. It is useful for the existing
velocity-step scenarios, and its separate loops can be tuned directly.
LQR has four runtime gains generated together from four state cost weights,
one effort weight, the physical model and sample rate. It is useful for
explicit position regulation and gives the smoother, faster recovery in
this comparison. Model changes require a new offline design. These runs use
the existing gains; they do not establish that either tuning is optimal.

To exercise saturation in both controllers, rerun with a shared lower clamp:

```sh
python3 viz/compare.py --torque-limit 0.08 \
  --output-dir build/comparison-limited --plot docs/comparison-limited.png
```

![Comparison with a tighter torque clamp](comparison-limited.png)

| Metric at 0.08 N*m clamp | Cascade PID | LQR |
|---|---:|---:|
| Run status | completed | completed |
| Lean settling after push (s) | 1.085 | 0.855 |
| Velocity settling after push (s) | 2.950 | 2.165 |
| Velocity excursion / overshoot (m/s) | 0.291343 | 0.207684 |
| Peak absolute lean (rad) | 0.100000 | 0.100000 |
| Peak absolute torque (N*m) | 0.080000 | 0.080000 |
| RMS torque (N*m) | 0.00689044 | 0.00406620 |
| Final position offset (m) | -2.38420e-6 | -1.50184e-9 |
| Time at torque clamp (%) | 0.125 | 0.125 |

Both controllers briefly hit the tighter clamp for 0.015 s in total, then
recover. The cascade's inner PID includes integral anti-windup; its inner
integral is disabled by the supplied `ki = 0`. Its outer velocity PI limits
its integral through the lean clamp, without torque-saturation feedback.
LQR is stateless and simply clips its requested torque; its linear optimality
and pole calculation apply to the unsaturated design. These two examples do
not determine the minimum recoverable torque limit. Mechanical parameters
are provisional and this is simulation evidence only.

The existing animation now includes five synchronized time-series plots:
position, velocity, tilt, pitch rate and combined motor torque. A moving
cursor and sample marker on every plot follow the robot's current time.
Push markers, torque limits and cascade velocity references are shown when
applicable. Use the generated logs directly:

```sh
python3 viz/animate.py build/comparison/lqr.csv
python3 viz/animate.py build/comparison/cascade.csv --speed 0.25
python3 viz/animate.py build/comparison/lqr.csv --no-plots --fixed
```

`--no-plots` restores the compact robot animation. `--fixed` keeps the camera
stationary. `--save build/replay.gif` exports the robot and time-series
dashboard together; `--fps` controls GIF frame rate and `--speed` controls
playback speed. For a standalone static plot with all five signals:

```sh
python3 viz/animate.py build/comparison/lqr.csv \
  --plot-only --save-plots build/comparison/lqr-timeseries.png
```

`--plot-only` without `--save-plots` opens the static plots in a window.
`--save-plots` without `--plot-only` saves a static plot before starting the
animation. Both full and compact replay retain the final logged sample.

Verification:

```sh
ctest --test-dir build --output-on-failure
python3 viz/test_compare.py --sim build/minirobi_sim
```

CTest registers `comparison` when NumPy, Matplotlib and Pillow are available.
It checks metrics against independent synthetic signals, scenario equality,
config preservation, fall reporting and exit status, CSV validation, PNG
output and both dashboard and compact GIF rendering. Existing controller,
model and nonlinear closed-loop tests remain part of the full suite.
