# Discrete LQR design

The host tool designs four-state feedback with
`state = [x, x_dot, theta, theta_dot]` and combined motor torque
`tau = -K @ (state - reference)`. It reuses `model/derive.py`, including the
motor's reaction torque on the body. It discretizes upright using an exact
zero-order hold at `1 / control_rate_hz`, then solves the discrete Riccati
equation. The nonlinear plant remains the simulation model.

With no motion command the reference stays at the initial position. For
velocity commands, mode 3 now generates a moving position reference with the
same K; see [moving-reference LQR](lqr-tracking.md) for driving, braking and
holding the final target.

Install NumPy, SciPy and SymPy in your Python environment, for example:

```sh
python3 -m pip install numpy scipy sympy
```

From the repository root, print a design and check the stored gains with:

```sh
python3 model/design_lqr.py --config config/robot.cfg
python3 model/design_lqr.py --config config/robot.cfg --check
```

Normal invocation only prints results. After changing any plant parameter,
control rate or cost weight, run the first command and copy the generated
four-key gain block into the config. Run `--check` afterward; it fails if the
stored gains are missing, nonfinite or differ from the recalculated gains
(`rtol=1e-5`, `atol=1e-7`). Tune Q/R together and regenerate K rather than
editing the gains independently.

The diagonal Q weights correspond to characteristic state scales
`[0.25 m, 0.5 m/s, 0.15 rad, 2 rad/s]`; R corresponds to `0.08 N*m` effort.
These are discrete cost choices, not hard physical limits. The existing
`torque_limit` is a simulation clamp based on estimated combined peak stall
torque. Mechanical parameters are provisional; this design is not validated
on hardware.

The initial generated gains at 200 Hz are
`[-0.259508291897, -0.252678713159, -0.820068254058, -0.0713696955807]`.
The discrete closed-loop poles are approximately `0.71455101`, `0.93660955`,
and `0.99128917 +/- 0.00475103j`.

Build and run all checks:

```sh
python3 model/design_lqr.py --config config/robot.cfg --check
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

When Python and all three packages are available at CMake configuration time,
CTest includes `lqr_design` and `lqr_gains_check`. Always run the explicit
`--check` command during gain development, even if those optional tests were
skipped. Python packages are only needed for offline design and model tests;
the C++ simulator builds and runs without them.

To run stationary LQR, select `controller = 3` with the default zero command.
Numeric command-line overrides avoid maintaining a second plant config.
Cascade mode 2 remains the default.

```sh
build/minirobi_sim config/robot.cfg build/lqr.csv controller=3
python3 viz/animate.py build/lqr.csv
```

The LQR runtime needs the four generated gains and the existing torque limit;
its reference limits have defaults for old configs. It does not read Q/R.
Python is needed only for offline design and model tests.
Modes 0 through 2 continue to accept configs without LQR keys. LQR runs at the
configured control rate, holding torque over the same nonlinear RK4 plant
substeps as other modes.

CTest includes `lqr` for the portable controller, `setup` for configuration
validation and dispatch, and two nonlinear LQR regressions: `closed_loop_lqr`
and `closed_loop_lqr_opposite`. Both use the same `simulate()` function as the
executable and load all plant parameters and generated gains from `robot.cfg`.
The second reverses both the initial lean and the pitch-rate push. No extra
plant parameter fixture is maintained. Run them with:

```sh
ctest --test-dir build -V -R '^closed_loop_lqr'
```

The test runner also accepts these equivalent commands from the repo root:

```sh
build/test_closed_loop config/robot.cfg --controller 3
build/test_closed_loop config/robot.cfg --controller 3 --opposite-lean
```

Controller overrides are applied before setup loading. Stationary LQR
regressions force the first velocity command to zero. Separate forward,
reverse, reversal and push scenarios test moving references. The original
one-argument test invocation and cascade checks remain available.

Both LQR regressions require a full run without a fall, finite logged states
and torques, peak absolute pitch at most `0.3 rad`, final absolute pitch below
`1e-3 rad`, and final pitch rate below `1e-2 rad/s`. Final absolute position
and velocity must each be below `0.01` in SI units, peak absolute position
must be below `0.1 m`, and torque must stay within the configured clamp with
floating-point tolerance. These are scenario assertions, not exact numerical
snapshots.

Measured with the supplied config at 200 Hz, five RK4 substeps, a 12 s run,
initial lean `0.1 rad`, and a `1.5 rad/s` push at `1.5 s`:

| Quantity | Nominal | Opposite lean and push |
|---|---:|---:|
| Peak absolute pitch (rad) | 0.1 | 0.1 |
| Peak absolute torque (N*m) | 0.107364 | 0.107364 |
| Peak absolute displacement (m) | 0.045839 | 0.045839 |
| Final position (m) | -1.48453e-9 | 1.48453e-9 |
| Final velocity (m/s) | 8.75506e-10 | -8.75506e-10 |
| Final pitch (rad) | 4.60319e-10 | -4.60319e-10 |
| Final pitch rate (rad/s) | -1.98568e-9 | 1.98568e-9 |

Neither run saturates the `0.294 N*m` clamp. These nominal simulation results
do not establish robustness to parameter error, sensor noise, delay or real
actuator limits. Hardware deployment, estimation and torque-to-PWM conversion
remain separate tasks.
