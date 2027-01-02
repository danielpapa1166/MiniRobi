# Discrete LQR design

The host tool designs stationary position regulation at the origin with
`state = [x, x_dot, theta, theta_dot]` and combined motor torque
`tau = -K @ state`. It reuses `model/derive.py`, including the motor's reaction
torque on the body. It discretizes the upright linearization using an exact
zero-order hold at `1 / control_rate_hz`, then solves the discrete Riccati
equation. The nonlinear plant remains the simulation model.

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
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
```

When Python and all three packages are available at CMake configuration time,
CTest includes `lqr_design` and `lqr_gains_check`. Always run the explicit
`--check` command during gain development, even if those optional tests were
skipped. Python packages are only needed for offline design and model tests;
the C++ simulator builds and runs without them.

To run LQR, copy `config/robot.cfg` to `config/lqr.cfg` and set `controller = 3`
in the copy. Keep `velocity_ref = 0`; nonzero velocity references are rejected
in LQR mode because it regulates position at zero. Velocity tracking belongs
to cascade mode 2, which remains the default.

```sh
build/minirobi_sim config/lqr.cfg build/lqr.csv
python3 viz/animate.py build/lqr.csv
```

The runtime loads only the four generated gains and the existing torque limit;
Q/R and Python are needed only for offline design. Modes 0 through 2 continue
to accept configs without LQR keys. LQR runs at the configured control rate,
holding torque over the same nonlinear RK4 plant substeps as other modes.
