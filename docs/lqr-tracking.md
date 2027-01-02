# Moving-reference LQR

Mode 3 supports forward/reverse driving, slew-limited braking and holding the
final target position. The existing four gains, mode numbers, plant equations,
RK4 integrator, 200 Hz control rate and torque clamp are unchanged. The default
command is still zero, so the existing stationary scenario behaves as before.

The reference and feedback are

```text
state     = [x, v, theta, theta_dot]
reference = [x_ref, v_ref, 0, 0]
tau       = clamp(-K * (state - reference), torque_limit)
```

The negative sign and generated gain signs are preserved. Torque is the
combined motor torque in N*m. Positive pitch is forward lean. Position is
still controlled: while moving, the target moves; after braking it stays at
its final value. A push after stopping must not redefine that target.

For constant velocity in the ideal frictionless plant, an upright reference
with zero nominal torque is feasible. Its position advances by `Ts*v_ref`.
The existing discrete closed-loop poles therefore describe unsaturated
constant-speed tracking errors as well as stationary regulation. During a
velocity ramp the reference keeps zero pitch and has no acceleration
feedforward; transient tracking errors and temporary lean are expected.
No additional integral state or gain redesign is needed for this task.

`controller/longitudinal_reference.hpp` implements portable reference
generation, separately from `controller/lqr.hpp`. Both use `ctrl::Real`
(`float`), named measurement fields, no heap, I/O, exceptions or runtime
matrix operations. `Lqr::step(measurement, dt)` retains zero-reference feedback;
the overload accepting `LongitudinalReference` subtracts position and velocity
references. Its `reset()` remains stateless.

The generator distinguishes the requested command `v_cmd`, shaped velocity
`v_ref`, and target position `x_ref`. At each control tick:

1. Clamp the requested speed to the symmetric speed limit, then move `v_ref`
   toward it by at most `max_accel*Ts`.
2. Snapshot the current `x_ref` and updated `v_ref`. Use this snapshot for
   feedback and the CSV row at this tick.
3. Advance `x_ref` for the next tick by `v_ref*Ts`, subject to the lead guard.

Reference integration occurs once per control period, never per RK4 substep.
Zero command slews the velocity down, then keeps the final target fixed.
New commands do not reset position or velocity references. Startup calls
`reset(initial_measured_position)`, which sets both command and velocity to
zero. A future disable/re-enable path must call this reset explicitly;
reusing a stale trajectory would be incorrect. The simulation initializes a
fresh generator for every run.

Default limits, also used when old configs omit these keys:

```ini
lqr_max_speed = 0.4          # m/s
lqr_max_accel = 0.5          # m/s^2
lqr_max_position_lead = 0.25 # m
```

The loader requires finite positive limits representable in `ctrl::Real`.
Commands must also be finite and fit the controller scalar; commands beyond
the speed limit are accepted and clamped during shaping. Other controller
modes do not require these limits. They are provisional simulation settings,
not measured hardware limits.

The lead guard limits only additional advance away from the robot. With
`lead = x_ref - measured_position`, a positive increment cannot increase lead
beyond `max_position_lead`, and a negative increment cannot increase negative
lead beyond its symmetric bound. Reversal can unwind an existing lead.
External disturbances may put the actual error beyond that bound; the guard
does not forcibly move the stored target. Once stopped it preserves the
target even after a push. While the guard is active, position progression
can be slower than `v_ref`. This is protective reference management, not a
stability guarantee or complete anti-windup mechanism. Torque saturation
remains separate; a nonpositive torque limit still means unlimited output.

Build and run the nominal forward-and-stop example from the repository root:

```sh
cmake -S . -B build
cmake --build build -j
build/minirobi_sim config/robot.cfg build/lqr-forward.csv \
  controller=3 velocity_ref=0.3 velocity_ref_time=2 velocity_ref_stop_time=6
python3 viz/animate.py build/lqr-forward.csv
```

The simulator accepts optional numeric `key=value` overrides after its two
original arguments. Overrides are applied before setup loading and recorded
in the CSV header; the source config is unchanged. The same keys can instead
be edited in a config copy. Use `velocity_ref=-0.3` for reverse travel.

`velocity_ref` is the raw command applied at `velocity_ref_time`. Before that
time the command is zero. Optional `velocity_ref_stop_time` commands zero;
its default `-1` disables the stop. Further changes use paired numeric keys
`velocity_ref_2` / `velocity_ref_time_2`, then `_3`, `_4`, etc. Events are
applied at the first control tick at or after their time, in time order.
Use distinct event times. Extra pitch-rate kicks similarly use
`push_theta_dot_2` / `push_time_2`, etc. The original push keys retain their
semantics, and cascade still consumes the command directly without shaping.

Example reversal, with extra time to settle on the reverse plateau and stop:

```sh
build/minirobi_sim config/robot.cfg build/lqr-reversal.csv \
  controller=3 velocity_ref=0.3 velocity_ref_time=2 \
  velocity_ref_2=-0.3 velocity_ref_time_2=6 \
  velocity_ref_stop_time=12 t_end=18
```

The original CSV columns retain their names and order:

```text
t,x,x_dot,theta,theta_dot,tau,v_cmd,v_ref,x_ref
```

The three appended columns are the raw requested speed and references used
for that row's torque. In cascade mode `v_ref` equals its unshaped command;
`x_ref` is unused and logged as zero. In angle-only/free-fall modes both
references are unused and zero. Older six-column logs still load. Replay and
static plots overlay the raw command and shaped reference on velocity, and
the LQR position target on position; extra pushes are marked too.

```sh
python3 viz/animate.py build/lqr-forward.csv \
  --plot-only --save-plots docs/lqr-tracking.png
```

![Forward movement and position hold](lqr-tracking.png)

Measured using the supplied plant, gains, `theta0=0.1 rad`, the original
`1.5 rad/s` push at `1.5 s`, five RK4 substeps and the limits above:

| Scenario | Final x_ref (m) | Final x (m) | Plateau max error (m/s) |
|---|---:|---:|---:|
| Forward | 1.200005 | 1.199990 | 0.016797 |
| Reverse | -1.200005 | -1.199990 | 0.019798 |
| Forward/reverse transition | -0.420000 | -0.419985 | 0.016797 |
| Forward plus pushes at 4 and 9 s | 1.200005 | 1.200084 | 0.006611 |

All four runs complete without a fall. Peak absolute pitch is `0.1 rad` and
peak absolute torque is `0.107364 N*m`, below the `0.294 N*m` clamp. The
nominal lead guard remains inactive. Small differences from exact reference
distances reflect floating-point accumulation. Forward/reverse plateau
errors are measured over 4.5–5.9 s. Reversal also checks 10.5–11.9 s; its
larger velocity change needs a longer acceleration/recovery window. The
moving-push case checks 5.5–5.9 s after the additional kick. Extra kicks are
`0.5 rad/s` at 4 s while moving and at 9 s after stopping. The final target
remains unchanged through the stopped push.
Forward/reverse commands last from 2–6 s and runs end at 12 s. The reversal
commands +0.3 m/s at 2 s, -0.3 m/s at 6 s, stops at 12 s and ends at 18 s.

Verification commands:

```sh
python3 model/design_lqr.py --config config/robot.cfg --check
ctest --test-dir build --output-on-failure
ctest --test-dir build -V -R '^closed_loop_lqr_'
```

`longitudinal_reference` checks symmetric speed/slew limits, integration
timing, braking, explicit reset, invalid commands, obstruction guards and
target retention after displacement. `lqr` retains zero-reference tests and
adds reference-error and saturation checks. `setup` checks config defaults,
invalid limits/commands, extra events and off-grid tick timing. New nonlinear
tests are `closed_loop_lqr_forward`, `_reverse`, `_reversal` and `_pushes`.
They retain the specified balance/torque limits, require plateau velocity
error at most `0.03 m/s`, and check final position error at most `0.01 m`,
speed at most `0.01 m/s`, pitch below `1e-3 rad` and rate below `1e-2 rad/s`.
They also check reference integration and slew on every tick. Optional
Python tests verify CSV timing against the actual torque calculation,
command-line overrides and reference plotting, while retaining older logs.

No changes were made to gain design, the symbolic model or plant dynamics.
Acceleration feedforward, persistent-load compensation, LQI, yaw, sensors,
actuator dynamics and embedded integration remain future work. These are
nominal simulation results with provisional mechanical parameters.
