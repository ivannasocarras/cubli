# Cubli Control — Design Notes & Bring-Up Plan

Everything built today, why it exists, the maths behind it, and the order to
execute it in once the hardware is in front of you.

> **Status of every number in this document.** Nothing here has run on the
> cube. All physical constants are placeholders inherited from the reference
> paper. They are structurally correct and self-consistent, but they describe
> *a* cube, not *your* cube. Section 6 is the procedure that replaces them.

---

## 1. The problem, and why the paper doesn't solve it

`cubli_LQR_controller/balanced_cube.pdf` (Zhang, Columbia EE6602) models a
cube balancing on a **corner** with three reaction wheels: 8 states, 3 inputs,
LQR + Luenberger observer + H₂ + H∞. We reproduced it in Simulink first,
because it is the reference the whole project is anchored to.

Two things came out of that reproduction, and they set the direction for
everything else.

**The paper's model input is motor armature voltage.** Its `B` matrix maps
volts directly to torque, assuming a plain DC motor driven by an H-bridge.
Your hardware is a Nidec 24H with an **internal driver**: you hand it a PWM
duty and it regulates *speed*. Feeding a torque-input controller to a
speed-controlled wheel is the single most common reason these builds never
balance. Section 4 rebuilds the model around what the hardware actually
accepts.

**The paper's own LQR is not physically realisable.** Reproducing its design
(`Q = 100·I₈`, `R = 0.01·I₃`) gives a peak wheel speed of 634 rad/s — which
matches the paper's stated ~600 rad/s and validates our transcription — but a
peak demanded voltage of **~65,000 V**. The paper reports the wheel speed for
its LQR and never reports the voltage. It does report voltages for H₂
(900 V, rejected as unrealistic) and H∞ (30 V, accepted). Our tuning study
makes the LQR number visible.

Also worth knowing: the paper's `A` matrix is internally inconsistent with its
own differential equations in the wheel-coupling terms (row 1 columns 7–8, and
a sign on row 3). We built the nonlinear plant from the `A`/`B` matrices the
controller was actually designed against rather than from the printed ODEs, so
the comparison isolates the geometric nonlinearity instead of the paper's
typos.

---

## 2. The MATLAB / Simulink layer

All in `cubli_LQR_controller/`. Two groups: the **corner model** (understanding
the paper) and the **edge model** (what you will actually run).

### 2.1 Corner model — reference reproduction

| File | Purpose |
|---|---|
| `cubli_lqr_params.m` | Physical constants, 8-state `A,B,C,D`, LQR gain, observer gain `L`. Auto-loaded by the `.slx` models. |
| `build_cubli_lqr_model.m` → `cubli_lqr.slx` | Closed-loop full-state feedback |
| `build_cubli_observer_model.m` → `cubli_lqr_observer.slx` | Controller driven by a Luenberger observer |
| `build_cubli_nonlinear_model.m` → `cubli_lqr_nonlinear.slx` | Linear-designed `K` on the nonlinear plant |
| `cubli_nl_plant.m` | Nonlinear state derivative (shared by Simulink and `ode45`) |
| `tune_cubli_lqr.m` | Q/R trade study |
| `compare_linear_nonlinear.m` | Linearisation validity sweep |

The `build_*.m` scripts **generate** the `.slx` files — they are not the models.
Run one to (re)create its model. Each `.slx` carries `PreLoadFcn`/`InitFcn`
callbacks that run `cubli_lqr_params`, so you can open it and press Run with no
setup, provided MATLAB's Current Folder is `cubli_LQR_controller`.

**Observer.** The paper solves an LMI with `cvx`. We used dual-LQR (Kalman)
instead — no toolbox needed. `L = lqr(A', C', Qo, Ro)'`, which makes `A − LC`
Hurwitz by duality. First attempt gave two poles at −1.3 rad/s, *slower* than
the controller's −7, so the estimate lagged. Weighting the unmeasured rates
(states 1–2, which are only observable through their integrals) moved the
slowest pole to −10. Estimation error decays to 1.4e−8.

**Nonlinear plant.** Only the gravity term is nonlinear; motor and coupling
terms are genuinely linear in the states. So `cubli_nl_plant` computes
`A·x + B·u` with the two gravity entries replaced by `sin`/`cos` forms.
Because `d/dα[sin α cos β] = 1` and `d/dβ[…] = 0` at the origin, its Jacobian
at zero equals `A` **exactly** — verified numerically to 1.4e−11. The
controller is therefore tested against a plant that agrees with its design
model to first order.

Result: the linear-designed `K` recovers the nonlinear plant even from 60°,
because `sin α < α` makes real gravity *weaker* at large tilt than the linear
model assumes. The linearisation is conservative here.

**Two Simulink traps worth remembering** (both fixed, both non-obvious):

- A MATLAB Function block in a feedback loop cannot infer its input widths —
  the loop gives it nothing to anchor to. Pin the port sizes explicitly.
- A Saturation block with zero-crossing detection, driven hard into its limit
  by an aggressive gain, will stall the solver (step size collapsed to 1e−19).
  Disable zero-crossing there, and use a stiff solver (`ode15s`) — the closed
  loop has motor poles near −2.9e5, which is punishing for `ode45`.

### 2.2 Edge model — the one you will run

**`edge_balance_model.m`** is the design script. Single axis, speed-controlled
wheel, discrete LQR, feasibility checks, and a paste-ready C gain block.

### 2.3 Hardware-facing scripts

| File | Input | Output |
|---|---|---|
| `fit_motor_characterization.m` | `motor_char.log` | `T`, `w_max`, effort→speed map, speed-vs-torque verdict, brake times |
| `jumpup_feasibility.m` | parameters | Whether EDGE (jump-up) is reachable |
| `pil_edge_balance.m` | serial port | Firmware control law vs model, overlaid |
| `replay_balance_log.m` | `balance_run.log` | Fits `a21` and `k/T` from real data |

---

## 3. The maths

### 3.1 LQR

Minimise `J = ∫ (xᵀQx + uᵀRu) dt`. The optimal law is `u = −Kx` with
`K = R⁻¹BᵀP` and `P` solving the algebraic Riccati equation. `Q` prices
deviation, `R` prices effort. Only their *ratio* matters.

We design in **discrete** time (`c2d` ZOH at 200 Hz, then `dlqr`), because the
loop is discrete and at these dynamics the continuous gain is not automatically
safe when sampled.

### 3.2 Edge plant with a speed-controlled wheel

Let `θ` = tilt from balance, `ω` = wheel speed relative to body, `u` = commanded
wheel speed. With `J = I₁ + I₂`, `k = I₂/J`, `a₂₁ = mgl/J`:

```
θ'' = a₂₁·sin(θ) − (k/T)·(u − ω)      body, reacting against the wheel
ω'  = (u − ω)/T                        the driver's own speed loop
```

Two modelling decisions matter here.

**The driver's lag `T` is a state, not an assumption.** You measure it in the
characterisation sweep and it enters the model directly. The alternative —
having the LQR output wheel *acceleration* and integrating it into a setpoint —
assumes the inner loop is infinitely fast. If `T ≈ 0.3 s` that is badly wrong.

**Wheel speed `ω` is a state and is penalised in `Q`.** Without that term the
controller happily winds the wheel up until it saturates and the cube falls.
Regulating wheel speed is part of the control objective, not housekeeping.

Linearised (`sin θ ≈ θ`):

```
A = [ 0    1    0   ]        B = [ 0    ]
    [ a₂₁  0    k/T ]            [ −k/T ]
    [ 0    0   −1/T ]            [ 1/T  ]
```

Controllable iff `a₂₁ ≠ 0` and `k ≠ 0` (det of the controllability matrix is
`a₂₁·k²`).

### 3.3 Why the biased-wheel scheme reuses the same gain

**A wheel spinning at constant speed exerts no reaction torque — only changes
in speed do.** So `(θ=0, ω=ω_bias, u=ω_bias)` is a genuine equilibrium. Define
`ω̃ = ω − ω_bias` and `ũ = u − ω_bias`; substituting leaves the dynamics
algebraically identical. The controller runs on `ω̃` and adds the bias back at
the output. **No gain redesign.**

The cost is momentum headroom: unbiased the command may swing `[−w_max, +w_max]`;
biased and never crossing zero it is confined to `[w_min, w_max]`. On
placeholders this cut the recovery envelope from 17.5° to 8.0°.

Use it only if the sweep shows a large deadzone or high minimum speed —
balancing needs small bidirectional corrections, and a speed-controlled BLDC is
worst at exactly that near zero, where every correction is a direction reversal.

### 3.4 Jump-up (EDGE), and why it is a different problem

Not a balancing problem; none of the LQR applies. It is an impulse manoeuvre:

1. Spin the wheel to `ω_w`, storing angular momentum `I₂·ω_w`
2. Brake it hard; that momentum transfers to the body about the pivot:
   `θ̇₀ = I₂·ω_w / J`
3. The body coasts up against gravity
4. **The balance controller must catch it at the top**

Energy to raise the centre of mass from flat (`θ_flat = 45°` for a symmetric
cube) to balanced:

```
Δh = l·(1 − cos θ_flat)          ½·J·θ̇₀² ≥ m·g·Δh
θ̇_min = √(2·m·g·Δh / J)          ω_needed = J·θ̇_min / I₂
```

Arrival rate at the top, by energy conservation:

```
θ̇_arr = √(θ̇₀² − θ̇_min²)
```

So there are **two** bounds. Too slow and it never arrives; too fast and it
arrives spinning faster than the balance controller can arrest.

`ω_needed` scales as **1/I₂** — doubling wheel inertia halves the speed
required. Lowering the centre of mass helps only as `√l`. If the jump-up is
marginal, a heavier wheel is the fix, not a faster motor.

### 3.5 Parameter identification from a real run

Every term in `θ'' = a₂₁·sin θ − (k/T)(u − ω)` is logged, and `θ''` comes from
differentiating the logged gyro rate. So the two physical parameters fall out
of a **linear least squares** — no optimiser, no guessing at inertias:

```
θ''  =  [ sin θ ,  −(u − ω) ] · [ a₂₁ ; k/T ]
```

This is why the balance task logs CSV. Log rate costs accuracy, because of the
differentiation: measured against synthetic data of known parameters, 20 Hz
underestimates `a₂₁` by ~12%, 100 Hz by ~6%, 200 Hz by ~4%.

---

## 4. Firmware

### 4.1 Layout

```
main/
  motor/      driving the hardware and measuring it
    motor.c/h                  PWM, direction, PCNT encoder, ARM INTERLOCK
    motor_characterization.c/h duty sweep + brake timing
  controls/   deciding what the wheels should do
    balance_control.c/h        the control law, as a pure function
    balance_task.c/h           200 Hz runtime: state machine, safety, sensing
    balance_storage.c/h        balance point in NVS
    cube_mode.c/h              operator's commanded mode (from the app)
    pil_harness.c/h            processor-in-the-loop
    reaction_wheel_task.c/h    original bang-bang demo
```

### 4.2 The arm interlock — read this before powering anything

Enforced in **`motor.c`, the driver** — not in the control tasks. While
disarmed:

- `motor_set_speed()` forces the stopped duty regardless of what was asked
- `motor_start()` refuses to release the brake
- disarming immediately brakes every motor that has been through `motor_init()`

So no control path can spin a wheel while idle: not a bug in the balance task,
not a stale command, not a mode that forgot to check.

**Motors boot DISARMED.** Every mode that wants them must arm explicitly.
`balance_task` arms at exactly one point — the moment it engages — and disarms
on every exit: operator stop, fault, tilt cutoff, spin-up timeout.

### 4.3 Modes

One `#define` in `main.c` picks who owns the motors. Only one may run; they all
configure the same LEDC channels and PCNT units.

| Mode | Does | Safe unattended? |
|---|---|---|
| `BANG_BANG` | Original tilt-follower | No — arms on boot |
| `CHARACTERIZE` | Duty sweep + brake timing, then stops | **Clamp the cube** |
| `BALANCE` | Single-axis LQR, app-commanded | Yes — boots disarmed, waits for the app |
| `PIL` | Runs control law against MATLAB | Yes — touches no motors |

### 4.4 Control law as a pure function

`balance_control.c` has no hardware or RTOS dependency. The only state carried
between calls (latched direction) is passed in and returned. `balance_task` and
the PIL harness call **the identical function** — not a copy, which would drift
and quietly stop proving anything.

### 4.5 `balance_task` state machine

```
CAPTURE ──(held still 1 s)──> IDLE ──(app: MODE=BALANCE
                               │       + held near balance 200 ms)──> [SPINUP] ──> ACTIVE
                               │                                                     │
                               └──────────────── FAULT <──────────────────────────────┘
                                        (sticky until reset)
```

- **CAPTURE** — first boot only. Measures the balance point, saves to NVS.
- **IDLE** — braked and disarmed. Dead end without an app command; powering on
  never spins a wheel.
- **SPINUP** — biased scheme only. Engaging with a stopped wheel would present
  an `ω̃` error of `−bias` and provoke an enormous first command.
- **ACTIVE** — closed loop. Operator stop is checked *before* the safety trips,
  so stopping is never reported as a fault.
- **FAULT** — sticky until reset. A controller that re-arms itself while you
  are handling the cube is how people get hurt.

Trips: tilt > 20°, wheel overspeed, IMU frozen (gyro bit-identical for 20
cycles — a live gyro never repeats), battery < 13.2 V (ignoring `0.0` = no
reading).

### 4.6 Balance point

The cube stands on an edge, so upright is a **nonzero** Euler reading that
depends on how the frame, wheels and battery actually sit. It is measured, not
derived, and kept in NVS (`balance_storage.c`) so it survives reboots. A wrong
offset drives the cube over instead of catching it.

### 4.7 Command channel

The app previously could not command anything — telemetry was one-directional
and inbound WebSocket frames were discarded. Now `ws_telemetry_server.c` passes
text frames to `cube_mode_apply_command()`, which accepts `MODE=IDLE` and
`MODE=BALANCE`. Unrecognised text changes nothing.

`MODE=IDLE` disarms immediately, without waiting for the control task's next
cycle. `MODE=BALANCE` deliberately does **not** arm — only the controller arms,
once it is genuinely ready.

Commands are **WiFi only**; BLE telemetry is notify-only, and `sendCommand`
returns `false` there so the UI can say so.

---

## 5. App

- **SELF-BALANCE** (was FLAT) — commands `MODE=BALANCE`. Assisted start: you
  hand-place the cube on an edge and the LQR holds it.
- **IDLE** — commands `MODE=IDLE`, which disarms the interlock.
- **EDGE / CORNER** — still placeholders, so they command `MODE=IDLE`. Selecting
  an unimplemented mode disarms rather than leaving wheels live.

The selection only moves **after** the command is away, so the screen cannot
claim a mode the cube never accepted. The E-stop is the deliberate exception: it
drops to idle regardless of send success.

---

## 6. Bring-up action plan

### Phase 0 — Bench prep

- [ ] Cube **clamped** or wheels off the frame for Phases 1–3
- [ ] Battery charged; confirm the sense divider is soldered to GPIO1 (until
      then the reported voltage is meaningless and the battery trip is blind)
- [ ] Serial monitor working; know how to redirect it to a file
- [ ] A way to cut power fast that is not the app

### Phase 1 — Measure the cube (no power needed)

| Symbol | What | How | Goes in |
|---|---|---|---|
| `m` | Total mass | Kitchen scale | `edge_balance_model.m`, `jumpup_feasibility.m` |
| `l` | Pivot edge → CoM | Balance on an edge; or `s/√2` for a symmetric cube | both |
        perpendicular distance from the pivot edge to the centre of mass
| `I₁` | Body inertia about the pivot edge | CAD, or pendulum swing period | both |
| `I₂` | Wheel spin inertia | Geometry (`½mr²` for a disc), or spin-down | both + `fit_motor_characterization` |

total mass
perpendicular distance from the edge were going to balance to the centre of mass 
body inertia same edge
wheel spin inertia

`I₂` is the one to get right: every torque number scales linearly with it, and
`ω_needed` for the jump-up scales as `1/I₂`. Time constants do **not** depend
on it — trust those first.

### Phase 2 — Characterisation run

```
# main.c:  #define CUBLI_MODE  CUBLI_MODE_CHARACTERIZE
idf.py build flash
idf.py monitor > motor_char.log
```

Runs ~3 min, one wheel at a time, then stops itself and goes quiet.

**Expect:** effort levels `3 5 8 12 16 20 35 50 65 80 95`, both directions, each
a step from rest plus a release; then two brake tests per axis.

**Watch for, on the spot:**

- **Negative `ω` against a CW command** → DIR line or encoder channels wired
  backwards. **Fix this before anything else** — the entire sign convention of
  the controller depends on it.
- Nothing turning below ~20% effort → large deadzone, likely to force the
  biased-wheel scheme.

### Phase 3 — Fit, and read the verdicts

```matlab
fit_motor_characterization('motor_char.log', I2)
```

Three gating outputs:

**a) Speed vs torque control.** Expect `SPEED-CONTROLLED` (high R²). That
confirms the restructured model is the right one. If it comes back
torque-controlled, tell me — the model changes.

**b) The low-effort region.** Note the lowest effort that turns the wheel and
the minimum sustainable speed. Compare against ~45 rad/s (the command for ~0.5°
of tilt error). If the minimum speed is far above that you cannot make fine
corrections → biased-wheel scheme.

**c) Brake timing.** `brake_hard` is the number that matters (`brake_coast` is
the PWM ramp-down and irrelevant to a jump-up). Budget ~93 ms on placeholder
geometry — re-derive from `jumpup_feasibility.m` once `l` and `I₁` are real.

Also record `T` (spin-up ≈ coast-down time constant), `w_max`, and the
effort→speed line (`slope`, `intercept`).

### Phase 4 — Design the controller

Put Phase 1 and Phase 3 numbers into the `PARAMETERS TO MEASURE` block of
`edge_balance_model.m`, then run it.

**Read, in order:**

1. `controllable (rank 3)` — if not, the parameters are wrong.
2. **Recovery envelope** — the headline. The largest tilt it can catch. Below
   ~3° treat as a hardware limitation, not a tuning problem.
3. Peak wheel speed vs `w_max`, and whether the command saturates. Saturation
   means the loop is effectively bang-bang with no margin.
4. If a deadzone forced it, compare the biased envelope (expect roughly half).

Tune `R` so the command stays inside `w_max` for realistic tilt. Below a point,
lowering `R` just rails the command; above ~1 the gains stop changing.

Then paste the printed C block over the placeholders in
`controls/balance_control.h` (gains, `SPD_MAP_*`, `WHEEL_OMEGA_MAX`), and set
`BALANCE_WHEEL_MIN_RAD_S` from Phase 3.

Optionally run `jumpup_feasibility.m` with the same numbers to size EDGE.

### Phase 5 — PIL: prove the firmware matches the model *before* the cube

```
# main.c:  #define CUBLI_MODE  CUBLI_MODE_PIL
idf.py build flash
# close the serial monitor, then in MATLAB:
pil_edge_balance("COM7")
```

Touches no motors. **Expect `PASS`** — max θ divergence < 0.05°.

A `MISMATCH` means the C and the model disagree: check `LQR_K`, the sign of
`θ`, the speed map, the clamp limits. **Do not proceed to a real balance
attempt with a mismatch** — you would be debugging a control bug by watching
the cube fall over.

This validates the maths only: not timing, jitter, encoder quantisation, or the
driver.

### Phase 6 — Balance point capture

```
# main.c:  #define CUBLI_MODE  CUBLI_MODE_BALANCE
idf.py build flash
```

Boots into `CAPTURE` (first time only). Hold the cube balanced on its edge, by
hand, still, for ~1 s. It averages the angle, saves to NVS, logs the value, and
drops to `IDLE`.

**Verify** the captured value is plausible (tens of degrees for an edge stand,
not ~0). Re-run with `BALANCE_FORCE_RECAPTURE 1` if you move hardware.

### Phase 7 — Pre-flight checklist

Before the first real attempt, confirm **all** of:

- [ ] PIL passed
- [ ] Balance point captured and sane
- [ ] Wheel direction sign verified in Phase 2
- [ ] Recovery envelope from Phase 4 is comfortably more than you can hand-place
      to (a few degrees)
- [ ] Battery sense wired, or accept the battery trip is blind
- [ ] **Hinged jig or tether** so it can only rotate about the one axis and
      cannot fall
- [ ] `BALANCE_ANGLE` / `BALANCE_RATE` / `BALANCE_MOTOR_PINS` match the edge and
      wheel you are actually using (default X/roll)
- [ ] App connected over **WiFi** (commands do not work over BLE)
- [ ] Phone in hand with IDLE reachable in one tap

### Phase 8 — First balance attempt

1. App shows IDLE. Motors disarmed — confirm you can't get a wheel to move.
2. Hold the cube on its edge near the balance point.
3. Tap **SELF-BALANCE**. Firmware arms only once you hold within ~3° for
   ~200 ms.
4. Ease off gradually. Do not let go on the first attempt.
5. **Expect:** wheel activity opposing your disturbances. Full balance is
   unlikely first try.
6. Any trip → FAULT, wheels braked, sticky until reset. That is correct
   behaviour, not a failure.

**Stop immediately if:** the wheel drives *with* the tilt instead of against it
(sign error — recheck the balance point and the direction convention), or it
oscillates with growing amplitude (gains too hot, or `T` is wrong).

### Phase 9 — Close the loop on the model

```
idf.py monitor > balance_run.log     # during the attempts
replay_balance_log('balance_run.log')
```

Fits `a₂₁` and `k/T` from what the cube actually did. If they disagree with
Phase 4, your inertia estimates were off — correct them, regenerate the gains,
repeat. For a dedicated identification run, drop `BALANCE_LOG_DECIMATION` to 2
(100 Hz) and confirm control timing still holds.

This is the loop worth repeating: **measure → model → design → test → refit.**

---

## 7. Quick reference

| Want to | Do |
|---|---|
| Change mode | one `#define CUBLI_MODE` in `main.c`, rebuild, flash |
| Regenerate gains | `edge_balance_model.m` → paste into `balance_control.h` |
| Re-measure balance point | `BALANCE_FORCE_RECAPTURE 1` |
| Turn off CSV logging | `BALANCE_LOG_CSV 0` |
| Enable biased wheel | `BALANCE_USE_WHEEL_BIAS 1` (integer toggle — the preprocessor cannot compare floats) |
| Disarm from the app | IDLE, or the E-stop |

**Placeholder figures, for orientation only:** gains
`[−5214.81, −698.83, −2.0545]` @ 200 Hz; recovery envelope 17.5° (8.0° biased);
jump-up needs 610 rad/s of 800 with an 8%-wide usable window; brake budget
~93 ms.
