# Measuring m, l, I1 and I2 on the bench

For the 15.2 cm cube at m = 0.945 kg, every expected value below follows from
those two numbers. Check each measurement against them on the spot rather than
finding out at the model.

## Predictions to check against

| Quantity | Expect | Hard bound |
|---|---|---|
| `l` (pivot edge → CoM) | **0.1075 m** (= s/√2) | can never exceed s·√2 = 0.215 m |
| `I1` | **0.0146 – 0.0170 kg·m²** | — |
| `I_edge/(m·l²)` | **1.33 – 1.56** | must exceed 1.0 for any rigid body |
| pendulum period | **0.76 – 0.82 s** | 20 cycles = 15–16 s |
| fall rate √a21 | 7.7 – 8.3 rad/s | τ ≈ 0.13 s |
| `I2` | 2e-5 – 7e-4 kg·m² | — |

The fall rate is set by the cube's **size**, not by anything you can tune. A
15.2 cm cube falls with a ~0.13 s time constant however the mass is arranged,
which is why the speed-loop lag `T` has to come in under ~44 ms.

---

## Step 0 — Fix the configuration, once

Everything below must be measured on the cube in **exactly** the state it will
balance in. Any mass that moves between measurements invalidates the whole set.

- Battery installed and strapped down. Not "resting in place."
- All three wheels mounted, all fasteners torqued.
- PCB mounted, every cable zip-tied along its final route.
- Power OFF. Nothing spinning, nothing energised.
- Mark the **pivot edge** with tape. It is the edge parallel to the balancing
  wheel's spin axis — the reaction wheel has to make torque about the tipping
  axis, so its axle is parallel to that edge. A cube has 12 edges and your mass
  distribution is not symmetric; `I1` differs between them.
- Label two adjacent faces A and B, and one corner of the pivot edge as the
  origin. Every coordinate below refers to that origin.

## Step 1 — m

Kitchen scale, whole cube, final configuration. You have this: **0.945 kg**.
Re-weigh if anything is added or removed after this point.

## Step 2 — l, perpendicular distance from the pivot edge to the CoM

Put the pivot edge along x, running from your marked origin. The CoM sits at
(x_c, y_c, z_c). Only the two coordinates perpendicular to the edge matter:

```
l = sqrt(y_c^2 + z_c^2)
```

At the geometric centre y_c = z_c = s/2 = 0.076 m, giving l = 0.1075 m.

### Method A — knife-edge balance (if the faces sit flat)

1. Clamp a thin straight rod horizontally — 3–5 mm steel rod, a drill bit
   shank, the spine of a metal ruler. Check it is level.
2. Rest the cube on it, one face down, rod parallel to one pair of face edges.
3. Slide the cube until it balances and holds with no finger on it. Approach
   the balance point from both directions and take the midpoint of the range
   where it holds — that range is your uncertainty.
4. The CoM lies in the vertical plane through the rod. Mark where the rod line
   crosses the face and measure that offset from your origin edge. That is one
   coordinate.
5. Rotate the cube 90° about the vertical, same face down, repeat. Second
   coordinate.
6. Stand it on an adjacent face and repeat once. Third coordinate.

### Method B — plumb line (if wheels protrude and it will not sit flat)

1. Hang the cube from a single point on its frame — a corner bracket, a screw
   head, anything that lets it swing free. Let it settle completely.
2. Hold a plumb line (thread + nut) against that same suspension point so it
   hangs down across the face. Mark the line on the cube.
3. Re-hang from a different point, ideally one that makes the cube hang at a
   very different attitude — near 90° from the first. Mark the second line.
4. The two lines cross at the CoM projected onto that face.
5. Repeat on an adjacent face for the third coordinate.

Method B is usually the one for a Cubli, because motors protrude from the faces.

### Then

Compute `l = sqrt(y_c^2 + z_c^2)` from your origin.

**Check:** `l` must land near 0.1075 m. Under ~0.08 m or over ~0.14 m means the
battery is far off centre — possible, but verify before believing it. Over
0.215 m is outside the cube and is an arithmetic error.

## Step 3 — I1, by swinging the cube about the pivot edge

Hung from a horizontal axis a perpendicular distance d below the suspension, a
rigid body swings with

```
T = 2*pi*sqrt( I_p / (m*g*d) )
```

Balanced on that same edge it obeys the identical equation with the sign
flipped — upright is just the upside-down pendulum. So when the swing axis *is*
the pivot edge:

```
a21 = (2*pi/T)^2
```

The period gives `a21` **directly, with no mass and no lever arm**. That is the
number the controller lives on, and it is immune to errors in `m` and `l`.

### 3a — Build the pivot

You cannot rest the edge on a table and swing it; that is the inverted case and
it falls over. The pivot must be **above** the centre of mass, so the cube hangs
from the marked edge.

**Option A — two wire hooks (best).** Bend two hooks from a straightened
paperclip. Fix one at each *end* of the marked edge — tape, epoxy, or a screw
into the frame corner — so the inside of each bend sits on the edge line. Hang
both over a horizontal steel rod clamped across two supports.

Why this one:

- Thin wire on a hard round rod is nearly a knife edge: friction is negligible
  and it rings for 50+ cycles.
- Two hooks at opposite ends **constrain it to one plane.** A single-point hang
  lets the cube swing sideways and twist at the same time, producing beating and
  a period that is simply wrong.
- The axis lands on the edge, so d = l exactly and no transfer is needed.

**Option B — rod taped along the edge.** Tape a thin straight rod along the
outside of the pivot edge, protruding a few cm past each end. Rest the ends in
two V-cradles — two stacks of books with a gap, two V-blocks, two pen barrels
taped into a V. Two corrections: set `d_pivot = l + r_rod` (the rod's axis sits
outside the true edge by its radius), and keep the rod under ~9 g so its mass is
below 1% of 0.945 kg. Keep it **thin** — a fat rod rolls, which shifts the
instantaneous axis as it rocks.

Either way: **check the axis is level** with a phone bubble level. A tilted axis
makes it swing in a tilted plane and pick up a lateral mode.

### 3b — Prep the cube

**Lock the balancing wheel's rotor.** This is the one whose axis is parallel to
the swing axis. Wedge it, tape it to the frame, jam a shim between rotor and
stator — anything rigid. A free rotor stays put while the body swings around it,
and you would measure `I1` instead of `J`, silently, with no symptom. The other
two rotors' axes are perpendicular to the swing axis; they do not rotate and do
not affect the result, but tape them so nothing rattles.

**Power off.** A disarmed motor's brake is a regenerative short, which damps
rather than locks and bleeds energy out of the swing.

### 3c — Run it

1. **Mark the bottom.** Tape a reference on the support and a matching mark on
   the cube so "passing through vertical" is a sharp visual event. The bottom is
   where it moves fastest, which makes it the most precise timing cue. The
   turning points are the worst place to time — it is barely moving there.
2. **Release at about 5°.** On a 15.2 cm cube that is roughly 9 mm of travel at
   the far face. Use a ruler and a marked stop; do not eyeball "small."
3. Hold it with one finger and **withdraw the finger** rather than releasing a
   grip. Any push adds a lateral component.
4. Watch the first few cycles. Sideways wobble, or amplitude visibly pulsing
   (growing and shrinking), means a second mode is present. Stop and re-release.
5. **Count 20 cycles, not hundreds.** One full cycle is **two** passes through
   the bottom, one in each direction — count only the passes going the same way.
   At ~0.8 s that is 16 seconds.
6. **Film it at 60 fps** instead of using a stopwatch. Scrub to the frame of the
   first bottom crossing, note the frame number, scrub to the same-direction
   crossing 20 cycles later, subtract, divide by the frame rate. That removes
   your reaction time and gets ~0.1% over 20 cycles.
7. **Three runs, averaged.** If they disagree by more than ~1%, something in the
   rig is inconsistent.

Long runs are worse, not better: the amplitude decays out of the small-angle
regime the formula assumes, and manual counting drifts.

### 3d — Compute

`T` scales as sqrt(I), so **I scales as T²** — 1% of period error is 2% of
inertia error. That is the dominant error term; nothing else here is close.

```
T0 = T_measured / (1 + theta0^2/16)     amplitude correction, 0.05% at 5 deg
J  = m*g*l*T0^2 / (4*pi^2)
I1 = J - I2
```

Subtract `I2` because `edge_balance_model.m` adds it back as `J = I1 + I2`. The
swing with the rotor locked already measured the whole assembly, so leaving it
in double-counts the wheel.

`pendulum_inertia.m` does all of this and prints the paste line.

### 3e — Judge it before trusting it

1. **Period in 0.76–0.82 s.** Outside that, the pivot is not where you think.
2. **It should ring 30–60+ cycles.** Dying inside 5 means friction is high
   enough to stretch the period.
3. **`I_edge/(m*l^2)` between 1.33 and 1.56.** Below 1.0 is geometrically
   impossible. This is the check that catches a wrong `l` or a miscount.

## Step 4 — I2, the wheel's spin inertia

"The wheel" means **everything that turns**: flywheel, hub, screws, and the
motor's rotor bell and magnets. On a Nidec 24H the rotor is a few percent of a
decent flywheel — small, never zero, always additive.

`I2` is the parameter the bring-up notes single out as the one to get right:
every torque number scales linearly with it, and the jump-up speed scales as
1/I2. Do it two ways and compare.

### Method 1 — geometry (fastest, ±10%)

Weigh each spinning part on a jeweller's scale, measure radii with calipers. All
terms are about the same spin axis, so they add directly.

```
solid disc         I = 0.5*m*r^2
annulus / ring     I = 0.5*m*(ro^2 + ri^2)
thin hoop          I = m*r^2
screw at radius r  I = m*r^2
```

Watch units: mm instead of m in a radius is a factor of 1e6.

### Method 2 — bifilar torsional pendulum (±2%, needs the wheel off)

Hang the wheel **horizontally** from two vertical threads, one each side of the
spin axis, equidistant from it. Twist a few degrees about the vertical and
release: it oscillates torsionally.

```
I2 = m_w*g*b^2*T^2 / (4*pi^2*L)        b = half the thread separation
```

Requirements that actually matter:

- the two threads must be equal length and both vertical at rest
- both equidistant from the spin axis
- the wheel must hang **level** — a tilted wheel mixes in a swinging mode
- twist under ~10°, and it must **twist**, not swing sideways

With L = 0.5 m and threads 60 mm apart, expect a period near 1.7 s, so 20 cycles
is ~34 s. Same filming technique as Step 3.

### Method 3 — in situ (no disassembly)

Uses the cube's own encoder and gyro plus the `J` you just measured.

1. Hang the cube from the pivot edge — the Step 3 rig, rotor now **unlocked**.
2. Spin one wheel to a steady `w0`.
3. Brake it hard to a stop.

Angular momentum is conserved about the pivot across the brake, so the body
picks up a kick:

```
I2*w0 = J*dtheta_dot     =>     I2 = J*dtheta_dot / w0
```

Read `w0` from the encoder just before the brake, and `dtheta_dot` as the jump
in gyro rate across it. Brake fast compared with the ~0.8 s pendulum period, or
gravity eats part of the kick before you can measure it.

`wheel_inertia.m` implements all three — set `METHOD`.

---

## Step 5 — What to do with the three numbers

Paste `m`, `l`, `I1`, `I2` into the parameter block of `edge_balance_model.m`
and run it. Read the authority check it prints.

Then fix the other half of the model: `T`, `w_max` and the effort→speed map are
still the committed placeholders. The CHARACTERIZE logs in `cubli_firmware/`
hold the real values — run `fit_motor_characterization.m`.

That matters more than the last 20% of `I1`. At a 0.13 s fall time constant the
speed loop has to be under **44 ms** to clear the model's 3× bandwidth check,
and no choice of gains recovers it if it is not.
