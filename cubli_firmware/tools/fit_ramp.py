"""Score a balance run: fit the wheel's ramp rate and the implied balance-point error.

    python tools/fit_ramp.py balance_run.log [more.log ...]

The wheel's ramp rate during ACTIVE is a direct readout of how wrong the
stored balance point is. Holding a steady tilt needs a steady torque, and a
reaction wheel only makes steady torque by accelerating forever:

    a21 * theta_bias = k * omega_dot      ->      theta_bias = k*omega_dot/a21

So omega_dot - not survival time - is the number to drive to zero. A run that
lasts longer but still ramps at the same rate has not improved.

Only UNSATURATED samples are fitted. Once the command rails, omega is just
slewing toward the rail at (u-omega)/T - about 554 rad/s^2 initially - and the
slope measures the actuator, not the balance-point error. A run that engaged
already saturated cannot measure the bias at all, however clean its R^2 looks.
"""

import glob
import sys

# Measured plant, 2026-08-23. See cubli_LQR_controller/edge_balance_model.m.
A21 = 68.4      # 1/s^2, from the release-and-fall fits
K = 0.0059      # I2/J, from the modulated-fall fits
STATE_ACTIVE = 3
SAT_EFFORT = 93.0    # 317 rad/s maps to 93.4% effort - at or above this, railed
MIN_FIT_SAMPLES = 10

# Skip the first moments after engage: the operator's hand is still on the cube
# for a beat after the ENGAGED cue, and that contact torque is not the
# controller's doing.
SKIP_AFTER_ENGAGE_S = 0.5

# Fit only while the cube is genuinely being regulated. Once tilt runs past
# this it is on its way over, and the wheel is reacting to a fall rather than
# holding station - a different regime with a different slope.
FIT_TILT_LIMIT_DEG = 3.0
FIT_UNTIL_S = 8.0

# Below this the slope is mostly noise. As the bias approaches zero the ramp
# flattens and R^2 legitimately falls - so a low R^2 near zero omega_dot means
# "you have arrived", while a low R^2 with a large omega_dot means "re-run".
MIN_R2 = 0.40


def load(path):
    """Return [(t, theta_deg, omega, effort)] for ACTIVE samples, t from engage."""
    rows = []
    t0 = None
    for line in open(path, encoding="utf-8", errors="replace"):
        idx = line.find("BCSV,")
        if idx < 0:
            continue
        parts = line[idx + 5:].strip().split(",")
        if len(parts) < 7 or parts[0] == "t_s":
            continue
        try:
            t = float(parts[0])
            state = int(parts[1])
            theta = float(parts[2])
            theta_dot = float(parts[3])
            omega = float(parts[4])
            effort = float(parts[6])
            # Optional 8th column, added 2026-08-23: gyro-only reference angle.
            # Older logs do not have it.
            theta_gyro = float(parts[7]) if len(parts) > 7 else None
        except ValueError:
            continue
        if state != STATE_ACTIVE:
            continue
        if t0 is None:
            t0 = t
        rows.append((t - t0, theta * 57.2958, omega, effort, theta_dot,
                     None if theta_gyro is None else theta_gyro * 57.2958))
    return rows


def slope(points):
    """Least-squares slope and R^2 of y against x."""
    n = len(points)
    mx = sum(x for x, _ in points) / n
    my = sum(y for _, y in points) / n
    den = sum((x - mx) ** 2 for x, _ in points)
    if den == 0:
        return 0.0, 0.0
    m = sum((x - mx) * (y - my) for x, y in points) / den
    c = my - m * mx
    ss = sum((y - my) ** 2 for _, y in points)
    rs = sum((y - (m * x + c)) ** 2 for x, y in points)
    return m, (1 - rs / ss if ss else 0.0)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1

    # Expand wildcards here rather than relying on the shell. PowerShell does
    # not glob arguments to native commands, so "fit_ramp.py *.log" arrives as
    # the literal string and open() fails with EINVAL.
    paths = []
    for arg in sys.argv[1:]:
        matches = sorted(glob.glob(arg)) if any(c in arg for c in "*?[") else [arg]
        if not matches:
            print(f"{arg}: no files match")
        paths.extend(matches)
    if not paths:
        return 1

    for path in paths:
        rows = load(path)
        if not rows:
            print(f"{path}: no ACTIVE samples - did it engage?")
            continue
        # How violent was the hand-off? An initial RATE costs envelope just as
        # a tilt does: thd^2 = 2*a21*(1-cos th). With a 2.25 deg envelope the
        # release has to stay under ~0.3 rad/s or the cube is already outside
        # what the wheel can catch, however good the trim is.
        early = [abs(td) for t, _, _, _, td, _ in rows if t <= 1.0]
        release = max(early) if early else 0.0
        sat = sum(1 for _, _, _, e, _, _ in rows if e >= SAT_EFFORT)
        window = [(t, w) for t, th, w, e, _, _ in rows
                  if SKIP_AFTER_ENGAGE_S <= t <= FIT_UNTIL_S
                  and e < SAT_EFFORT
                  and abs(th) < FIT_TILT_LIMIT_DEG]
        if len(window) < MIN_FIT_SAMPLES:
            print(f"\n{path}")
            print(f"  held               {rows[-1][0]:.2f} s   "
                  f"({len(rows)} samples, {100*sat/len(rows):.0f}% saturated)")
            print(f"  UNUSABLE: only {len(window)} usable samples "
                  f"(need unsaturated, |tilt| < {FIT_TILT_LIMIT_DEG:.0f} deg, "
                  f"{SKIP_AFTER_ENGAGE_S}-{FIT_UNTIL_S:.0f} s).")
            print("  The command was railed, so omega was slewing to the rail, not")
            print("  tracking the controller. This run cannot measure the bias.")
            print("  Re-run and engage closer to balance - the linear range is ~1.1 deg.")
            continue
        wdot, r2 = slope(window)
        bias = K * wdot / A21
        held = rows[-1][0]
        tilts = [th for _, th, _, _, _, _ in rows]

        print(f"\n{path}")
        print(f"  held               {held:.2f} s   ({len(rows)} samples, {100*sat/len(rows):.0f}% saturated)")
        print(f"  tilt range         {min(tilts):+.2f} .. {max(tilts):+.2f} deg")
        verdict = "clean" if release < 0.30 else "TOO HARD - outside the envelope"
        print(f"  release rate       {release:.2f} rad/s ({release*57.3:.0f} deg/s)  {verdict}")
        print(f"  fitted on          {len(window)} samples, t = {window[0][0]:.2f} .. {window[-1][0]:.2f} s")
        print(f"  omega_dot          {wdot:+.1f} rad/s^2   (R^2 {r2:.3f})   <-- drive this to 0")
        print(f"  implied bias       {bias:+.5f} rad = {bias*57.2958:+.3f} deg")
        print(f"  suggested trim     {-bias:+.5f} rad   (add to BALANCE_TRIM_RAD, then re-run)")

        # Madgwick fusion vs dead-reckoned gyro. They start together at engage;
        # a steady divergence is the accelerometer pulling the fused estimate
        # off true, because during balancing it measures the cube's own
        # acceleration as well as gravity.
        drift = [(t, th - tg) for t, th, _, _, _, tg in rows
                 if tg is not None and t >= SKIP_AFTER_ENGAGE_S and abs(th) < FIT_TILT_LIMIT_DEG]
        if len(drift) >= MIN_FIT_SAMPLES:
            dslope, dr2 = slope(drift)
            total = drift[-1][1] - drift[0][1]
            print(f"  filter drift       {dslope:+.3f} deg/s (R^2 {dr2:.2f}), "
                  f"{total:+.2f} deg over the run")
            if abs(dslope) > 0.10:
                print("        The fused pitch is walking away from the gyro. That is")
                print("        MADGWICK_BETA giving the accelerometer too much authority")
                print(f"        - at this rate it eats the {2.25:.2f} deg envelope in "
                      f"{2.25/abs(dslope):.0f} s. Lower beta.")
            else:
                print("        Fusion and gyro agree - the filter is not what ends the runs.")
        if r2 < MIN_R2:
            print(f"  NOTE: R^2 {r2:.2f} is low - the slope is not well determined.")
            if abs(wdot) < 20:
                print("        With omega_dot this small that is expected: a flat ramp")
                print("        has little slope to fit. Take the median of 2-3 runs.")
            else:
                print("        With a ramp this large it means the run was messy.")
                print("        Re-run rather than trusting this trim.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
