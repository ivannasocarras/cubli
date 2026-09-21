"""Score a brake-kick run: how hard can this cube jump, against what stand-up needs.

    python tools/fit_brake_kick.py kick.log [more.log ...]

Reads the KCSV stream from CUBLI_MODE_BRAKE_KICK (see motor/brake_kick.h) and
reports, per run:

  * brake ramp: peak wheel deceleration and the time to dump 90% of the speed
    (must be well under the pendulum timescale ~120 ms to count as an impulse)
  * the kick: peak body rate after the brake, vs the k*delta_omega prediction
  * the swing: peak pitch excursion, vs the 45 deg needed to reach the edge

The verdict line states the multiple by which a single full-speed dump misses
(or makes) the ~6.3 rad/s swing-up requirement from the measured plant. That
multiple is the design input for what comes next: pump-up firmware if it is
close, wheel inertia or motor voltage if it is far.
"""

import glob
import math
import sys

K_I2_OVER_J = 0.0059     # measured 2026-08-23
A21 = 68.4               # 1/s^2, measured
SWING_FROM_FLAT_RAD = math.radians(45.0)
REQ_RATE = math.sqrt(2.0 * A21 * (1.0 - math.cos(SWING_FROM_FLAT_RAD)))  # ~6.3


def parse(path):
    rows = []
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            idx = line.find("KCSV,")
            if idx < 0:
                continue
            parts = line[idx:].strip().split(",")
            if len(parts) != 6 or parts[1] == "t_s":
                continue
            try:
                rows.append([float(parts[1]), int(parts[2]), float(parts[3]),
                             float(parts[4]), float(parts[5])])
            except ValueError:
                continue
    return rows


def score(path):
    rows = parse(path)
    brake = [r for r in rows if r[1] == 2]
    if len(brake) < 20:
        print(f"{path}: no brake phase captured ({len(brake)} samples) - "
              "did the run reach speed?")
        return

    t0, om0 = brake[0][0], brake[0][2]
    pitch0 = brake[0][4]

    # Brake ramp: time to dump 90% of the initial speed, and peak decel over
    # any 3-sample window (raw-ish; the firmware smooths omega only lightly).
    t90 = None
    peak_decel = 0.0
    for i, r in enumerate(brake):
        if t90 is None and abs(r[2]) < 0.1 * abs(om0):
            t90 = r[0] - t0
        if i >= 2:
            dt = r[0] - brake[i - 2][0]
            if dt > 0:
                d = (brake[i - 2][2] - r[2]) / dt
                peak_decel = max(peak_decel, abs(d))

    peak_rate = max(abs(r[3]) for r in brake)
    peak_swing = max(abs(r[4] - pitch0) for r in brake)
    predicted = K_I2_OVER_J * abs(om0)

    print(f"\n{path}")
    print(f"  dumped from {om0:+.0f} rad/s; 90% gone in "
          f"{'%.0f ms' % (t90 * 1000) if t90 else 'NEVER (brake too weak!)'}"
          f", peak decel {peak_decel:.0f} rad/s^2")
    print(f"  kick: peak body rate {peak_rate:.2f} rad/s "
          f"(prediction k*dw = {predicted:.2f}, "
          f"transfer {100 * peak_rate / predicted if predicted else 0:.0f}%)")
    print(f"  swing: peak pitch excursion {math.degrees(peak_swing):.1f} deg "
          f"of the {math.degrees(SWING_FROM_FLAT_RAD):.0f} needed")

    need = REQ_RATE / peak_rate if peak_rate > 0 else float("inf")
    print(f"  verdict: swing-up needs {REQ_RATE:.1f} rad/s -> a single dump is "
          f"{need:.1f}x short" if need > 1.05 else
          f"  verdict: swing-up needs {REQ_RATE:.1f} rad/s -> ACHIEVABLE in one dump")
    if 1.05 < need <= 2.0:
        print("  -> close: pump-up (a few timed rocks) is the likely path.")
    elif need > 2.0:
        print("  -> far: pumping must gain "
              f"{need**2:.0f}x the per-dump energy through bounce losses - "
              "plan on wheel inertia (rim mass) and/or motor voltage, "
              "with pump-up on top.")


def main():
    paths = []
    for arg in sys.argv[1:]:
        paths.extend(glob.glob(arg))
    if not paths:
        print(__doc__)
        return 1
    for path in paths:
        score(path)
    return 0


if __name__ == "__main__":
    sys.exit(main())
