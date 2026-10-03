"""Validate two-axis corner tilt sensing from a corner-rock capture.

    python tools/fit_corner_rock.py <log> [more logs ...]

Feed it a capture of CUBLI_MODE_CORNER_ROCK (see main/imu/corner_rock_test.h):
the cube rocked by hand on its balance corner, in several directions.

The corner controller's state is [theta1, theta2, rate1, rate2, ...]: tilt
angles from the fused quaternion, tilt rates from the gyro, both resolved on
the model's tilt axes by main/imu/corner_tilt.c. For the LQR's damping terms
to mean anything, each rate must BE the derivative of its angle. This fits

    d(theta1)/dt ~ a*rate1 + b*rate2
    d(theta2)/dt ~ c*rate1 + d*rate2

and wants the 2x2 matrix [[a b],[c d]] to be the identity: slope ~1 on the
diagonal (right channel, right scale, right SIGN) and ~0 off it (the two axes
not bleeding into each other). A sign error, a swapped axis or a frame bug all
show up here as a matrix that is not the identity.

Judged by SLOPE, never by correlation alone: correlation is scale-blind, and
that is exactly how the edge build ended up damping on a gyro axis carrying
14% of the real rate (see fit_rock_test.py).

What this does NOT check: the wheel axes (CORNER_WHEEL_AXIS_* in
corner_tilt.h). Angles and rates agree in any frame, so this passes whether
or not those are right. They need their own test before the loop is closed.
"""

import glob
import math
import sys

SMOOTH_HALF = 2          # +/-2 samples at 50 Hz: ~100 ms box filter
MIN_RATE_RMS = 0.05      # rad/s of motion per tilt axis below which a fit is noise
MAX_TILT_DEG = 15.0      # rows beyond this are dropped: well outside balancing
FIELDS = ("t", "theta1", "theta2", "rate1", "rate2", "tilt",
          "gx", "gy", "gz", "upx", "upy", "upz")


def parse(paths):
    rows = []
    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                idx = line.find("KCSV,")
                if idx < 0:
                    continue
                parts = line[idx:].strip().split(",")
                if len(parts) != len(FIELDS) + 1 or parts[1] == "t_s":
                    continue
                try:
                    rows.append(dict(zip(FIELDS, (float(v) for v in parts[1:]))))
                except ValueError:
                    continue
    rows.sort(key=lambda r: r["t"])
    return rows


def smooth(values, half):
    out = []
    n = len(values)
    for i in range(n):
        lo = max(0, i - half)
        hi = min(n, i + half + 1)
        out.append(sum(values[lo:hi]) / (hi - lo))
    return out


def derivative(t, values):
    n = len(values)
    out = [0.0] * n
    for i in range(1, n - 1):
        dt = t[i + 1] - t[i - 1]
        out[i] = (values[i + 1] - values[i - 1]) / dt if dt > 0 else 0.0
    return out


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else 0.0


def slope_and_corr(x, y):
    sxx = sum(a * a for a in x)
    syy = sum(b * b for b in y)
    sxy = sum(a * b for a, b in zip(x, y))
    slope = sxy / sxx if sxx > 0 else 0.0
    corr = sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0
    return slope, corr


def fit2(x1, x2, y):
    """y ~ a*x1 + b*x2 by 2x2 normal equations, plus R^2."""
    s11 = sum(a * a for a in x1)
    s22 = sum(b * b for b in x2)
    s12 = sum(a * b for a, b in zip(x1, x2))
    r1 = sum(a * c for a, c in zip(x1, y))
    r2 = sum(b * c for b, c in zip(x2, y))
    det = s11 * s22 - s12 * s12
    if abs(det) < 1e-12:
        return None, 0.0
    a = (r1 * s22 - r2 * s12) / det
    b = (s11 * r2 - s12 * r1) / det
    ss_tot = sum(v * v for v in y)
    ss_res = sum((c - a * p - b * q) ** 2 for p, q, c in zip(x1, x2, y))
    return (a, b), (1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0)


def main():
    paths = []
    for arg in sys.argv[1:]:
        paths.extend(glob.glob(arg))
    if not paths:
        print(__doc__)
        return 1

    rows = parse(paths)
    if not rows:
        captures = 0
        for path in paths:
            with open(path, encoding="utf-8", errors="replace") as handle:
                captures += sum("CAPTURE " in line for line in handle)
        if captures:
            print(f"no tilt data: the log has {captures} CAPTURE status lines, so "
                  "the corner reference was never captured and streaming never "
                  "started. Hold the cube balanced on its corner and still "
                  "until 'Reference up = ...' is printed, THEN rock it.")
        else:
            print("no KCSV lines found - was the firmware in CUBLI_MODE_CORNER_ROCK?")
        return 1
    rows = [r for r in rows if math.degrees(r["tilt"]) <= MAX_TILT_DEG]
    if len(rows) < 200:
        print(f"only {len(rows)} usable KCSV samples - capture 30-60 s of "
              "rocking on the corner first.")
        return 1

    t = [r["t"] for r in rows]
    th = [smooth([r[k] for r in rows], SMOOTH_HALF) for k in ("theta1", "theta2")]
    rt = [smooth([r[k] for r in rows], SMOOTH_HALF) for k in ("rate1", "rate2")]
    dth = [derivative(t, v) for v in th]

    valid = slice(1, len(rows) - 1)
    rt = [v[valid] for v in rt]
    dth = [v[valid] for v in dth]

    # Yaw: the gyro's component along up. Harmless to the fit, but reported
    # so a capture that was mostly twisting rather than rocking is obvious.
    yaw = []
    for r in rows[valid]:
        n = math.sqrt(r["upx"] ** 2 + r["upy"] ** 2 + r["upz"] ** 2) or 1.0
        yaw.append((r["gx"] * r["upx"] + r["gy"] * r["upy"] + r["gz"] * r["upz"]) / n)

    print(f"{len(rows)} samples, {t[-1] - t[0]:.1f} s, from {len(paths)} file(s)")
    print(f"tilt: max {max(math.degrees(r['tilt']) for r in rows):.1f} deg   "
          f"motion rms: rate1 {rms(rt[0]):.3f}  rate2 {rms(rt[1]):.3f}  "
          f"yaw {rms(yaw):.3f} rad/s")

    short = [i + 1 for i in range(2) if rms(rt[i]) < MIN_RATE_RMS]
    if short:
        print(f"\nnot enough motion on tilt axis {short} (< {MIN_RATE_RMS} rad/s rms). "
              "Rock in SEVERAL directions - along one line, then across it, "
              "then small circles - and capture again.")
        return 1

    print("\nper-channel slopes   (want diagonal ~ +1, off-diagonal ~ 0)")
    print("                 vs rate1           vs rate2")
    for i in range(2):
        cells = []
        for j in range(2):
            s, c = slope_and_corr(rt[j], dth[i])
            cells.append(f"{s:+7.3f} (r {c:+.2f})")
        print(f"  d(theta{i + 1})/dt  " + "   ".join(cells))

    M = []
    r2s = []
    for i in range(2):
        coef, r2 = fit2(rt[0], rt[1], dth[i])
        if coef is None:
            print("\njoint fit singular - the two rates moved together the whole "
                  "time. Rock along a DIFFERENT line and capture again.")
            return 1
        M.append(coef)
        r2s.append(r2)

    print("\njoint fit  [d(theta1)/dt; d(theta2)/dt] = M * [rate1; rate2]")
    print(f"  M = [[{M[0][0]:+.3f} {M[0][1]:+.3f}]    R^2 {r2s[0]:.3f}")
    print(f"       [{M[1][0]:+.3f} {M[1][1]:+.3f}]]   R^2 {r2s[1]:.3f}")

    problems = []
    for i in range(2):
        if not 0.90 <= M[i][i] <= 1.10:
            if M[i][i] < -0.5:
                problems.append(f"axis {i + 1} slope {M[i][i]:+.2f}: SIGN IS FLIPPED "
                                "between angle and rate")
            else:
                problems.append(f"axis {i + 1} slope {M[i][i]:+.2f}: rate is the wrong "
                                "scale or the wrong channel")
        if abs(M[i][1 - i]) > 0.10:
            problems.append(f"axis {i + 1} picks up {M[i][1 - i]:+.2f} of the other "
                            "axis: the tilt frame is skewed")
        if r2s[i] < 0.80:
            problems.append(f"axis {i + 1} R^2 {r2s[i]:.2f}: the rate does not explain "
                            "the angle - recapture with slower, cleaner rocking")

    if problems:
        print("\nFAIL:")
        for p in problems:
            print("  - " + p)
        return 1

    print("\nPASS: tilt rates are the derivatives of the tilt angles on both axes.")
    print("Tilt sensing is ready for the controller. Still to verify separately:")
    print("the wheel axes (CORNER_WHEEL_AXIS_* in main/imu/corner_tilt.h).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
