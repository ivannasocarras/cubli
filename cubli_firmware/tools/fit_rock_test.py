"""Identify the balance-axis rate channel from a rock-test capture.

    python tools/fit_rock_test.py rock.log [more.log ...]

Feed it a capture of CUBLI_MODE_ROCK_TEST (see imu/rock_test.h): stand the
cube on its balance edge and rock it gently about that edge while
serial_capture.py records the RCSV stream.

For every gyro axis this fits the SLOPE against d(pitch)/dt, jointly and one
axis at a time, and prints the BALANCE_RATE macro to paste into
balance_task.c. The right axis has slope ~= +/-1. Do not be tempted by the
correlation column: correlation is scale-blind, and a few percent of
cross-axis leakage correlates as well as the real signal. That is exactly how
-gz got picked on 2026-08-23 (correlation -0.881) while carrying only ~14% of
the actual tilt rate - the mistake this tool exists to prevent.

Both the angles and the gyro get the same smoothing before the angle is
differentiated, so the comparison stays apples-to-apples at rocking
frequencies.
"""

import glob
import math
import sys

SMOOTH_HALF = 2          # +/-2 samples at 50 Hz: ~100 ms box filter
MIN_RATE_RMS = 0.10      # rad/s of pitch motion below which the fit is noise
EULER_NAMES = ("roll", "pitch", "yaw")
GYRO_NAMES = ("x", "y", "z")


def parse(paths):
    rows = []
    for path in paths:
        with open(path, encoding="utf-8", errors="replace") as handle:
            for line in handle:
                idx = line.find("RCSV,")
                if idx < 0:
                    continue
                parts = line[idx:].strip().split(",")
                if len(parts) != 8 or parts[1] == "t_s":
                    continue
                try:
                    rows.append([float(v) for v in parts[1:]])
                except ValueError:
                    continue
    rows.sort(key=lambda r: r[0])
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
    """Central difference; endpoints dropped by the caller via valid()."""
    n = len(values)
    out = [0.0] * n
    for i in range(1, n - 1):
        dt = t[i + 1] - t[i - 1]
        out[i] = (values[i + 1] - values[i - 1]) / dt if dt > 0 else 0.0
    return out


def rms(values):
    return math.sqrt(sum(v * v for v in values) / len(values)) if values else 0.0


def slope_and_corr(x, y):
    """Least-squares slope of y ~ s*x (through origin), plus correlation."""
    sxx = sum(a * a for a in x)
    syy = sum(b * b for b in y)
    sxy = sum(a * b for a, b in zip(x, y))
    slope = sxy / sxx if sxx > 0 else 0.0
    corr = sxy / math.sqrt(sxx * syy) if sxx > 0 and syy > 0 else 0.0
    return slope, corr


def joint_fit(gx, gy, gz, target):
    """Solve target ~ a*gx + b*gy + c*gz by normal equations (3x3)."""
    cols = (gx, gy, gz)
    a = [[sum(p * q for p, q in zip(cols[i], cols[j])) for j in range(3)]
         for i in range(3)]
    b = [sum(p * q for p, q in zip(cols[i], target)) for i in range(3)]

    # Gaussian elimination with partial pivoting.
    m = [row[:] + [rhs] for row, rhs in zip(a, b)]
    for col in range(3):
        piv = max(range(col, 3), key=lambda r: abs(m[r][col]))
        if abs(m[piv][col]) < 1e-12:
            return None, 0.0
        m[col], m[piv] = m[piv], m[col]
        for row in range(3):
            if row == col:
                continue
            f = m[row][col] / m[col][col]
            for k in range(col, 4):
                m[row][k] -= f * m[col][k]
    coef = [m[i][3] / m[i][i] for i in range(3)]

    ss_tot = sum(v * v for v in target)
    resid = [t - (coef[0] * p + coef[1] * q + coef[2] * r)
             for t, p, q, r in zip(target, gx, gy, gz)]
    ss_res = sum(v * v for v in resid)
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 0 else 0.0
    return coef, r2


def macro_for(coef):
    """The BALANCE_RATE line the joint fit implies."""
    dominant = max(range(3), key=lambda i: abs(coef[i]))
    others = [abs(coef[i]) for i in range(3) if i != dominant]
    if abs(coef[dominant]) > 0.85 and max(others) < 0.20:
        sign = "-" if coef[dominant] < 0 else ""
        return (f"#define BALANCE_RATE(gyro)        ({sign}(gyro).{GYRO_NAMES[dominant]})",
                "single axis")
    terms = " + ".join(f"{coef[i]:+.3f}f*(gyro).{GYRO_NAMES[i]}" for i in range(3))
    return (f"#define BALANCE_RATE(gyro)        ({terms})",
            "mixed axes - check the IMU mounting before trusting this")


def main():
    paths = []
    for arg in sys.argv[1:]:
        paths.extend(glob.glob(arg))
    if not paths:
        print(__doc__)
        return 1

    rows = parse(paths)
    if len(rows) < 100:
        print(f"only {len(rows)} RCSV samples across {len(paths)} file(s) - "
              "capture ~30 s of rocking first.")
        return 1

    t = [r[0] for r in rows]
    eulers = [smooth([r[1 + i] for r in rows], SMOOTH_HALF) for i in range(3)]
    gyros = [smooth([r[4 + i] for r in rows], SMOOTH_HALF) for i in range(3)]
    rates = [derivative(t, e) for e in eulers]

    # Drop the endpoints the central difference could not fill.
    valid = slice(1, len(rows) - 1)
    gyros = [g[valid] for g in gyros]
    rates = [r[valid] for r in rates]

    print(f"{len(rows)} samples, {t[-1] - t[0]:.1f} s, from {len(paths)} file(s)")
    travel = {name: rms(r) for name, r in zip(EULER_NAMES, rates)}
    print("motion (rms rad/s): " +
          "  ".join(f"{k}={v:.3f}" for k, v in travel.items()))

    if travel["pitch"] < MIN_RATE_RMS:
        print(f"\npitch rate rms {travel['pitch']:.3f} < {MIN_RATE_RMS} rad/s: "
              "not enough motion to fit. Rock harder / longer, about the "
              "balance edge.")
        return 1
    if max(travel, key=travel.get) != "pitch":
        print("\nWARNING: pitch is not the dominant motion - was the cube "
              "rocked about the BALANCE edge? Fitting anyway.")

    for name, target in zip(EULER_NAMES, rates):
        marker = "  <-- balance axis" if name == "pitch" else ""
        print(f"\nd({name})/dt vs each gyro axis{marker}")
        print("  axis   slope    corr     (want |slope| ~ 1; ignore corr alone)")
        for gname, g in zip(GYRO_NAMES, gyros):
            s, c = slope_and_corr(g, target)
            print(f"   g{gname}   {s:+7.3f}  {c:+6.3f}")

    coef, r2 = joint_fit(gyros[0], gyros[1], gyros[2], rates[1])
    if coef is None:
        print("\njoint fit is singular - the gyro axes barely moved.")
        return 1

    print(f"\njoint fit: d(pitch)/dt = "
          f"{coef[0]:+.3f}*gx {coef[1]:+.3f}*gy {coef[2]:+.3f}*gz   (R^2 {r2:.3f})")
    macro, note = macro_for(coef)
    print(f"\nrecommendation ({note}) - replace in main/controls/balance_task.c:")
    print(f"  {macro}")
    if r2 < 0.8:
        print(f"\nWARNING: R^2 {r2:.2f} is low - the gyro does not explain the "
              "fused pitch motion. Re-capture with slower, cleaner rocking "
              "before acting on this.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
