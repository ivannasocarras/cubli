"""Wheel spin axes in the IMU frame, from a wheel-axis capture.

    python tools/fit_wheel_axis.py <log>

Re-derives, from the raw ECSV samples in the log, what CUBLI_MODE_WHEEL_AXIS
(main/motor/wheel_axis_test.c) concluded - independently of the decisions the
firmware made live, so a bad call during the run shows up here.

The method: put the cube where it can rotate freely about exactly one axis -
normally flat on a turntable, free to spin about the vertical - and kick one
wheel. Only a wheel whose spin axis lies along that free axis can turn the
cube, so a response identifies the axis, and the direction of turn the sign:

    e = -cmd * sign(body rate change)     (the body turns opposite the wheel)

For each wheel, every response must agree on axis and sign, and there must be
responses from BOTH command signs - a single one could be a nudge. Windows and
thresholds mirror main/motor/wheel_axis_edge.h; the response window depends on
the stance recorded in each kick (flat = long, edge = short, because there
gravity takes over after ~160 ms).
"""

import collections
import math
import sys

FIT_FROM, FIT_TO = -0.25, 0.0
RESP = {0: (0.06, 0.40), 1: (0.06, 0.16)}     # stance 0 = flat, 1 = edge
STANCE_NAME = {0: "flat", 1: "edge"}
MIN_KICK = 0.05
MIN_ALONG = 0.70
WHEEL = "XYZ"
AXIS = "xyz"


def parse(path):
    kicks = collections.OrderedDict()
    with open(path, encoding="utf-8", errors="replace") as handle:
        for line in handle:
            idx = line.find("ECSV,")
            if idx < 0:
                continue
            p = line[idx:].strip().split(",")
            if len(p) != 11:
                continue
            try:
                k, w, cmd, d, st = (int(p[i]) for i in range(1, 6))
                t, gx, gy, gz, om = (float(v) for v in p[6:])
            except ValueError:
                continue
            e = kicks.setdefault(k, {"wheel": w, "cmd": cmd, "dir": d,
                                     "stance": st, "s": []})
            e["s"].append((t, (gx, gy, gz), om))
    return kicks


def analyse(samples, resp_from, resp_to):
    dw = []
    for a in range(3):
        pre = [(t, g[a]) for t, g, _ in samples if FIT_FROM <= t < FIT_TO]
        n = len(pre)
        st = sum(t for t, _ in pre)
        sg = sum(v for _, v in pre)
        stt = sum(t * t for t, _ in pre)
        stg = sum(t * v for t, v in pre)
        den = n * stt - st * st
        slope = (n * stg - st * sg) / den if abs(den) > 1e-9 else 0.0
        icpt = (sg - slope * st) / n if n else 0.0
        resp = [g[a] - (icpt + slope * t) for t, g, _ in samples
                if resp_from <= t <= resp_to]
        dw.append(sum(resp) / len(resp) if resp else 0.0)
    oms = [om for t, _, om in samples if resp_from <= t <= resp_to]
    return dw, (sum(oms) / len(oms) if oms else 0.0)


def main():
    if len(sys.argv) != 2:
        print(__doc__)
        return 1
    kicks = parse(sys.argv[1])
    if not kicks:
        print("no ECSV kick data - was the firmware in CUBLI_MODE_WHEEL_AXIS, and did "
              "any kick fire?")
        return 1

    moved = collections.defaultdict(list)     # wheel -> [(dir, e_sign, cmd, kick)]
    enc_bad = set()
    print(f"{len(kicks)} kicks")
    for k, e in kicks.items():
        lo, hi = RESP.get(e["stance"], RESP[0])
        dw, om = analyse(e["s"], lo, hi)
        mag = math.sqrt(sum(v * v for v in dw))
        along = dw[e["dir"]]
        tipped = abs(along) >= MIN_KICK and abs(along) >= MIN_ALONG * mag
        line = (f"  kick {k:2d}: wheel {WHEEL[e['wheel']]} {'+' if e['cmd'] > 0 else '-'}, "
                f"free axis IMU {AXIS[e['dir']]} ({STANCE_NAME.get(e['stance'], '?')}): "
                f"{along:+.3f} rad/s, wheel {om:+.0f} rad/s -> ")
        if tipped:
            es = -e["cmd"] if along > 0 else e["cmd"]
            moved[e["wheel"]].append((e["dir"], es, e["cmd"], k))
            line += f"MOVED  => {'+' if es > 0 else '-'}IMU {AXIS[e['dir']]}"
        else:
            line += "no movement"
        if not ((e["cmd"] > 0 and om > 5) or (e["cmd"] < 0 and om < -5)):
            enc_bad.add(e["wheel"])
            line += "   ! encoder sign"
        print(line)

    ok = True
    result = {}
    print()
    for w in range(3):
        if not moved[w]:
            print(f"wheel {WHEEL[w]}: never turned the cube - not found")
            ok = False
            continue
        groups = collections.Counter((d, s) for d, s, _, _ in moved[w])
        (d, s), n = groups.most_common(1)[0]
        cmds = {c for dd, ss, c, _ in moved[w] if (dd, ss) == (d, s)}
        print(f"wheel {WHEEL[w]}: {'+' if s > 0 else '-'}IMU {AXIS[d]}  "
              f"({n} agreeing response(s), command signs {sorted(cmds)})")
        for (dd, ss), nn in groups.items():
            if (dd, ss) != (d, s):
                print(f"   ! {nn} response(s) instead said {'+' if ss > 0 else '-'}IMU "
                      f"{AXIS[dd]} - probably the cube being nudged; re-run if it persists")
        if cmds != {1, -1}:
            print("   ! not confirmed from both kick directions")
            ok = False
        if w in enc_bad:
            print("   ! encoder does not read positive for a positive command")
            ok = False
        result[w] = (d, s)

    if len({d for d, _ in result.values()}) != len(result):
        print("   ! two wheels map to the same IMU axis")
        ok = False
    if ok and result.get(0, (None,))[0] != 1:
        print("\nNOTE: wheel X is not along IMU y, but the edge build balanced about IMU y "
              "with wheel X. Check the setup before trusting this.")
    if not ok or len(result) != 3:
        print("\nFAIL")
        return 1

    print("\nPASS. Paste into main/imu/corner_tilt.h:\n")
    for w in range(3):
        d, s = result[w]
        v = [0.0, 0.0, 0.0]
        v[d] = float(s)
        print(f"#define CORNER_WHEEL_AXIS_{WHEEL[w]}_IMU   "
              f"{{ {v[0]:+.1f}f, {v[1]:+.1f}f, {v[2]:+.1f}f }}")
    print("\nThe stored corner reference does not need recapturing for this: the")
    print("per-corner wheel signs are recomputed from it at boot.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
