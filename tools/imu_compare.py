#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = ["pyserial>=3.5", "numpy>=1.24", "matplotlib>=3.7"]
# ///
"""IMU comparison in motion: replays the phase 3 reference logs (data/reference/phase3, both IMUs
recorded together) through the attitude and vertical filters once per IMU, with fusion-replay, and
scores each the way tools/bench.py scores the filters. Writes docs/imu-comparison.md (between the
compare markers), docs/imu-comparison.json and plots in docs/img/.

    uv run tools/imu_compare.py              build fusion-replay if needed, run, update the docs
    uv run tools/imu_compare.py --no-docs    print the tables only

Each log is decoded with the calibration the board had when it was recorded (the JSON files kept
next to the logs), so recalibrating the board later does not change these results.
"""

import argparse
import datetime as dt
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
REF = ROOT / "data" / "reference" / "phase3"
DOC = ROOT / "docs" / "imu-comparison.md"
DOC_JSON = ROOT / "docs" / "imu-comparison.json"
IMG = ROOT / "docs" / "img"
BEGIN, END = "<!-- compare:begin -->", "<!-- compare:end -->"

ATT_LOGS = ["ref_still", "ref_axes", "ref_yaw90", "ref_freeform"]
LIFT_LOG, LIFT_TRUTH_M = "ref_lift", 0.9144  # floor to the countertop, 36 in
HOLD_MIN_S = 5.0  # rest periods at least this long are holds in ref_lift...
HOLD_TRIM_S = 1.0  # ...less this much at each end
HOLD_JOIN_S = 1.0  # rests split by a shorter nudge count as one

# The IMUs: which decoded CSVs hold each one's calibrated body-frame samples, and its calibration.
# Colors match docs/imu-noise.md.
IMUS = [
    {"key": "icm", "name": "ICM-20948", "imu": "imu", "mag": "mag", "cal": "icm20948.json", "color": "#257de0"},
    {"key": "lsm", "name": "LSM6DSOX + LIS3MDL", "imu": "imu2", "mag": "mag2", "cal": "lsm6dsox.json",
     "color": "#f47230"},
]
FILTERS = [
    {"key": "mahony", "name": "Mahony", "filter": "mahony", "args": []},
    {"key": "mekf", "name": "MEKF", "filter": "mekf", "args": []},
]
VKF = {"key": "vkf", "name": "Vertical KF (rest-aware)", "filter": "mekf", "args": []}


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


bench = load("bench", ROOT / "tools" / "bench.py")
BUILD = bench.BUILD / "phase3"


# ---------------------------------------------------------------------------------------------
# Preparing the inputs


def copy_from_zero(src, dst):
    """Copies a decoded CSV without rows timed before the log's zero (the first ICM-20948 sample):
    the other chips can start a moment earlier, and fusion-replay takes times from 0."""
    with open(src) as fi, open(dst, "w") as fo:
        fo.write(fi.readline())
        for line in fi:
            if not line.startswith("-"):
                fo.write(line)


def prepare(imu_tool, log):
    """Decodes the log once, then gives each IMU its own replay prefix: BUILD/LOG.KEY_imu_cal.csv,
    _mag_cal.csv and _baro.csv, the names fusion-replay reads. Returns {imu key: prefix}."""
    imu_tool.decode(REF / f"{log}.bin", quiet=True, cal_path=REF / "icm20948.json",
                    cal2_path=REF / "lsm6dsox.json", out_dir=BUILD)
    stems = {}
    for m in IMUS:
        stem = BUILD / f"{log}.{m['key']}"
        copy_from_zero(BUILD / f"{log}_{m['imu']}_cal.csv", f"{stem}_imu_cal.csv")
        copy_from_zero(BUILD / f"{log}_{m['mag']}_cal.csv", f"{stem}_mag_cal.csv")
        copy_from_zero(BUILD / f"{log}_baro.csv", f"{stem}_baro.csv")
        stems[m["key"]] = stem
    return stems


MAX_GAP_S = 0.05  # the filters bridge shorter gaps (Mekf/Mahony max_dt); longer ones lose rotation


def gap_stats(imu_csv, span_s):
    """Samples lost (% of the time) and the longest gap, against the IMU's own median period.
    span_s: (start, end) of the whole recording, so an IMU that starts late or stops early counts
    that time as a gap too."""
    t = bench.read_imu(None, imu_csv)[0] * 1e-6
    t = np.concatenate([[min(span_s[0], t[0])], t, [max(span_s[1], t[-1])]])
    dt = np.diff(t)
    period = np.median(dt)
    big = dt > 1.5 * period
    return {"lost_pct": float(100 * np.sum(dt[big] - period) / (t[-1] - t[0])), "longest_ms": float(1e3 * dt.max()),
            "dropout": bool(dt.max() > MAX_GAP_S)}


def log_gaps(stems):
    """gap_stats for each IMU over the span of the whole recording (both IMUs and the barometer)."""
    ends = []
    for m in IMUS:
        t = bench.read_imu(None, f"{stems[m['key']]}_imu_cal.csv")[0] * 1e-6
        ends += [t[0], t[-1]]
    tb = np.loadtxt(f"{stems['lsm']}_baro.csv", delimiter=",", skiprows=1, usecols=0) * 1e-6
    span = (min(ends + [tb[0]]), max(ends + [tb[-1]]))
    return {m["key"]: gap_stats(f"{stems[m['key']]}_imu_cal.csv", span) for m in IMUS}


def mag_norm(m):
    return json.loads((REF / m["cal"]).read_text())["mag"]["field_uT"]


def find_holds(imu_csv, min_s=HOLD_MIN_S, trim_s=HOLD_TRIM_S, join_s=HOLD_JOIN_S):
    """Hold windows (start s, end s): rest periods at least min_s long, trimmed at each end, with
    rests split by a nudge shorter than join_s counted as one."""
    t_us, accel, gyro = bench.read_imu(None, imu_csv)
    t = (t_us - t_us[0]) * 1e-6
    rest = bench.rest_mask(t, accel, gyro, (len(t) - 1) / t[-1])
    edges = np.flatnonzero(np.diff(np.concatenate([[0], rest.astype(int), [0]])))
    spans = []
    for s, e in zip(edges[::2], edges[1::2]):
        if spans and t[s] - spans[-1][1] < join_s:
            spans[-1][1] = t[e - 1]
        else:
            spans.append([t[s], t[e - 1]])
    holds = []
    for s, e in spans:
        a, b = s + trim_s, e - trim_s
        if b - a >= min_s - 2 * trim_s:
            holds.append((float(a), float(b)))
    return holds


# ---------------------------------------------------------------------------------------------
# Agreement between the two IMUs


def qmul(a, b):
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw], axis=-1)


def qconj(q):
    return q * np.array([1.0, -1.0, -1.0, -1.0])


def qmean(q):
    """Average of nearby unit quaternions (sign-aligned to the first)."""
    q = q * np.sign(np.sum(q * q[:1], axis=1, keepdims=True))
    m = q.mean(axis=0)
    return m / np.linalg.norm(m)


def yaw_deg(q):
    w, x, y, z = q.T
    return np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def quat_from_matrix(R):
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.copysign(np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = np.copysign(np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def body_offset(pairs, min_angle_deg=15.0):
    """The fixed rotation from B's body axes to A's, from gravity: pairs of (A's, B's) mean
    accelerometer readings at rest in several orientations (Kabsch). None unless two of the
    orientations are at least min_angle_deg apart (with gravity alone, one direction leaves the
    rotation about it unknown)."""
    if len(pairs) < 2:
        return None
    A = np.array([p[0] for p in pairs])
    B = np.array([p[1] for p in pairs])
    A = A / np.linalg.norm(A, axis=1, keepdims=True)
    B = B / np.linalg.norm(B, axis=1, keepdims=True)
    if np.degrees(np.arccos(np.clip(B @ B.T, -1.0, 1.0))).max() < min_angle_deg:
        return None
    U, _, Vt = np.linalg.svd(A.T @ B)
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(U @ Vt))])
    return quat_from_matrix(U @ D @ Vt)  # R with R b = a


def rest_pairs(csv_a, csv_b, min_s=1.0):
    """(A's, B's) mean accelerometer over each rest period of at least min_s (B's rest mask), with
    A's samples matched by time."""
    ta, acc_a, _ = bench.read_imu(None, csv_a)
    tb, acc_b, gyr_b = bench.read_imu(None, csv_b)
    t = (tb - tb[0]) * 1e-6
    rest = bench.rest_mask(t, acc_b, gyr_b, (len(t) - 1) / t[-1])
    edges = np.flatnonzero(np.diff(np.concatenate([[0], rest.astype(int), [0]])))
    out = []
    for s0, e0 in zip(edges[::2], edges[1::2]):
        if t[e0 - 1] - t[s0] < min_s:
            continue
        sel_a = (ta >= tb[s0]) & (ta <= tb[e0 - 1])
        if sel_a.sum() > 10:
            out.append((acc_a[sel_a].mean(axis=0), acc_b[s0:e0].mean(axis=0)))
    return out


def agreement(est_a, est_b, rest_b, d=None):
    """How far the two IMUs' attitudes differ, each sample of B against A's nearest sample within
    1 ms, split into at rest (B's rest mask) and moving. Two fixed offsets are removed first: the
    body offset d (B's body axes to A's: the chips are not exactly parallel on the breadboard, plus
    accelerometer calibration error), measured from gravity by body_offset(), and then the heading
    offset over seconds 1-4 (each magnetometer sets its own heading, and one without a usable
    magnetometer starts at 0). Without d, the body offset is taken from seconds 1-4 too, which
    can't tell part of it from heading. What is left is how the difference changes: tilt is the
    angle between the down axes, yaw the heading difference. No truth is needed, as a change is
    an error in at least one of them."""
    ta, tb = est_a["t"], est_b["t"]
    i = np.clip(np.searchsorted(ta, tb), 1, len(ta) - 1)
    i = np.where(np.abs(ta[i - 1] - tb) < np.abs(ta[i] - tb), i - 1, i)
    t = (tb - tb[0]) * 1e-6
    ok = (np.abs(ta[i] - tb) <= 1000) & est_a["init"][i] & est_b["init"] & (t > bench.SKIP_START_S)
    qa, qb = est_a["q"][i], est_b["q"]
    start = ok & (t > 1.0) & (t < 4.0)
    if not start.any():
        return {}

    def heading_removed(q):
        dpsi = np.radians(bench.circ_mean(yaw_deg(q[start]) - yaw_deg(qa[start])))
        return qmul(np.array([np.cos(-dpsi / 2), 0.0, 0.0, np.sin(-dpsi / 2)]), q), float(np.degrees(dpsi))

    if d is None:
        qb1, dpsi = heading_removed(qb)
        d = qmean(qmul(qconj(qa[start]), qb1[start]))
        qbc = qmul(qb1, qconj(d))
    else:
        qbc, dpsi = heading_removed(qmul(qb, qconj(d)))
    da, db = bench.down_in_body(qa), bench.down_in_body(qbc)
    tilt = np.degrees(np.arccos(np.clip(np.sum(da * db, axis=1), -1.0, 1.0)))
    yaw = np.abs(bench.wrap(yaw_deg(qa) - yaw_deg(qbc)))
    out = {"offset_deg": float(np.degrees(2 * np.arccos(min(1.0, abs(d[0]))))), "heading_offset_deg": dpsi,
           "_t": t, "_tilt": np.where(ok, tilt, np.nan), "_yaw": np.where(ok, yaw, np.nan)}
    for part, sel in (("rest", ok & rest_b), ("moving", ok & ~rest_b)):
        if sel.any():
            out[part] = {q: {"rms": float(np.sqrt(np.mean(e[sel] ** 2))), "max": float(e[sel].max())}
                         for q, e in (("tilt", tilt), ("yaw", yaw))}
    return out


# ---------------------------------------------------------------------------------------------
# Running


def run(replay, imu_tool):
    BUILD.mkdir(parents=True, exist_ok=True)
    att, agree, cost, ests, gaps = {}, {}, {}, {}, {}
    pairs = []
    for lg in ATT_LOGS:
        stems = prepare(imu_tool, lg)
        gaps[lg] = log_gaps(stems)
        pairs += rest_pairs(f"{stems['icm']}_imu_cal.csv", f"{stems['lsm']}_imu_cal.csv")
        for m in IMUS:
            for fv in FILTERS:
                path, ns = bench.run_variant(replay, fv, lg, mag_norm(m), stem=stems[m["key"]])
                est = bench.read_est(path)
                r = bench.score(lg, est, imu_csv=f"{stems[m['key']]}_imu_cal.csv")
                att.setdefault(m["key"], {}).setdefault(fv["key"], {})[lg] = r
                ests[(lg, m["key"], fv["key"])] = est
                if ns is not None:
                    cost.setdefault((m["key"], fv["key"]), []).append(ns)
    # The chips' fixed body offset, from gravity at rest across all the logs' orientations.
    d = body_offset(pairs)
    for lg in ATT_LOGS:
        for fv in FILTERS:
            agree.setdefault(fv["key"], {})[lg] = agreement(ests[(lg, "icm", fv["key"])], ests[(lg, "lsm", fv["key"])],
                                                            att["lsm"][fv["key"]][lg]["_rest"], d)
    agree["_body_offset"] = {"measured": d is not None, "poses": len(pairs)}

    alt, holds = {}, None
    if (REF / f"{LIFT_LOG}.bin").exists():
        stems = prepare(imu_tool, LIFT_LOG)
        gaps[LIFT_LOG] = log_gaps(stems)
        holds = find_holds(f"{stems['lsm']}_imu_cal.csv")
        for m in IMUS:
            t, h, vz, _ = bench.alt_series(replay, VKF, LIFT_LOG, mag_norm(m), stem=stems[m["key"]])
            alt[m["key"]] = bench.alt_score(LIFT_LOG, t, h, vz, holds=(holds, LIFT_TRUTH_M),
                                            baro_csv=f"{stems[m['key']]}_baro.csv")
        t, h, _, _ = bench.alt_series(replay, {"key": "baro_1s", "baro_avg_s": 1.0}, LIFT_LOG, 0,
                                      stem=stems["lsm"])
        alt["baro_1s"] = bench.alt_score(LIFT_LOG, t, h, None, holds=(holds, LIFT_TRUTH_M),
                                         baro_csv=f"{stems['lsm']}_baro.csv")
    return att, agree, alt, holds, {k: int(np.mean(v)) for k, v in cost.items()}, gaps


# ---------------------------------------------------------------------------------------------
# Output

f = bench.f


def rows():
    for m in IMUS:
        for fv in FILTERS:
            yield m, fv, f"{m['name']}, {fv['name']}"


def tables(att, agree, alt, holds, cost, gaps):
    moved = ATT_LOGS[1:]

    def mark(lg, key):
        """A dagger on results from a log where that IMU dropped out for longer than the filters bridge."""
        return " †" if gaps.get(lg, {}).get(key, {}).get("dropout") else ""

    L = ["**The recordings**: samples lost to bus errors (share of the time) and the longest gap. † marks "
         f"an IMU that dropped out for longer than the filters bridge ({MAX_GAP_S * 1e3:.0f} ms): rotation "
         "during the dropout is lost, so its results in that log measure the dropout, not the sensor\n",
         "| Log | " + " | ".join(m["name"] for m in IMUS) + " |", "| --- |" + " --- |" * len(IMUS)]
    for lg, g in gaps.items():
        L.append(f"| `{lg}` | " + " | ".join(f"{f(g[m['key']]['lost_pct'], 1)} %, {f(g[m['key']]['longest_ms'], 0)} ms"
                                           f"{mark(lg, m['key'])}" for m in IMUS) + " |")
    L += ["\n**At rest, untouched** (`ref_still`, last 20 s for noise)\n",
         "| IMU, filter | Roll noise | Pitch noise | Yaw noise | Yaw drift | Final gyro bias x, y, z |",
         "| --- | --- | --- | --- | --- | --- |"]
    for m, fv, name in rows():
        r = att[m["key"]][fv["key"]]["ref_still"]
        n, b = r["noise_deg"], r["bias_final_dps"]
        L.append(f"| {name} | {f(n['roll'], 3)}° | {f(n['pitch'], 3)}° | {f(n['yaw'], 3)}° | "
                 f"{f(r['yaw_drift_deg_per_min'], 2, True)}°/min | {f(b[0], 3)}, {f(b[1], 3)}, {f(b[2], 3)}°/s |")

    L += ["\n**Tilt after motion**: angle between the filter's down axis and gravity from that IMU's own "
          "accelerometer, at rest after the board has moved (RMS / 95th percentile / max)\n",
          "| IMU, filter | " + " | ".join(f"`{lg}`" for lg in moved) + " |", "| --- |" + " --- |" * len(moved)]
    for m, fv, name in rows():
        cells = []
        for lg in moved:
            e = att[m["key"]][fv["key"]][lg].get("tilt_after_motion_deg")
            cells.append((f"{f(e['rms'])} / {f(e['p95'])} / {f(e['max'])}°" if e else "–") + mark(lg, m["key"]))
        L.append(f"| {name} | " + " | ".join(cells) + " |")

    L += ["\n**Back to the start**: attitude in the last 3 s minus seconds 1–4 (roll / pitch / yaw); the "
          "board goes back on the same tape marks, so yaw should return to about 0\n",
          "| IMU, filter | " + " | ".join(f"`{lg}`" for lg in moved) + " |", "| --- |" + " --- |" * len(moved)]
    for m, fv, name in rows():
        cells = []
        for lg in moved:
            c = att[m["key"]][fv["key"]][lg]["closure_deg"]
            cells.append(f"{f(c['roll'], 2, True)} / {f(c['pitch'], 2, True)} / **{f(c['yaw'], 2, True)}**°"
                         + mark(lg, m["key"]))
        L.append(f"| {name} | " + " | ".join(cells) + " |")

    L += ["\n**Turn and bias**\n",
          "| IMU, filter | `ref_yaw90` turn (by hand, ~90°) | Peak z gyro bias, `ref_freeform` | Mac time per update |",
          "| --- | --- | --- | --- |"]
    for m, fv, name in rows():
        rk = att[m["key"]][fv["key"]]
        c = cost.get((m["key"], fv["key"]))
        L.append(f"| {name} | {f(rk['ref_yaw90'].get('turn_deg'), 1, True)}°{mark('ref_yaw90', m['key'])} | "
                 f"{f(rk['ref_freeform']['bias_peak_dps'][2], 3)}°/s{mark('ref_freeform', m['key'])} | {f'{c} ns' if c else '–'} |")

    L += ["\n**The two IMUs against each other**, same filter on each. Two fixed offsets are measured over "
          "seconds 1–4 and removed: heading (each magnetometer sets its own) and the body offset (the chips "
          "aren't exactly parallel, plus accelerometer calibration error). The rest is how far their tilts "
          "and yaws drift apart, at rest and moving (RMS / max); with no external truth, that is an error "
          "in at least one of them\n",
          "| Filter | Log | Body offset | Heading offset | Tilt at rest | Tilt moving | Yaw at rest | Yaw moving |",
          "| --- | --- | --- | --- | --- | --- | --- | --- |"]
    bo = agree["_body_offset"]
    L.insert(len(L) - 2, (f"Body offset from gravity at rest in {bo['poses']} poses across the logs."
                          if bo["measured"] else "Body offset from seconds 1–4 (the logs' rest poses don't "
                          "span two directions), so part of it may be booked as heading.") + "\n")
    for fv in FILTERS:
        for lg in ATT_LOGS:
            a = agree[fv["key"]][lg]
            if not a:
                continue
            cells = []
            for q in ("tilt", "yaw"):
                for part in ("rest", "moving"):
                    e = a.get(part, {}).get(q)
                    cells.append(f"{f(e['rms'])} / {f(e['max'])}°" if e else "–")
            dag = " †" if any(mark(lg, m["key"]) for m in IMUS) else ""
            L.append(f"| {fv['name']} | `{lg}`{dag} | {f(a['offset_deg'])}° | {f(a['heading_offset_deg'], 1, True)}° | "
                     + " | ".join(cells) + " |")

    if alt:
        L += [f"\n**Height** (`{LIFT_LOG}`, floor to a {LIFT_TRUTH_M:.3f} m countertop; {len(holds)} holds found "
              "from rest): the vertical filter on the MEKF, fed by each IMU and the same barometer\n",
              "| Estimate | Mean step | Steps | RMS error | Hold noise | Lag |", "| --- | --- | --- | --- | --- | --- |"]
        for key, name in [("baro_1s", "Barometer, 1 s average")] + [(m["key"], f"{m['name']}, vertical KF")
                                                                      for m in IMUS]:
            a = alt[key]
            dag = mark(LIFT_LOG, key) if key in ("icm", "lsm") else ""
            steps = " / ".join(f"{x:.2f}" for x in a["steps_m"])
            lag = f"{f(a['lag_ms'], 0, True)} ms" if a.get("lag_ms") is not None else "–"
            L.append(f"| {name}{dag} | {f(a['step_mean_m'], 3)} m | {steps} m | {f(a['step_rms_err_m'], 3)} m | "
                     f"{f(a['hold_std_m'], 3)} m | {lag} |")
    return "\n".join(L)


def plots(att, agree, alt, holds, gaps):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    IMG.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#c9c9c9", "axes.labelcolor": "#191919",
                         "xtick.color": "#666666", "ytick.color": "#666666", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.grid": True, "grid.color": "#ececec",
                         "grid.linewidth": 0.8, "legend.frameon": False})
    out = []

    # Yaw through the free motion from each IMU (MEKF), and the difference between the two
    # below it: two quantities, two panels, one axis each.
    fig, (ax, ax2) = plt.subplots(2, 1, figsize=(8, 5.2), sharex=True, gridspec_kw={"height_ratios": [2, 1]})
    for m in IMUS:
        r = att[m["key"]]["mekf"]["ref_freeform"]
        y = np.degrees(np.unwrap(np.radians(r["_yaw_rel"])))
        ax.plot(r["_t"], np.where(r["_init"] & (r["_t"] > bench.SKIP_START_S), y, np.nan), color=m["color"],
                lw=1.6, label=m["name"])
    ax.set_ylabel("yaw from start (°)")
    ax.legend(loc="upper right")
    ax.set_title("ref_freeform: MEKF yaw from each IMU through hand motion", loc="left", fontsize=11,
                 color="#191919")
    a = agree["mekf"]["ref_freeform"]
    ax2.plot(a["_t"], a["_yaw"], color="#666666", lw=1.2)
    ax2.set_ylabel("yaw difference\nbetween the two (°)")
    ax2.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(IMG / "compare_freeform.png", dpi=150)
    plt.close(fig)
    out.append("compare_freeform.png")

    if alt:
        fig, ax = plt.subplots(figsize=(8, 4.0))
        h0 = holds[0]
        # An IMU that dropped out is left off: its steps measure the dropouts (see the tables).
        for key, name, color in [("baro_1s", "Barometer, 1 s average", "#c9c9c9")] + \
                [(m["key"], f"{m['name']}, vertical KF", m["color"]) for m in IMUS
                 if not gaps[LIFT_LOG][m["key"]]["dropout"]]:
            r = alt[key]
            base = r["_h"][(r["_t"] >= h0[0]) & (r["_t"] <= h0[1])].mean()
            ax.plot(r["_t"], r["_h"] - base, color=color, lw=1.6 if key != "baro_1s" else 1.0, label=name)
        for y in (0.0, LIFT_TRUTH_M):
            ax.axhline(y, color="#666666", lw=0.8, ls="--")
        ax.set_xlabel("time (s)")
        ax.set_ylabel("height from the first hold (m)")
        ax.set_title(f"{LIFT_LOG}: floor to a {LIFT_TRUTH_M:.3f} m countertop", loc="left", fontsize=11,
                     color="#191919")
        ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.2), ncol=3, fontsize=9)
        fig.tight_layout()
        fig.savefig(IMG / "compare_lift.png", dpi=150)
        plt.close(fig)
        out.append("compare_lift.png")
    return out


def strip(d):
    if isinstance(d, dict):
        return {k: strip(v) for k, v in d.items() if not str(k).startswith("_")}
    return d


def main():
    global REF
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-docs", action="store_true", help="print the tables; don't touch docs/")
    ap.add_argument("--replay", help="use this fusion-replay instead of building one")
    ap.add_argument("--fusion-src", help="build fusion-replay from this imu-fusion checkout instead of the "
                    "submodule (to try library changes before they are committed)")
    ap.add_argument("--ref", help=f"read the logs and calibrations from this folder instead of {REF.relative_to(ROOT)}")
    args = ap.parse_args()
    if args.fusion_src:
        bench.FUSION_SRC = Path(args.fusion_src).expanduser().resolve()
    if args.ref:
        REF = Path(args.ref).resolve()
    missing = [lg for lg in ATT_LOGS if not (REF / f"{lg}.bin").exists()] + \
              [c for c in ("icm20948.json", "lsm6dsox.json") if not (REF / c).exists()]
    if missing:
        sys.exit(f"{REF}: missing {', '.join(missing)}")

    replay = Path(args.replay) if args.replay else bench.build_replay()
    att, agree, alt, holds, cost, gaps = run(replay, bench.load_imu_tool())
    md = tables(att, agree, alt, holds, cost, gaps)
    print(md)
    if args.no_docs:
        return
    imgs = plots(att, agree, alt, holds, gaps)
    stamp = (f"_Generated by `uv run tools/imu_compare.py` on {dt.date.today().isoformat()} with imu-fusion "
             f"`{bench.fusion_version()}`. Do not edit between the markers._\n\n")
    text = DOC.read_text()
    if BEGIN not in text or END not in text:
        sys.exit(f"{DOC}: compare markers missing")
    block = f"{BEGIN}\n{stamp}{md}\n\n" + "\n\n".join(f"![{i}](img/{i})" for i in imgs) + f"\n{END}"
    DOC.write_text(text[: text.index(BEGIN)] + block + text[text.index(END) + len(END):])
    DOC_JSON.write_text(json.dumps({
        "generated": dt.date.today().isoformat(), "imu_fusion": bench.fusion_version(),
        "holds": holds, "gaps": gaps, "host_ns_per_update": {f"{a}_{b}": v for (a, b), v in cost.items()},
        "attitude": strip(att), "agreement": strip(agree), "altitude": strip(alt)}, indent=2) + "\n")
    print(f"\nupdated {DOC.relative_to(ROOT)}, {DOC_JSON.relative_to(ROOT)} and docs/img/")


if __name__ == "__main__":
    main()
