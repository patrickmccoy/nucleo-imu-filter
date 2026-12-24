#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = ["pyserial>=3.5", "numpy>=1.24", "matplotlib>=3.7"]
# ///
"""Attitude filter benchmark: replays the reference logs in data/reference through each filter
variant with fusion-replay (built from third_party/imu-fusion for the Mac), scores the results and
writes them into docs/filter-results.md (between the bench markers), docs/filter-results.json and
the plots in docs/img/.

    uv run tools/bench.py                 build fusion-replay if needed, run, update the docs
    uv run tools/bench.py --no-docs       print the tables only

To add a filter, add a row to VARIANTS once fusion-replay accepts it with --filter.
"""

import argparse
import datetime as dt
import importlib.util
import json
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
REF = ROOT / "data" / "reference"
BUILD = ROOT / "build" / "bench"
DEFAULT_FUSION_SRC = ROOT / "third_party" / "imu-fusion"
FUSION_SRC = DEFAULT_FUSION_SRC  # --fusion-src replaces it
DOC = ROOT / "docs" / "filter-results.md"
DOC_JSON = ROOT / "docs" / "filter-results.json"
IMG = ROOT / "docs" / "img"
BEGIN, END = "<!-- bench:begin -->", "<!-- bench:end -->"

LOGS = ["ref_still", "ref_axes", "ref_yaw90", "ref_freeform"]

# Each variant is one fusion-replay run. color: categorical slots of the reference palette, light
# mode, in fixed order (1 blue, 2 orange, 3 aqua); slot 3 is kept for the MEKF.
VARIANTS = [
    {"key": "mahony", "name": "Mahony", "filter": "mahony", "args": [], "color": "#257de0"},
    {"key": "mahony_nomag", "name": "Mahony, no magnetometer", "filter": "mahony", "args": ["--no-mag"],
     "color": "#f47230"},
    {"key": "mekf", "name": "MEKF", "filter": "mekf", "args": [], "color": "#00b894"},
]

G = 9.80665
STILL_GYRO_DPS = 3.0   # board at rest: |gyro| below this over the whole window...
STILL_ACCEL = 0.2      # ...and | |a| - g | below this (m/s2)
STILL_WINDOW_S = 0.3
STILL_MIN_S = 0.5      # rest periods shorter than this are ignored
SKIP_START_S = 1.0     # filter start-up


# ---------------------------------------------------------------------------------------------
# Running


def load_imu_tool():
    spec = importlib.util.spec_from_file_location("imu_tool", ROOT / "tools" / "imu.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_replay():
    out = BUILD / ("fusion" if FUSION_SRC == DEFAULT_FUSION_SRC else "fusion-dev")
    if not (out / "build.ninja").exists():
        subprocess.run(["cmake", "-S", FUSION_SRC, "-B", out, "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release"],
                       check=True, stdout=subprocess.DEVNULL)
    subprocess.run(["cmake", "--build", out, "--target", "fusion-replay"], check=True, stdout=subprocess.DEVNULL)
    return out / "fusion-replay"


def run_variant(replay, v, log, mag_norm):
    out = BUILD / f"{log}_{v['key']}.csv"
    cmd = [str(replay), "--filter", v["filter"], "--mag-norm", f"{mag_norm:g}", *v["args"], "--out", str(out),
           str(BUILD / log)]
    r = subprocess.run(cmd, check=True, capture_output=True, text=True)
    m = re.search(r"host time per IMU update: (\d+) ns", r.stdout)
    return out, (int(m.group(1)) if m else None)


def fusion_version():
    try:
        return subprocess.run(["git", "-C", FUSION_SRC, "describe", "--always", "--dirty"], capture_output=True,
                              text=True, check=True).stdout.strip()
    except subprocess.CalledProcessError:
        return "unknown"


# ---------------------------------------------------------------------------------------------
# Scoring


def read_imu(log):
    a = np.loadtxt(BUILD / f"{log}_imu_cal.csv", delimiter=",", skiprows=1)
    return a[:, 0].astype(np.int64), a[:, 1:4], a[:, 4:7]


def read_est(path):
    e = np.loadtxt(path, delimiter=",", skiprows=1, usecols=range(11))
    status = np.loadtxt(path, delimiter=",", skiprows=1, usecols=11, dtype=str)
    return {"t": e[:, 0].astype(np.int64), "q": e[:, 1:5], "rpy": e[:, 5:8], "bias": e[:, 8:11],
            "init": status != "not initialized"}


def rolling(x, n, fn):
    """Centred rolling fn (np.mean / np.max) over n samples, along axis 0."""
    pad = n // 2
    xp = np.concatenate([np.repeat(x[:1], pad, axis=0), x, np.repeat(x[-1:], n - 1 - pad, axis=0)])
    w = np.lib.stride_tricks.sliding_window_view(xp, n, axis=0)
    return fn(w, axis=-1)


def rest_mask(t_s, accel, gyro, rate):
    n = max(3, int(STILL_WINDOW_S * rate))
    gmax = rolling(np.degrees(np.linalg.norm(gyro, axis=1)), n, np.max)
    amax = rolling(np.abs(np.linalg.norm(accel, axis=1) - G), n, np.max)
    still = (gmax < STILL_GYRO_DPS) & (amax < STILL_ACCEL)
    # Drop short rest periods.
    out = still.copy()
    edges = np.flatnonzero(np.diff(np.concatenate([[0], still.astype(int), [0]])))
    for s, e in zip(edges[::2], edges[1::2]):
        if t_s[e - 1] - t_s[s] < STILL_MIN_S:
            out[s:e] = False
    return out


def down_in_body(q):
    """Third row of R(q_nb): the NED down axis seen in the body frame."""
    w, x, y, z = q.T
    return np.column_stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def circ_mean(deg):
    r = np.radians(deg)
    return np.degrees(np.arctan2(np.sin(r).mean(), np.cos(r).mean()))


def score(log, est):
    t_us, accel, gyro = read_imu(log)
    if len(t_us) != len(est["t"]) or np.any(t_us != est["t"]):
        sys.exit(f"{log}: filter output does not line up with the IMU samples")
    t = (t_us - t_us[0]) * 1e-6
    rate = (len(t) - 1) / t[-1]
    rest = rest_mask(t, accel, gyro, rate) & (t > SKIP_START_S) & est["init"]
    moving = ~rest_mask(t, accel, gyro, rate) & (t > SKIP_START_S)
    first_motion = t[np.argmax(moving)] if moving.any() else np.inf

    # Tilt error: angle between the filter's down axis and the averaged accelerometer at rest.
    n = max(3, int(STILL_WINDOW_S * rate))
    a_mean = rolling(accel, n, np.mean)
    meas = -a_mean / np.linalg.norm(a_mean, axis=1, keepdims=True)
    tilt_err = np.degrees(np.arccos(np.clip(np.sum(down_in_body(est["q"]) * meas, axis=1), -1, 1)))

    rpy = est["rpy"]
    start = (t > 1.0) & (t < 4.0)
    end = t > t[-1] - 3.0
    res = {
        "duration_s": float(t[-1]),
        "rest_fraction": float(rest.mean()),
        "closure_deg": {
            "roll": float(rpy[end, 0].mean() - rpy[start, 0].mean()),
            "pitch": float(rpy[end, 1].mean() - rpy[start, 1].mean()),
            "yaw": float(wrap(circ_mean(rpy[end, 2]) - circ_mean(rpy[start, 2]))),
        },
        "bias_final_dps": [float(b) for b in est["bias"][-1]],
        "bias_peak_dps": [float(b) for b in np.abs(est["bias"][t > SKIP_START_S]).max(axis=0)],
        "_t": t, "_tilt_err": tilt_err, "_rest": rest,
        "_yaw_rel": wrap(rpy[:, 2] - circ_mean(rpy[start, 2])),
        "_init": est["init"],
    }
    after = rest & (t > first_motion)
    if after.any():
        e = tilt_err[after]
        res["tilt_after_motion_deg"] = {"rms": float(np.sqrt(np.mean(e * e))), "p95": float(np.percentile(e, 95)),
                                        "max": float(e.max())}
    if rest.any():
        e = tilt_err[rest]
        res["tilt_at_rest_deg"] = {"rms": float(np.sqrt(np.mean(e * e))), "max": float(e.max())}

    if log == "ref_still":
        last = t > t[-1] - 20.0
        yaw_u = np.degrees(np.unwrap(np.radians(rpy[:, 2])))
        sel = t > 2.0
        res["noise_deg"] = {k: float(rpy[last, i].std()) for i, k in enumerate(["roll", "pitch", "yaw"])}
        res["yaw_drift_deg_per_min"] = float(np.polyfit(t[sel], yaw_u[sel], 1)[0] * 60.0)
    if log == "ref_yaw90":
        # The turn: the rest period between the start and end holds that is furthest from the start.
        mid = rest & (t > 6.0) & (t < t[-1] - 6.0)
        if mid.any():
            yr = res["_yaw_rel"]
            idx = np.flatnonzero(mid)
            seg = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
            best = max(seg, key=lambda s: abs(np.median(yr[s])))
            res["turn_deg"] = float(np.median(yr[best]))
    return res


# ---------------------------------------------------------------------------------------------
# Output


def f(x, d=2, signed=False):
    if x is None:
        return "–"
    return f"{x:+.{d}f}" if signed else f"{x:.{d}f}"


def tables(results, cost):
    names = [v["name"] for v in VARIANTS]
    L = []
    L.append("**At rest, untouched** (`ref_still`, last 20 s for noise)\n")
    L.append("| Filter | Roll noise | Pitch noise | Yaw noise | Yaw drift | Final gyro bias x, y, z |")
    L.append("| --- | --- | --- | --- | --- | --- |")
    for v in VARIANTS:
        r = results[v["key"]]["ref_still"]
        n = r["noise_deg"]
        b = r["bias_final_dps"]
        L.append(f"| {v['name']} | {f(n['roll'], 3)}° | {f(n['pitch'], 3)}° | {f(n['yaw'], 3)}° | "
                 f"{f(r['yaw_drift_deg_per_min'], 2, True)}°/min | {f(b[0], 3)}, {f(b[1], 3)}, {f(b[2], 3)}°/s |")

    L.append("\n**Tilt after motion**: angle between the filter's down axis and gravity from the "
             "accelerometer, at rest after the board has moved (RMS / 95th percentile / max)\n")
    L.append("| Filter | " + " | ".join(f"`{lg}`" for lg in LOGS[1:]) + " |")
    L.append("| --- |" + " --- |" * len(LOGS[1:]))
    for v in VARIANTS:
        cells = []
        for lg in LOGS[1:]:
            e = results[v["key"]][lg].get("tilt_after_motion_deg")
            cells.append(f"{f(e['rms'])} / {f(e['p95'])} / {f(e['max'])}°" if e else "–")
        L.append(f"| {v['name']} | " + " | ".join(cells) + " |")

    L.append("\n**Back to the start**: attitude in the last 3 s minus seconds 1–4 (roll / pitch / yaw). "
             "The board was set back on the same tape marks, so yaw should return to about 0; in "
             "`ref_freeform` roll and pitch differ by the way it was set down (see the tilt table)\n")
    L.append("| Filter | " + " | ".join(f"`{lg}`" for lg in LOGS[1:]) + " |")
    L.append("| --- |" + " --- |" * len(LOGS[1:]))
    for v in VARIANTS:
        cells = []
        for lg in LOGS[1:]:
            c = results[v["key"]][lg]["closure_deg"]
            cells.append(f"{f(c['roll'], 2, True)} / {f(c['pitch'], 2, True)} / **{f(c['yaw'], 2, True)}**°")
        L.append(f"| {v['name']} | " + " | ".join(cells) + " |")

    L.append("\n**Turn and bias**\n")
    L.append("| Filter | `ref_yaw90` turn (by hand, ~90°) | Peak z gyro bias, `ref_yaw90` | "
             "Peak z gyro bias, `ref_freeform` | Mac time per update |")
    L.append("| --- | --- | --- | --- | --- |")
    for v in VARIANTS:
        rk = results[v["key"]]
        L.append(f"| {v['name']} | {f(rk['ref_yaw90'].get('turn_deg'), 1, True)}° | "
                 f"{f(rk['ref_yaw90']['bias_peak_dps'][2], 3)}°/s | {f(rk['ref_freeform']['bias_peak_dps'][2], 3)}°/s | "
                 f"{cost[v['key']]} ns |")
    return "\n".join(L)


def plots(results):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    IMG.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#c9c9c9", "axes.labelcolor": "#191919",
                         "xtick.color": "#666666", "ytick.color": "#666666", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.grid": True, "grid.color": "#ececec",
                         "grid.linewidth": 0.8, "legend.frameon": False})

    def yaw_line(r):
        """Yaw for plotting: unwrapped (continuous past 180), from the end of start-up as scored."""
        y = np.degrees(np.unwrap(np.radians(r["_yaw_rel"])))
        return np.where(r["_init"] & (r["_t"] > SKIP_START_S), y, np.nan)

    def finish(ax, fig, path, title, loc):
        ax.set_title(title, loc="left", fontsize=11, color="#191919")
        ax.legend(loc=loc)
        fig.tight_layout()
        fig.savefig(path, dpi=150)
        plt.close(fig)

    fig, ax = plt.subplots(figsize=(8, 3.6))
    for v in VARIANTS:
        r = results[v["key"]]["ref_yaw90"]
        ax.plot(r["_t"], yaw_line(r), color=v["color"], lw=1.6, label=v["name"])
    ax.set_xlabel("time (s)")
    ax.set_ylabel("yaw from start (°)")
    finish(ax, fig, IMG / "bench_yaw90.png", "ref_yaw90: a ~90° turn by hand and back", "center right")

    fig, ax = plt.subplots(figsize=(8, 3.6))
    for v in VARIANTS:
        r = results[v["key"]]["ref_freeform"]
        ax.plot(r["_t"], yaw_line(r), color=v["color"], lw=1.6, label=v["name"])
    ax.set_xlabel("time (s)")
    ax.set_ylabel("yaw from start (°)")
    finish(ax, fig, IMG / "bench_yaw_freeform.png", "ref_freeform: yaw through 45 s of hand motion", "lower right")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-docs", action="store_true", help="print the tables; don't touch docs/")
    ap.add_argument("--replay", help="use this fusion-replay instead of building one")
    ap.add_argument("--fusion-src", help="build fusion-replay from this imu-fusion checkout instead of the "
                    "submodule (to try library changes before they are committed)")
    args = ap.parse_args()
    if args.fusion_src:
        global FUSION_SRC
        FUSION_SRC = Path(args.fusion_src).expanduser().resolve()

    BUILD.mkdir(parents=True, exist_ok=True)
    replay = Path(args.replay) if args.replay else build_replay()
    imu = load_imu_tool()
    cal_path = REF / "calibration.json"
    mag_norm = json.loads(cal_path.read_text())["mag"]["field_uT"]
    for lg in LOGS:
        imu.decode(REF / f"{lg}.bin", quiet=True, cal_path=cal_path, out_dir=BUILD)

    results, cost = {}, {}
    for v in VARIANTS:
        results[v["key"]], times = {}, []
        for lg in LOGS:
            path, ns = run_variant(replay, v, lg, mag_norm)
            results[v["key"]][lg] = score(lg, read_est(path))
            if ns is not None:
                times.append(ns)
        cost[v["key"]] = int(np.mean(times)) if times else None

    md = tables(results, cost)
    print(md)
    if args.no_docs:
        return

    plots(results)
    stamp = (f"_Generated by `uv run tools/bench.py` on {dt.date.today().isoformat()} with imu-fusion "
             f"`{fusion_version()}`. Do not edit between the markers._\n\n")
    block = (f"{BEGIN}\n{stamp}{md}\n\n![ref_yaw90 yaw](img/bench_yaw90.png)\n\n"
             f"![ref_freeform yaw](img/bench_yaw_freeform.png)\n{END}")
    text = DOC.read_text()
    if BEGIN not in text or END not in text:
        sys.exit(f"{DOC}: bench markers missing")
    DOC.write_text(text[: text.index(BEGIN)] + block + text[text.index(END) + len(END):])
    clean = {k: {lg: {m: val for m, val in r.items() if not m.startswith("_")} for lg, r in rv.items()}
             for k, rv in results.items()}
    DOC_JSON.write_text(json.dumps({"generated": dt.date.today().isoformat(), "imu_fusion": fusion_version(),
                                    "variants": [{k: v[k] for k in ("key", "name", "filter", "args")} for v in VARIANTS],
                                    "host_ns_per_update": cost, "results": clean}, indent=2) + "\n")
    print(f"\nupdated {DOC.relative_to(ROOT)}, {DOC_JSON.relative_to(ROOT)} and docs/img/")


if __name__ == "__main__":
    main()
