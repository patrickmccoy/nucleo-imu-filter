#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.9"
# dependencies = ["pyserial>=3.5", "numpy>=1.24", "matplotlib>=3.7"]
# ///
"""IMU noise at rest: reads a long still recording (a .bin from `imu.py record --no-decode`) and
compares the two IMUs' gyros, accelerometers and magnetometers by Allan deviation, white noise
against the datasheets, bias stability, and bias against temperature. Writes the results into
docs/imu-noise.md (between the noise markers), docs/imu-noise.json and plots in docs/img/.

    uv run tools/noise.py logs/still_long.bin              analyse, update the docs
    uv run tools/noise.py logs/still_long.bin --no-docs    print the tables only

Axes are the body frame (forward, right, down) through each chip's mounting, so the two IMUs'
columns compare like with like. The board must not be touched during the recording: Allan
deviation reads every movement as sensor error.
"""

import argparse
import datetime as dt
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
DOC = ROOT / "docs" / "imu-noise.md"
DOC_JSON = ROOT / "docs" / "imu-noise.json"
IMG = ROOT / "docs" / "img"
BEGIN, END = "<!-- noise:begin -->", "<!-- noise:end -->"

G = 9.80665
RAD2DEG = 180.0 / np.pi
AXES = ["forward", "right", "down"]
WHITE_TAU_S = (0.1, 1.0)  # white noise read off this range of averaging times
BLOCK_S = 60.0            # bias against temperature: 60 s averages
STEPS_PER_DECADE = 10

# Datasheet typical noise densities (gyro mdps/sqrt(Hz), accel ug/sqrt(Hz)). The LSM6DSOX figures
# are for high-performance mode at +-2 g; the board runs it at +-4 g.
DATASHEET = {
    "icm": {"gyro": 15.0, "accel": 230.0},
    "lsm": {"gyro": 3.8, "accel": 70.0},
}
# Categorical slots of the reference palette (light mode), in fixed order: 1 blue, 2 orange.
COLORS = {"icm": "#257de0", "lsm": "#f47230"}


def load_imu_tool():
    spec = importlib.util.spec_from_file_location("imu_tool", ROOT / "tools" / "imu.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ---------------------------------------------------------------------------------------------
# Allan deviation


def allan(x, fs, t_s=None, min_tau=None):
    """Overlapping Allan deviation of each column of x (samples at fs Hz, times t_s). Returns (tau
    s, sigma [n_tau, n_cols]) for averaging times from one sample (or min_tau) to a ninth of the
    record. With t_s, windows that span a gap in the samples are left out, so dropped samples do
    not distort the result."""
    n = len(x)
    m_max = n // 9
    m_min = max(1, int(round((min_tau or 0) * fs)))
    ms = np.unique(np.round(np.logspace(np.log10(m_min), np.log10(max(m_min, m_max)),
                                        int(np.log10(max(m_max / m_min, 1)) * STEPS_PER_DECADE) + 1)).astype(int))
    valid = {}
    if t_s is not None:
        for m in ms:  # window k holds samples k .. k+2m-1, which span (2m-1) periods without gaps
            valid[m] = (t_s[2 * m - 1:] - t_s[:n - 2 * m + 1]) < (2 * m - 0.5) / fs
    sig = np.empty((len(ms), x.shape[1]))
    for j in range(x.shape[1]):
        theta = np.concatenate([[0.0], np.cumsum(x[:, j] - x[:, j].mean())]) / fs
        for i, m in enumerate(ms):
            d = theta[2 * m:] - 2.0 * theta[m:n + 1 - m] + theta[:n + 1 - 2 * m]
            if m in valid:
                d = d[valid[m]]
            tau = m / fs
            sig[i, j] = np.sqrt(np.mean(d * d) / (2.0 * tau * tau)) if len(d) else np.nan
    return ms / fs, sig


def white_density(tau, sig):
    """White-noise density per column (units * sqrt(s), i.e. units/sqrt(Hz)) from the -1/2 slope,
    and the fitted slope over the same range as a check (-0.5 if the noise there is white)."""
    sel = (tau >= WHITE_TAU_S[0]) & (tau <= WHITE_TAU_S[1])
    dens = np.median(sig[sel] * np.sqrt(tau[sel])[:, None], axis=0)
    slope = np.array([np.polyfit(np.log10(tau[sel]), np.log10(sig[sel, j]), 1)[0] for j in range(sig.shape[1])])
    return dens, slope


def bias_instability(tau, sig):
    """Minimum of each column's Allan deviation past 1 s, as bias instability (min / 0.664), with
    the averaging time it occurs at and whether the curve has turned up again by the end (if not,
    the true minimum lies beyond the record and the value is an upper bound)."""
    sel = tau >= 1.0
    out = []
    for j in range(sig.shape[1]):
        s = sig[sel, j]
        i = int(np.nanargmin(s))
        out.append({"value": float(s[i] / 0.664), "tau_s": float(tau[sel][i]), "bounded": i < len(s) - 2})
    return out


# ---------------------------------------------------------------------------------------------
# Analysis


def gaps(t_us, fs):
    d = np.diff(t_us) * 1e-6
    return int(np.sum(d > 1.5 / fs)), float(d.max()) if len(d) else 0.0


def block_means(t_s, x, block_s):
    k = np.floor((t_s - t_s[0]) / block_s).astype(int)
    n = k[-1]  # the last, partial block is dropped
    keep = k < n
    cnt = np.bincount(k[keep], minlength=n)
    ok = cnt > 0
    return np.stack([np.bincount(k[keep], weights=x[keep, j], minlength=n)[ok] / cnt[ok]
                     for j in range(x.shape[1])], axis=1)


def ptp(blocks):
    """Range of each column of block averages; NaN with fewer than two blocks."""
    return np.ptp(blocks, axis=0) if len(blocks) >= 2 else np.full(blocks.shape[1], np.nan)


def analyse_imu(imu, log, sensor, skip_s):
    cal = sensor.load()
    acc, gyr, t_us = sensor.accel(log)
    temp = log["temp" + sensor.sfx]
    if len(t_us) < 1000:
        return None
    t_s = (t_us - t_us[0]) * 1e-6
    keep = t_s >= skip_s
    t_s, t_us, acc, gyr, temp = t_s[keep], t_us[keep], acc[keep], gyr[keep], temp[keep]
    R = imu.mount_matrix(cal)
    scale = np.array(cal.get("accel", {}).get("scale", [1.0, 1.0, 1.0]))
    bias = np.array(cal.get("accel", {}).get("bias_mps2", [0.0, 0.0, 0.0]))
    acc = ((acc - bias) * scale) @ R.T
    gyr = gyr @ R.T
    dur = t_s[-1] - t_s[0]
    fs = 1.0 / np.median(np.diff(t_s))  # the chip's own clock (the LSM6DSOX runs ~3 % slow of 416 Hz)
    nominal = float(sensor.info(log).rate_hz)
    n_gaps, longest = gaps(t_us, fs)
    lost = max(0.0, 1.0 - len(t_s) / (dur * fs + 1))
    if abs(fs / nominal - 1) > 0.05:
        print(f"warning: the {sensor.imu}'s samples come {fs:.1f} Hz apart against {nominal:.1f} Hz nominal",
              file=sys.stderr)
    if lost > 0.01:
        print(f"warning: the {sensor.imu} lost {lost:.1%} of its samples in {n_gaps:,} gaps; windows across "
              "them are left out of the Allan deviation, but short-term results are the least affected",
              file=sys.stderr)

    tau_g, sig_g = allan(gyr, fs, t_s)
    tau_a, sig_a = allan(acc, fs, t_s)
    dens_g, slope_g = white_density(tau_g, sig_g)
    dens_a, slope_a = white_density(tau_a, sig_a)

    blocks = block_means(t_s, np.column_stack([gyr, acc, temp]), BLOCK_S)
    bt = blocks[:, 6]
    tc_g, tc_a, r_g, r_a = [], [], [], []
    for j in range(3):
        for col, tc, r in ((j, tc_g, r_g), (3 + j, tc_a, r_a)):
            if len(bt) >= 3 and np.ptp(bt) > 0.2:
                tc.append(float(np.polyfit(bt, blocks[:, col], 1)[0]))
                r.append(float(np.corrcoef(bt, blocks[:, col])[0, 1]))
            else:
                tc.append(float("nan"))
                r.append(float("nan"))

    return {
        "name": sensor.imu,
        "duration_s": float(dur),
        "rate_hz": float(fs),
        "nominal_rate_hz": nominal,
        "samples": int(len(t_s)),
        "gaps": n_gaps,
        "lost_fraction": float(lost),
        "longest_gap_s": longest,
        "temp_c": {"min": float(temp.min()), "max": float(temp.max()), "mean": float(temp.mean())},
        "gyro": {
            "mean_dps": (gyr.mean(axis=0) * RAD2DEG).tolist(),
            "density_mdps_rthz": (dens_g * RAD2DEG * 1e3).tolist(),
            "arw_deg_rth": (dens_g * RAD2DEG * 60).tolist(),
            "white_slope": slope_g.tolist(),
            "bias_instability": [{"dph": b["value"] * RAD2DEG * 3600, "tau_s": b["tau_s"], "bounded": b["bounded"]}
                                 for b in bias_instability(tau_g, sig_g)],
            "drift_range_dps": (ptp(blocks[:, 0:3]) * RAD2DEG).tolist(),
            "temp_coef_mdps_per_c": (np.array(tc_g) * RAD2DEG * 1e3).tolist(),
            "temp_r": r_g,
        },
        "accel": {
            "mean_mps2": acc.mean(axis=0).tolist(),
            "density_ug_rthz": (dens_a / G * 1e6).tolist(),
            "vrw_mps_rth": (dens_a * 60).tolist(),
            "white_slope": slope_a.tolist(),
            "bias_instability": [{"ug": b["value"] / G * 1e6, "tau_s": b["tau_s"], "bounded": b["bounded"]}
                                 for b in bias_instability(tau_a, sig_a)],
            "drift_range_mg": (ptp(blocks[:, 3:6]) / G * 1e3).tolist(),
            "temp_coef_mg_per_c": (np.array(tc_a) / G * 1e3).tolist(),
            "temp_r": r_a,
        },
        "_adev": {"gyro": (tau_g, sig_g * RAD2DEG), "accel": (tau_a, sig_a / G * 1e6)},
        "_blocks": {"t_s": np.arange(len(bt)) * BLOCK_S + BLOCK_S / 2 + skip_s, "temp": bt,
                    "gyro_mdps": blocks[:, 0:3] * RAD2DEG * 1e3, "accel_mg": blocks[:, 3:6] / G * 1e3},
    }


def analyse_mag(imu, log, sensor, skip_s):
    cal = sensor.load()
    m, t_us = sensor.mag_samples(log)
    if len(t_us) < 1000:
        return None
    t_s = (t_us - t_us[0]) * 1e-6
    keep = t_s >= skip_s
    m, t_s = m[keep], t_s[keep]
    if "mag" in cal:
        m = (m - np.array(cal["mag"]["hard_iron_uT"])) @ np.array(cal["mag"]["soft_iron"]).T
    m = m @ imu.mount_matrix(cal).T
    fs = (len(t_s) - 1) / (t_s[-1] - t_s[0])
    # Magnetometer times are when each sample was read, a few ms of jitter on a ~13 ms period, too
    # uneven for the gap test; the magnetometers are not this comparison's focus.
    tau, sig = allan(m, fs)
    # Per-sample noise from successive differences, which a slow drift does not inflate.
    rms = np.std(np.diff(m, axis=0), axis=0) / np.sqrt(2.0)
    return {
        "name": sensor.mag,
        "rate_hz": float(fs),
        "field_uT": float(np.linalg.norm(m.mean(axis=0))),
        "noise_rms_uT": rms.tolist(),
        "adev_min_uT": [float(np.nanmin(sig[tau >= 1.0, j])) for j in range(3)],
        "drift_range_uT": ptp(block_means(t_s, m, BLOCK_S)).tolist(),
        "_adev": (tau, sig),
    }


# ---------------------------------------------------------------------------------------------
# Output


def fmt(x, d=2):
    return "–" if x is None or not np.isfinite(x) else f"{x:.{d}f}"


def axes3(vals, d=2):
    return " / ".join(fmt(v, d) for v in vals)


def bi3(items, key, d=1):
    return " / ".join(("" if b["bounded"] else "≤ ") + fmt(b[key], d) for b in items)


def tables(res):
    imus = [k for k in ("icm", "lsm") if res["imu"].get(k)]
    r = {k: res["imu"][k] for k in imus}
    lines = []
    head = "| | " + " | ".join(r[k]["name"] for k in imus) + " |"
    sep = "| --- |" + " --- |" * len(imus)

    def row(label, fn):
        lines.append(f"| {label} | " + " | ".join(fn(r[k], k) for k in imus) + " |")

    lines += ["**The recording**", "", head, sep]
    row("Analysed", lambda x, k: f"{x['duration_s'] / 3600:.2f} h, {x['samples']:,} samples at {x['rate_hz']:.1f} Hz")
    row("Samples lost (gaps, longest)", lambda x, k: f"{x['lost_fraction']:.2%} ({x['gaps']:,}, "
                                                    f"{x['longest_gap_s'] * 1e3:.0f} ms)")
    row("Chip temperature", lambda x, k: f"{x['temp_c']['min']:.1f} to {x['temp_c']['max']:.1f} °C")

    lines += ["", "**Gyro** (forward / right / down axes)", "", head, sep]
    row("White noise (mdps/√Hz)", lambda x, k: axes3(x["gyro"]["density_mdps_rthz"]))
    row("Datasheet typical (mdps/√Hz)", lambda x, k: fmt(DATASHEET[k]["gyro"], 1))
    row("Angle random walk (°/√h)", lambda x, k: axes3(x["gyro"]["arw_deg_rth"], 3))
    row("Bias instability (°/h)", lambda x, k: bi3(x["gyro"]["bias_instability"], "dph"))
    row("…at averaging time (s)", lambda x, k: " / ".join(f"{b['tau_s']:.0f}" for b in x["gyro"]["bias_instability"]))
    row("Bias drift, range of 60 s averages (°/s)", lambda x, k: axes3(x["gyro"]["drift_range_dps"], 4))
    row("Bias against temperature (mdps/°C)", lambda x, k: axes3(x["gyro"]["temp_coef_mdps_per_c"], 1))

    lines += ["", "**Accelerometer** (forward / right / down axes)", "", head, sep]
    row("White noise (µg/√Hz)", lambda x, k: axes3(x["accel"]["density_ug_rthz"], 0))
    row("Datasheet typical (µg/√Hz)", lambda x, k: fmt(DATASHEET[k]["accel"], 0))
    row("Velocity random walk (m/s/√h)", lambda x, k: axes3(x["accel"]["vrw_mps_rth"], 3))
    row("Bias instability (µg)", lambda x, k: bi3(x["accel"]["bias_instability"], "ug", 0))
    row("…at averaging time (s)", lambda x, k: " / ".join(f"{b['tau_s']:.0f}" for b in x["accel"]["bias_instability"]))
    row("Bias drift, range of 60 s averages (mg)", lambda x, k: axes3(x["accel"]["drift_range_mg"], 2))
    row("Bias against temperature (mg/°C)", lambda x, k: axes3(x["accel"]["temp_coef_mg_per_c"], 3))

    mags = [k for k in ("icm", "lsm") if res["mag"].get(k)]
    if mags:
        mr = {k: res["mag"][k] for k in mags}
        lines += ["", "**Magnetometer** (forward / right / down axes, calibrated)", "",
                  "| | " + " | ".join(mr[k]["name"] for k in mags) + " |", "| --- |" + " --- |" * len(mags)]
        for label, fn in [
            ("Rate", lambda x: f"{x['rate_hz']:.1f} Hz"),
            ("Noise per sample, RMS (µT)", lambda x: axes3(x["noise_rms_uT"], 3)),
            ("Allan deviation minimum (µT)", lambda x: axes3(x["adev_min_uT"], 3)),
            ("Drift, range of 60 s averages (µT)", lambda x: axes3(x["drift_range_uT"], 2)),
        ]:
            lines.append(f"| {label} | " + " | ".join(fn(mr[k]) for k in mags) + " |")
    lines += ["", "Bias instability is the Allan deviation minimum / 0.664; ≤ marks a curve still falling at "
              "the end of the record, whose true minimum lies at longer averaging times."]
    return "\n".join(lines)


def plots(res):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    IMG.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({"font.size": 10, "axes.edgecolor": "#c9c9c9", "axes.labelcolor": "#191919",
                         "xtick.color": "#666666", "ytick.color": "#666666", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.grid": True, "grid.color": "#ececec",
                         "grid.linewidth": 0.8, "legend.frameon": False})
    imus = [k for k in ("icm", "lsm") if res["imu"].get(k)]
    out = []

    for qty, unit, ref_scale, title in (
        ("gyro", "°/s", 1e-3, "Gyro Allan deviation at rest"),
        ("accel", "µg", 1.0, "Accelerometer Allan deviation at rest"),
    ):
        fig, axs = plt.subplots(1, 3, figsize=(11, 3.8), sharey=True)
        for j, ax in enumerate(axs):
            for k in imus:
                tau, sig = res["imu"][k]["_adev"][qty]
                ax.loglog(tau, sig[:, j], color=COLORS[k], lw=2, label=res["imu"][k]["name"])
                ref = DATASHEET[k][qty] * ref_scale / np.sqrt(tau)
                ax.loglog(tau, ref, color=COLORS[k], lw=1, ls=(0, (4, 3)), alpha=0.7,
                          label=f"{res['imu'][k]['name']} datasheet white noise")
            ax.set_title(AXES[j], loc="left", fontsize=10, color="#191919")
            ax.set_xlabel("averaging time τ (s)")
            ax.grid(True, which="minor", color="#f4f4f4", lw=0.5)
        axs[0].set_ylabel(f"Allan deviation ({unit})")
        axs[-1].legend(loc="upper right", fontsize=8)
        fig.suptitle(title, x=0.01, ha="left", fontsize=11, color="#191919")
        fig.tight_layout()
        path = IMG / f"noise_adev_{qty}.png"
        fig.savefig(path, dpi=150)
        plt.close(fig)
        out.append(path.name)

    # Bias against time and temperature: 60 s averages, gyro on top, temperature below (two
    # quantities, two panels, one axis each).
    fig, axs = plt.subplots(4, 1, figsize=(9, 8.5), sharex=True)
    for k in imus:
        b = res["imu"][k]["_blocks"]
        th = b["t_s"] / 3600
        for j in range(3):
            g = b["gyro_mdps"][:, j]
            axs[j].plot(th, g - g.mean(), color=COLORS[k], lw=1.6, label=res["imu"][k]["name"])
        axs[3].plot(th, b["temp"], color=COLORS[k], lw=1.6, label=res["imu"][k]["name"])
    for j in range(3):
        axs[j].set_ylabel(f"{AXES[j]} gyro\n(mdps from mean)")
    axs[3].set_ylabel("chip temperature (°C)")
    axs[3].set_xlabel("time (h)")
    # The legend sits on the title row, clear of the data (the curves fill every panel's corners).
    handles, labels = axs[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", ncol=len(imus), bbox_to_anchor=(0.99, 0.995))
    fig.suptitle("Gyro bias and chip temperature, 60 s averages", x=0.01, ha="left", fontsize=11, color="#191919")
    fig.tight_layout(rect=(0, 0, 1, 0.98))
    path = IMG / "noise_bias_temp.png"
    fig.savefig(path, dpi=150)
    plt.close(fig)
    out.append(path.name)
    return out


def strip(d):
    if isinstance(d, dict):
        return {k: strip(v) for k, v in d.items() if not k.startswith("_")}
    return d


def write_block(block):
    text = DOC.read_text()
    if BEGIN not in text or END not in text:
        sys.exit(f"{DOC}: missing {BEGIN} / {END}")
    DOC.write_text(text[: text.index(BEGIN)] + block + text[text.index(END) + len(END):])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", help="a still recording (.bin)")
    ap.add_argument("--skip", type=float, default=60.0, help="seconds to leave out at the start (default 60)")
    ap.add_argument("--no-docs", action="store_true", help="print the tables only")
    args = ap.parse_args()

    imu = load_imu_tool()
    print(f"reading {args.log} ...", file=sys.stderr)
    log = imu.read_log(args.log)
    res = {"imu": {}, "mag": {}}
    for key, sensor in imu.SENSORS.items():
        if sensor.info(log) is None:
            continue
        print(f"analysing the {sensor.imu} ...", file=sys.stderr)
        res["imu"][key] = analyse_imu(imu, log, sensor, args.skip)
        res["mag"][key] = analyse_mag(imu, log, sensor, args.skip)
    md = tables(res)
    print(md)
    if args.no_docs:
        return
    images = plots(res)
    meta = {"log": Path(args.log).name, "skip_s": args.skip, "generated": dt.date.today().isoformat(),
            "datasheet_typical": DATASHEET, **strip(res)}
    DOC_JSON.write_text(json.dumps(meta, indent=1) + "\n")
    stamp = f"From `{Path(args.log).name}`, the first {args.skip:.0f} s left out; generated {meta['generated']} by `tools/noise.py`.\n\n"
    figs = "\n\n".join(f"![{n}](img/{n})" for n in images)
    write_block(f"{BEGIN}\n{stamp}{md}\n\n{figs}\n{END}")
    print(f"updated {DOC.relative_to(ROOT)}, {DOC_JSON.relative_to(ROOT)} and docs/img/", file=sys.stderr)


if __name__ == "__main__":
    main()
