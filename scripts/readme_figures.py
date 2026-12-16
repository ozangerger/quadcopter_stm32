#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "matplotlib", "imageio-ffmpeg"]
# ///
"""Figures and the animation for README.md, drawn from the flight logs.

    uv run scripts/readme_figures.py                 # both figures
    uv run scripts/readme_figures.py --gif logs/plot/flight_56_track.mp4 --from 24 --to 36 --width 900

Writes docs/media/flight_56_hover.svg, docs/media/flight_54_height_help.svg and docs/media/progress.svg. Every curve is a column of
logs/flight_NN.csv (the SD card log, 250 Hz); nothing is smoothed except what the caption says. With --gif it
cuts a clip of a rendered flight video (scripts/log2video.py) into docs/media/hover.gif.
"""
import argparse
import pathlib
import subprocess

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent.parent
OUT = ROOT / "docs" / "media"

RED, BLUE, GREY, GREEN = "#d62728", "#1f5fbf", "#8a8a8a", "#2a9d5c"


def load(n):
    rows = [ln.strip().split(",") for ln in open(ROOT / "logs" / f"flight_{n}.csv") if ln.startswith("F,")]
    hdr = rows[0][1:]
    data = np.array([[float(x) for x in r[1:]] for r in rows[1:]])
    return {k: data[:, i] for i, k in enumerate(hdr)}


def style(plt):
    plt.rcParams.update({
        "font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
        "grid.color": "#e4e4e4", "grid.linewidth": 0.6, "axes.edgecolor": "#777", "figure.dpi": 100,
        "svg.fonttype": "none", "font.family": "DejaVu Sans",
    })


def hover_figure(plt, n=56):
    d = load(n)
    t = d["ms"] / 1000
    air = np.where(d["alt_cm"] > 30)[0]
    a, b = air[0], air[-1] - int(1.5 / 0.004)   # leave out the last 1.5 s: touchdown
    t0 = t[a]
    ts = t[a:b] - t0
    fig, ax = plt.subplots(4, 1, figsize=(8.5, 6.6), sharex=True, gridspec_kw={"height_ratios": [1, 1, 1, 1.15]})
    for k, (name, sp) in enumerate((("roll", "sp_roll"), ("pitch", "sp_pitch"))):
        e = d[name][a:b] - d[sp][a:b]
        ax[k].plot(ts, d[sp][a:b], color=RED, lw=1.1, label="stick command")
        ax[k].plot(ts, d[name][a:b], color=BLUE, lw=1.1, label="measured")
        ax[k].set_ylabel(f"{name} [°]")
        ax[k].set_title(f"{name}: {np.sqrt(np.mean(e ** 2)):.1f}° rms from the command", loc="right", fontsize=8, color="#444")
    ax[0].legend(ncol=2, loc="lower left", frameon=False, fontsize=8)
    yaw = d["yaw"][a:b] - d["yaw"][a]
    ax[2].plot(ts, yaw, color=BLUE, lw=1.1, label="measured heading")
    ax2 = ax[2].twinx()
    ax2.plot(ts, (d["rc_yaw"][a:b] - 1500) / 5.0, color=GREEN, lw=0.9, label="yaw stick")
    ax2.set_ylabel("yaw stick [%]")
    ax2.set_ylim(-100, 100)
    ax2.spines["right"].set_visible(True)
    ax2.grid(False)
    h1, l1 = ax[2].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax[2].legend(h1 + h2, l1 + l2, ncol=2, loc="lower left", frameon=False, fontsize=7)
    ax[2].set_ylabel("heading [°]")
    ax[2].set_title(f"yaw stick untouched: heading moved {yaw[-1]:+.1f}° over {ts[-1]:.0f} s (gyro only, no compass)",
                    loc="right", fontsize=8, color="#444")
    ax[3].plot(ts, d["alt_cm"][a:b] / 100, color=BLUE, lw=1.1, label="height (barometer + accelerometer)")
    on = (d["alt_hold"][a:b] == 3)
    ax[3].fill_between(ts, 0, 1, where=on, transform=ax[3].get_xaxis_transform(), color=GREEN, alpha=0.13,
                       label="height help on")
    ax[3].set_ylabel("height [m]")
    ax[3].set_xlabel("time since lift-off [s]")
    ax[3].legend(ncol=2, loc="upper right", frameon=False, fontsize=8)
    fig.suptitle(f"Flight {n}: free indoor hover, angle mode, no position sensor", x=0.01, ha="left", fontsize=11,
                 fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(OUT / f"flight_{n}_hover.svg")
    plt.close(fig)


def help_figure(plt, n=54):
    d = load(n)
    t = d["ms"] / 1000
    on = d["alt_hold"] == 3
    i = np.where(on)[0]
    t_on0, t_on1 = t[i[0]], t[i[-1]]
    air = np.where(d["alt_cm"] > 30)[0]
    sel = (t >= t[air[0]]) & (t <= t[air[-1]])
    fig, ax = plt.subplots(2, 1, figsize=(8.5, 4.4), sharex=True, gridspec_kw={"height_ratios": [1.4, 1]})
    ax[0].plot(t[sel], d["alt_cm"][sel] / 100, color=BLUE, lw=1.2)
    ax[0].axvspan(t_on0, t_on1, color=GREEN, alpha=0.13, label="height help on")
    ax[0].set_ylabel("height [m]")
    ax[0].legend(loc="lower right", frameon=False, fontsize=8)
    still = on & (np.abs(d["rc_thr"] - np.median(d["rc_thr"][on])) < 5)
    h = d["alt_cm"][still] / 100
    ax[0].set_title(f"stick still for {still.sum() * 0.004:.0f} s: height {h.min():.2f} to {h.max():.2f} m", loc="right",
                    fontsize=8, color="#444")
    ax[1].plot(t[sel], d["rc_thr"][sel], color=RED, lw=1.0, label="throttle stick")
    ax[1].set_ylabel("stick [µs]")
    ax[1].set_xlabel("time since arming [s]")
    ax2 = ax[1].twinx()
    ax2.plot(t[sel], d["alt_dthr_us"][sel], color=GREEN, lw=1.0, label="correction added by the help")
    ax2.set_ylabel("correction [µs]")
    ax2.spines["right"].set_visible(True)
    ax2.grid(False)
    h1, l1 = ax[1].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax[1].legend(h1 + h2, l1 + l2, ncol=2, loc="upper left", frameon=False, fontsize=8)
    fig.suptitle(f"Flight {n}: height help (acceleration cancelled, climb rate damped)", x=0.01, ha="left",
                 fontsize=11, fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.95))
    fig.savefig(OUT / f"flight_{n}_height_help.svg")
    plt.close(fig)


BENCH = {38, 39, 45, 46, 47, 49}   # on the bench, props off or never above 1208 µs
FIRST_CHARTED = 12                 # earlier ones: mirrored wiring and first tethered tries
NOTES = {21: "battery compensation", 25: "100 s flight", 29: "first altitude hold", 37: "heading hold",
         42: "both IMUs fused", 44: "delay predictor", 48: "ESC failure", 54: "height help"}


def progress_figure(plt):
    """Time in the air per flight: seconds with the stick collective above 1400 µs, bench runs left out."""
    flights = []
    for f in sorted((ROOT / "logs").glob("flight_??.csv")):
        n = int(f.stem.split("_")[1])
        if n < FIRST_CHARTED or n in BENCH:
            continue
        d = load(n)
        dt = (d["ms"][1] - d["ms"][0]) / 1000
        flights.append((n, float((d["thr_us"] > 1400).sum() * dt)))
    nums = [n for n, _ in flights]
    secs = [s for _, s in flights]
    fig, ax = plt.subplots(figsize=(9.5, 3.9))
    colors = [RED if n == 48 else BLUE for n in nums]
    ax.bar(range(len(nums)), secs, color=colors, width=0.78)
    ax.set_xticks(range(len(nums)))
    ax.set_xticklabels(nums, fontsize=6.5)
    ax.set_ylabel("seconds in the air")
    ax.set_xlabel("flight number")
    ax.set_ylim(0, 165)
    ax.set_xlim(-0.8, len(nums) - 0.2)
    ax.grid(axis="x", visible=False)
    for level, (n, note) in enumerate(sorted(NOTES.items())):
        if n in nums:
            k = nums.index(n)
            y = 155 - 13 * (level % 3)
            ax.annotate(note, (k, secs[k]), xytext=(k, y), ha="center", fontsize=7.5, color="#333",
                        arrowprops={"arrowstyle": "-", "color": GREY, "lw": 0.8})
    fig.suptitle("Time in the air per flight, flights 12 to %d" % nums[-1], x=0.01, ha="left", fontsize=11,
                 fontweight="bold")
    fig.text(0.01, 0.01, "Up to flight 21 the board kept only the last 50 s, so those bars can understate the flight.",
             fontsize=7, color="#555")
    fig.tight_layout(rect=(0, 0.03, 1, 0.95))
    fig.savefig(OUT / "progress.svg")
    plt.close(fig)
    return flights


def gif(src, t0, t1, width=720, fps=12):
    import imageio_ffmpeg
    ff = imageio_ffmpeg.get_ffmpeg_exe()
    pal = OUT / "_palette.png"
    vf = f"fps={fps},scale={width}:-1:flags=lanczos"
    base = ["-ss", str(t0), "-t", str(t1 - t0), "-i", str(src)]
    subprocess.run([ff, "-y", "-loglevel", "error", *base, "-vf", f"{vf},palettegen=max_colors=96:stats_mode=diff",
                    str(pal)], check=True)
    subprocess.run([ff, "-y", "-loglevel", "error", *base, "-i", str(pal), "-lavfi",
                    f"{vf}[x];[x][1:v]paletteuse=dither=bayer:bayer_scale=4", "-an", "-loop", "0",
                    str(OUT / "hover.gif")], check=True)
    pal.unlink()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--gif", help="rendered flight video to cut the animation from")
    ap.add_argument("--from", dest="t0", type=float, default=0)
    ap.add_argument("--to", dest="t1", type=float, default=12)
    ap.add_argument("--width", type=int, default=720)
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    if args.gif:
        gif(args.gif, args.t0, args.t1, args.width)
    else:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        style(plt)
        hover_figure(plt)
        help_figure(plt)
        fl = progress_figure(plt)
        best = max(fl, key=lambda x: x[1])
        print(f"{len(fl)} flights charted; longest: flight {best[0]}, {best[1]:.0f} s in the air")
