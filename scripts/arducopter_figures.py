#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "matplotlib", "pymavlink"]
# ///
"""Figures of the ArduCopter comparison flights, in the layout of the flight 56 figure of README.md.

    uv run scripts/arducopter_figures.py                       # logs in ~/ardupilot_fw/logs
    uv run scripts/arducopter_figures.py --logs path/to/logs

Reads the dataflash logs (.bin) of docs/arducopter_port.md and writes docs/media/arducopter_log6_hover.svg and
docs/media/arducopter_log5_hover.svg. The curves are the ATT message (roll, pitch, yaw against the desired
value), the RCIN yaw stick and the barometer height of CTUN (the fused "Alt" dips below zero at take-off in prop wash); ArduCopter 4.7.3 logged them at 8-10 Hz in these flights, against 250 Hz for the
logs of this firmware, so fast wobbles do not show. The logs are not in the repository.
"""
import argparse
import pathlib

import numpy as np
from pymavlink import mavutil

import readme_figures as rf

GREY = rf.GREY


def read(path):
    m = mavutil.mavlink_connection(str(path))
    att, ctun, arm, rc = [], [], [], []
    while True:
        x = m.recv_match(type=["ATT", "CTUN", "ARM", "RCIN"], blocking=False)
        if x is None:
            break
        t = x.get_type()
        if t == "ATT":
            att.append((x.TimeUS / 1e6, x.DesRoll, x.Roll, x.DesPitch, x.Pitch, x.Yaw, x.DesYaw))
        elif t == "RCIN":
            rc.append((x.TimeUS / 1e6, x.C4))
        elif t == "CTUN":
            ctun.append((x.TimeUS / 1e6, x.BAlt, x.ThO))
        elif t == "ARM":
            arm.append((x.TimeUS / 1e6, x.ArmState))
    return np.array(att), np.array(ctun), np.array(rc)


def airborne(t, thr, window, floor=0.12, gap=1.0):
    """First and last sample of the longest stretch of one arming with the throttle output above `floor`."""
    idx = np.where((t >= window[0]) & (t <= window[1]) & (thr > floor))[0]
    runs, start = [], idx[0]
    for i, j in zip(idx[:-1], idx[1:]):
        if t[j] - t[i] > gap:
            runs.append((start, i))
            start = j
    runs.append((start, idx[-1]))
    return max(runs, key=lambda r: r[1] - r[0])


def hover_figure(plt, att, ctun, rc, window, out, title):
    """window: (arm time, disarm time) of one arming, in log seconds."""
    t = att[:, 0]
    alt = np.interp(t, ctun[:, 0], ctun[:, 1])
    thr = np.interp(t, ctun[:, 0], ctun[:, 2])
    a, b = airborne(t, thr, window)
    b = max(a + 2, b - int(1.5 * 10))      # leave out the last 1.5 s: touchdown
    ts = t[a:b] - t[a]
    fig, ax = plt.subplots(4, 1, figsize=(8.5, 6.6), sharex=True, gridspec_kw={"height_ratios": [1, 1, 1, 1.15]})
    for k, (name, c_sp, c_act) in enumerate((("roll", 1, 2), ("pitch", 3, 4))):
        e = att[a:b, c_act] - att[a:b, c_sp]
        ax[k].plot(ts, att[a:b, c_sp], color=rf.RED, lw=1.1, label="stick command")
        ax[k].plot(ts, att[a:b, c_act], color=rf.BLUE, lw=1.1, label="measured")
        ax[k].set_ylabel(f"{name} [°]")
        ax[k].set_title(f"{name}: {np.sqrt(np.mean(e ** 2)):.1f}° rms from the command", loc="right", fontsize=8,
                        color="#444")
    ax[0].legend(ncol=2, loc="lower left", frameon=False, fontsize=8)
    yaw = np.degrees(np.unwrap(np.radians(att[a:b, 5])))
    want = np.degrees(np.unwrap(np.radians(att[a:b, 6])))
    yaw0 = yaw[0]
    yaw, want = yaw - yaw0, want - yaw0
    stick = (np.interp(t[a:b], rc[:, 0], rc[:, 1]) - 1500) / 5.0      # percent of full stick
    ax[2].plot(ts, want, color=rf.RED, lw=1.1, label="heading wanted (follows the yaw stick)")
    ax[2].plot(ts, yaw, color=rf.BLUE, lw=1.1, label="measured")
    ax[2].set_ylabel("heading [°]")
    ax[2].set_title(f"heading moved {yaw[-1]:+.1f}° over {ts[-1]:.0f} s (gyro only, no compass)", loc="right",
                    fontsize=8, color="#444")
    ax2 = ax[2].twinx()
    ax2.plot(ts, stick, color=rf.GREEN, lw=0.9, alpha=0.9, label="yaw stick")
    ax2.set_ylabel("yaw stick [%]")
    ax2.set_ylim(-100, 100)
    ax2.spines["right"].set_visible(True)
    ax2.grid(False)
    h1, l1 = ax[2].get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax[2].legend(h1 + h2, l1 + l2, ncol=3, loc="lower left", frameon=False, fontsize=7)
    ax[3].plot(ts, alt[a:b], color=rf.BLUE, lw=1.1, label="height (barometer)")
    ax[3].set_ylabel("height [m]")
    ax[3].set_xlabel("time since lift-off [s]")
    ax[3].legend(loc="upper right", frameon=False, fontsize=8)
    fig.suptitle(title, x=0.01, ha="left", fontsize=11, fontweight="bold")
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out)
    plt.close(fig)
    print(out.name, f"airborne {ts[-1]:.0f} s",
          "rms roll %.2f pitch %.2f" % tuple(np.sqrt(np.mean((att[a:b, c] - att[a:b, s]) ** 2))
                                              for s, c in ((1, 2), (3, 4))),
          f"heading {yaw[-1]:+.1f}", f"max height {alt[a:b].max():.2f} m")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default=str(pathlib.Path.home() / "ardupilot_fw" / "logs"))
    args = ap.parse_args()
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    rf.style(plt)
    logs = pathlib.Path(args.logs)
    # log 6: one arming, notch on, yaw I 0.09; log 5: the second flight (B), armed at 223 s
    for n, window, name in ((6, (35.9, 77.9), "arducopter_log6_hover"), (5, (223.2, 274.9), "arducopter_log5_hover")):
        att, ctun, rc = read(logs / f"log{n}.bin")
        hover_figure(plt, att, ctun, rc, window, rf.OUT / f"{name}.svg",
                     f"ArduCopter 4.7.3, log {n}: hover in Stabilize, same airframe")
