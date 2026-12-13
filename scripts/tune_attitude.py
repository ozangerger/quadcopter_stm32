#!/usr/bin/env python3
"""Attitude tuning on a model fitted to flight data (docs/control.md, "Motor lag").

    scripts/tune_attitude.py                                  # the 250 Hz logs below
    scripts/tune_attitude.py logs/flight_31.csv [more]        # SD logs (250 Hz)

For each log: does a copy of the controller around the model reproduce the flight? Then, for a few
gain sets, stability margins and the angle error when the same disturbances and stick inputs are
replayed. Roll and pitch only. Needs numpy and scipy. Edit SETS to try other gains, and keep the
controller copy in `run` in step with src/controller.c.
"""
import pathlib
import sys

import numpy as np
from scipy.signal import butter, iirnotch, lfilter, sosfilt, sosfiltfilt, sosfreqz, tf2sos

ROOT = pathlib.Path(__file__).resolve().parent.parent
LOGS = ["flight_23_ident_250hz.csv", "flight_24_ident_250hz.csv", "flight_30.csv"]
# Model of roll and pitch alike: d(rate)/dt [rad/s2] = K * motor differential [us], Td later.
K, TD = 0.27, 0.048
# name: (angle P, rate P, rate I, rate D); "now" is what flew in LOGS, D25 is in the firmware
SETS = {"now": (3, .035, .04, 0), "D25": (3, .035, .04, .00025), "A": (3, .035, .04, .0005),
        "B": (3, .040, .04, .0005), "C": (3, .045, .04, .001)}

FS, H = 250.0, 0.001
FF = 0.45          # FF_ANGLE_GAIN of src/controller.c; logs up to flight 42 were flown with 0.6
AXES = {"roll": ("u_roll", "gx_dps", "sp_roll"), "pitch": ("u_pitch", "gy_dps", "sp_pitch")}
LP50 = butter(2, 50, fs=1000, output="sos")
NOTCH = np.vstack([tf2sos(*iirnotch(f, 3.0, fs=1000)) for f in (82.0, 164.0, 246.0, 62.0)])  # f1 at hover, resonance
LP8 = butter(4, 8.0, fs=1000, output="sos")
BAND = butter(2, [0.3, 5], "bandpass", fs=1000, output="sos")


def load(path):
    """The airborne part of an SD log or a `k` capture."""
    lines = [l.split(",") for l in path.read_text().splitlines() if l[:2] in ("F,", "I,") and not l.endswith(" end")]
    head, data = lines[0][1:], np.array([l[1:] for l in lines[1:]], float)
    c = {n: data[:, i] for i, n in enumerate(head)}
    if "gx_dps" not in c or c["ms"][1] - c["ms"][0] != 4:
        sys.exit(f"{path}: needs a 250 Hz log with raw gyro (SD card or `k` capture)")
    c["u_roll"] = (-c["m1"] - c["m2"] + c["m3"] + c["m4"]) / 4
    c["u_pitch"] = (c["m1"] - c["m2"] - c["m3"] + c["m4"]) / 4
    air = np.flatnonzero(c["thr_us"] > 1420)
    if len(air) < 10 * FS:
        sys.exit(f"{path}: less than 10 s of flight")
    return {k: v[air[0] + int(1.5 * FS):air[-1] - int(FS)] for k, v in c.items()}


def prepare(c, axis):
    """Signals of one axis at the controller's 1 kHz, in radians."""
    u, w, sp = AXES[axis]
    t = np.arange(len(c[w])) / FS
    up = lambda x: np.interp(np.arange(0, t[-1], H), t, x)
    d = {"asp": np.radians(up(c[sp])), "u": up(c[u]), "w": sosfiltfilt(LP8, np.radians(up(c[w])))}
    d["ang"] = np.radians(up(c[axis])) if axis in c else None
    return d


def disturbance(d, k, td):
    """What the model does not explain of the flown response."""
    n = int(round(td / H))
    late = np.r_[np.full(n, d["u"][0]), d["u"][:len(d["u"]) - n]]
    return np.gradient(d["w"], H) - k * sosfiltfilt(LP8, late)


def run(d, k, td, dist, gains):
    """Controller of src/controller.c around the model. Returns rate, angle and motor command."""
    ap, kp, ki, kd = gains
    n, nd = len(d["asp"]), int(round(td / H))
    sos = np.vstack([NOTCH, LP50])
    z = np.zeros((len(sos), 2))
    w = prev = d["w"][0]
    ang = d["ang"][0] if d["ang"] is not None else d["asp"][0]
    integ = dlp = ff = 0.0
    hist = np.full(nd + 1, d["u"][0])
    out = np.empty((3, n))
    a_ff, a_d, last_sp = H / (H + 1 / (2 * np.pi * 10)), H / (H + 1 / (2 * np.pi * 50)), d["asp"][0]
    for i in range(n):
        x = w
        for j, (b0, b1, b2, _, a1, a2) in enumerate(sos):
            y = b0 * x + z[j, 0]
            z[j, 0] = b1 * x - a1 * y + z[j, 1]
            z[j, 1] = b2 * x - a2 * y
            x = y
            if j == len(NOTCH) - 1:
                notched = x                       # what the attitude estimate integrates
        ff += a_ff * ((d["asp"][i] - last_sp) / H - ff)
        last_sp = d["asp"][i]
        err = min(max(ap * (d["asp"][i] - ang) + FF * ff, -2.618), 2.618) - x
        integ = min(max(integ + ki * err * H, -0.05), 0.05)
        dlp += a_d * ((x - prev) / H - dlp)
        prev = x
        u = 1000 * (kp * err + integ - kd * dlp)
        hist[i % (nd + 1)] = u
        out[:, i] = w, ang, u
        ang += notched * H
        w += H * (k * hist[(i - nd) % (nd + 1)] + dist[i])
    return out


def still(asp):
    """Samples in 1.5 s windows where the angle setpoint moves less than 0.8 deg."""
    mask = np.zeros(len(asp), bool)
    for i in range(0, len(asp) - 1500 + 1, 250):
        if np.ptp(asp[i:i + 1500]) < np.radians(0.8):
            mask[i:i + 1500] = True
    return mask


def margins(gains, spread):
    """Smallest phase margin and largest sensitivity peak with gain and delay off by +-spread."""
    ap, kp, ki, kd = gains
    w = np.logspace(-1, np.log10(1500), 4000)
    s = 1j * w
    hn = sosfreqz(NOTCH, worN=w / (2 * np.pi), fs=1000)[1]
    hl = sosfreqz(LP50, worN=w / (2 * np.pi), fs=1000)[1]
    hd = 1 / (1 + s / (2 * np.pi * 50))
    pm, peak = 180.0, 0.0
    for k in (K * (1 - spread), K, K * (1 + spread)):
        for td in (TD * (1 - spread), TD, TD * (1 + spread)):
            loop = 1000 * k * np.exp(-s * td) / s * ((kp + ki / s) * (hn * hl + ap * hn / s) + kd * s * hd * hn * hl)
            for i in np.flatnonzero(np.diff(np.sign(np.abs(loop) - 1))):
                pm = min(pm, abs(np.degrees(np.angle(-loop[i]))))
            peak = max(peak, np.max(1 / np.abs(1 + loop)))
    return pm, peak


def main():
    paths = [pathlib.Path(p) for p in sys.argv[1:]] or [ROOT / "logs" / n for n in LOGS]
    logs = {p.name: load(p) for p in paths}
    now = SETS["now"]
    print(f"model: {K} rad/s2 per us, delay {TD * 1000:.0f} ms. Check against the flights (gains 'now'):")
    for name, c in logs.items():
        for axis in AXES:
            d = prepare(c, axis)
            alone = run(d, K, TD, np.zeros(len(d["asp"])), now)[0]
            m, s = sosfiltfilt(BAND, d["w"]), sosfiltfilt(BAND, alone)
            full = run(d, K, TD, disturbance(d, K, TD), now)[2]
            corr = np.corrcoef(sosfiltfilt(BAND, d["u"]), sosfiltfilt(BAND, full))[0, 1]
            print(f"  {name:28s} {axis:5s} rate from sticks alone {100 * (1 - ((m - s) ** 2).sum() / (m ** 2).sum()):3.0f}%"
                  f"   motor command, flown vs copy: corr {corr:.2f}")

    print("\ngain sets (angle P, rate P, rate I, rate D); error is angle minus setpoint, deg rms over all logs")
    plants = [(K, TD), (0.7 * K, TD), (1.3 * K, TD), (K, 0.7 * TD), (K, 1.3 * TD)]
    base = None
    for name, gains in SETS.items():
        err, quiet = [], []
        for k, td in plants:
            per_axis = []
            for axis in AXES:
                e, q = [], []
                for c in logs.values():
                    d = prepare(c, axis)
                    ang = run(d, k, td, disturbance(d, k, td), gains)[1]
                    e.append((ang - d["asp"])[1500:-200])
                    q.append(still(d["asp"][1500:-200]))
                e, q = np.concatenate(e), np.concatenate(q)
                per_axis.append(np.degrees(e.std()))
                if (k, td) == (K, TD):
                    quiet.append(np.degrees(e[q].std()))
            err.append(per_axis)
        err = np.array(err)
        base = err if base is None else base
        ratio = (err / base).mean(axis=1)
        (pm, peak), (wpm, wpeak) = margins(gains, 0.0), margins(gains, 0.3)
        print(f"  {name:4s} {str(gains):28s} error roll {err[0, 0]:.2f} pitch {err[0, 1]:.2f}"
              f", sticks still {quiet[0]:.2f}/{quiet[1]:.2f}"
              f" ({100 * ratio[0]:3.0f}% of now, worst model {100 * ratio.max():3.0f}%)"
              f" | phase margin {pm:2.0f} deg, peak {peak:.1f}; off by 30%: {wpm:2.0f} deg, peak {wpeak:.1f}")


if __name__ == "__main__":
    main()
