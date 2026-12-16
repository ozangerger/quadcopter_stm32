#!/usr/bin/env python3
"""Yaw loop (heading hold and yaw rate loop) as an Ogata-style loop page (docs/loops/yaw.md).

Reads the gains, limits and filters from src/controller.c, fits the yaw plant to the stick-active
flight logs (instrumental variables: the yaw stick is the instrument), computes the open-loop
margins and two time responses, and fills the generated blocks of the page. It also draws the block
diagram and the figures.

    scripts/loop_yaw.py            # rewrite the generated blocks, the diagram and the figures
    scripts/loop_yaw.py --check    # exit 1 if the page no longer matches the source and the logs

The text of the page is written by hand; only what sits between `<!-- gen:NAME -->` and
`<!-- /gen -->` is generated. Needs numpy, scipy and matplotlib.
"""
import re
import sys
from pathlib import Path

import numpy as np
from scipy.signal import butter, lsim, sosfiltfilt, sosfreqz

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loopkit as lk
import tune_attitude as ta
from loopkit import FS, SPREAD, W, BookDiagram, fmt_db, margins, render
from svgdiagram import ROOT, read

PAGE = ROOT / "docs" / "loops" / "yaw.md"
ctrl, control_md = read("src/controller.c"), read("docs/control.md")
LOGS = [30, 32, 35, 36, 37, 41, 55, 57]        # flights with a lot of yaw stick, 250 Hz logs
DIST_US = 30.0                                 # us per motor, an illustrative steady yaw torque step
TD = 0.048                                     # s, assumed: the roll value (same motors and ESCs)


# ---- the source ------------------------------------------------------------------------------
def define(name):
    return lk.define(name, ctrl)


def degrees(name):
    m = re.search(r"#define\s+%s\s+\(([\d.]+)f\s*\*\s*DEG2RAD\)" % name, ctrl)
    if not m:
        raise SystemExit("not found in source: " + name)
    return float(m.group(1))


KP3, KI3, KD3, _ = lk.gain_block("FIRST_GAINS", ctrl)
KP, KI, KD = KP3[2], KI3[2], KD3[2]
A_P, LIMIT = define("YAW_ANGLE_P"), define("YAW_LIMIT")
I_LIM = float(re.search(r"I_LIMIT\[3\]\s*=\s*\{[^}]*,\s*([\d.]+)f\s*\}", ctrl).group(1))
MAX_RATE, CORR_MAX, ACCEL = degrees("MAX_YAW_RATE"), degrees("YAW_CORR_MAX"), degrees("YAW_REF_ACCEL")
LEAD_MAX, ERR_MAX = degrees("YAW_LEAD_MAX"), degrees("YAW_ERR_MAX")
BIAS_K, BIAS_T0 = define("YAW_BIAS_K"), define("YAW_BIAS_T0")
CAP_MARGIN, HOLD_EXTRA, LIMIT_STICK = define("YAW_CAP_MARGIN"), define("YAW_HOLD_EXTRA"), define("YAW_LIMIT_STICK")
THRUST_K, THRUST_MAX = define("YAW_THRUST_K"), define("YAW_THRUST_MAX")
GYRO_HZ = define("GYRO_LPF_HZ")
DEADBAND, LIFT_OFF_US = int(define("DEADBAND_US")), 1000 + 1000 * define("TILT_MIN_COLL")
SANS = "DejaVu Sans, Arial, sans-serif"
if abs(GYRO_HZ - 50.0) > 1e-3:
    raise SystemExit("src/controller.c GYRO_LPF_HZ = %g but scripts/tune_attitude.py has 50" % GYRO_HZ)
NOTCH = ta.NOTCH[:3]                            # the three harmonic notches; the 4th is the roll/pitch resonance


# ---- the plant, fitted to the logs ---------------------------------------------------------------
LAGS = [int(x * 250) for x in (-0.2, -0.1, 0, 0.1, 0.2, 0.3)]
_LP8, _BAND = butter(4, 8, fs=250, output="sos"), butter(2, [0.3, 5], "bandpass", fs=250, output="sos")


def load(n):
    p = ROOT / "logs" / ("flight_%d.csv" % n)
    lines = [l.split(",") for l in p.read_text().splitlines() if l[:2] in ("F,", "I,") and not l.endswith(" end")]
    d = np.array([l[1:] for l in lines[1:]], float)
    c = {k: d[:, i] for i, k in enumerate(lines[0][1:])}
    if c["ms"][1] - c["ms"][0] != 4:
        raise SystemExit("%s: needs a 250 Hz log" % p)
    air = np.flatnonzero(c["thr_us"] > 1420)
    a = slice(air[0] + 375, air[-1] - 250)
    kp = float(re.search(r"kp ([\d.]+) ([\d.]+) ([\d.]+)", p.read_text()).group(3))
    return dict(n=n, u=((c["m1"] - c["m2"] + c["m3"] - c["m4"]) / 4)[a], w=np.radians(c["gz_dps"])[a],
                sp=np.radians(c["sp_z"])[a], rate=np.radians(c["rate_z"])[a], tq=c["tq_y_us"][a], integ=c["int_y_us"][a], kp=kp)


def prepared():
    out = []
    for n in LOGS:
        f = load(n)
        acc = np.gradient(sosfiltfilt(_LP8, f["w"]), 1 / 250)
        out.append(dict(f, ub=sosfiltfilt(_BAND, f["u"]), ab=sosfiltfilt(_BAND, acc), zb=sosfiltfilt(_BAND, f["sp"]),
                        wb=sosfiltfilt(_BAND, f["w"])))
    return out


def fit(data, td):
    """K [rad/s2 per us] and c [1/s] of  dw/dt = K u(t - td) - c w, by instrumental variables.

    The yaw stick (the setpoint) is the instrument: it does not depend on the disturbances that the loop
    feeds back into the motors. Returns K, c and the residual of the moment conditions (0 = perfect).
    """
    nd = int(round(td * 250))
    rows, rhs = [], []
    for f in data:
        ud = np.roll(f["ub"], nd)
        for lag in LAGS:
            z = np.roll(f["zb"], lag)
            rows.append([(z * ud).sum(), (z * f["wb"]).sum()])
            rhs.append((z * f["ab"]).sum())
    rows, rhs = np.array(rows), np.array(rhs)
    sc = np.abs(rows).max(0)
    sol = np.linalg.lstsq(rows / sc, rhs, rcond=None)[0] / sc
    return sol[0], -sol[1], float(np.sum((rhs - rows @ sol) ** 2) / np.sum(rhs ** 2))


def explained(data, k, c, td):
    """Share of the 0.3 to 5 Hz yaw rate that the plant driven by the logged motor command explains."""
    num = den = 0.0
    for f in data:
        t = np.arange(len(f["u"])) / 250
        u = np.roll(f["u"], int(round(td * 250)))
        sim = lsim(([k], [1, c]), u - u.mean(), t)[1]
        wb = sosfiltfilt(_BAND, f["w"])
        num += np.sum((wb - sosfiltfilt(_BAND, sim)) ** 2)
        den += np.sum(wb ** 2)
    return 1 - num / den


def controller_copy(data):
    """Correlation of the logged yaw output (less its integrator and the bias) with kp * (setpoint - rate)."""
    out = []
    for f in data:
        mine = sosfiltfilt(_BAND, 1000 * f["kp"] * (f["sp"] - f["rate"]))
        logged = sosfiltfilt(_BAND, f["tq"] - f["integ"])
        out.append(np.corrcoef(mine, logged)[0, 1])
    return out


# ---- frequency domain ---------------------------------------------------------------------------
S = 1j * W
HN = sosfreqz(NOTCH, worN=W / (2 * np.pi), fs=FS)[1]
HL = sosfreqz(ta.LP50, worN=W / (2 * np.pi), fs=FS)[1]


def loops(plant, k=1.0, td=TD):
    """L(s) broken at the plant input. `full` has the heading loop folded in; `rate` is the inner loop."""
    ku, c = plant
    gp = 1000 * ku * k * np.exp(-S * td) / (S + c)
    pi = KP + KI / S
    return gp * (pi * (A_P * HN / S + HN * HL)), gp * pi * HN * HL


def worst_case(plant):
    out = dict(pm=np.inf, up=np.inf, down=np.inf, ms=0.0)
    for k in (1 - SPREAD, 1, 1 + SPREAD):
        for td in (TD * (1 - SPREAD), TD, TD * (1 + SPREAD)):
            m = margins(loops(plant, k, td)[0], 2)
            out["pm"] = min(out["pm"], min(p for p, _ in m["cross"]))
            out["up"], out["down"], out["ms"] = min(out["up"], m["up"]), min(out["down"], m["down"]), max(out["ms"], m["ms"])
    return out


# ---- time domain --------------------------------------------------------------------------------
def simulate(plant, stick=0.0, move=(0.2, 1.2), dist_us=0.0, t_dist=1.0, length=4.0):
    """Linear heading loop at 1 kHz: reference model, heading P, rate PI, notch and low-pass, plant.

    `stick` is the yaw stick (0..1) during `move`; `dist_us` a steady yaw torque step at `t_dist` (us per
    motor). No limits: this is the linear loop of the margins. Returns time, reference heading, heading
    and body rate (deg, deg, deg/s).
    """
    ku, c = plant
    n, dt, nd = int(length * FS), 1.0 / FS, int(round(TD * FS))
    sos = np.vstack([NOTCH, ta.LP50])
    z = np.zeros((len(sos), 2))
    w = psi = ref = ref_rate = integ = 0.0
    hist = np.zeros(nd + 1)
    out = np.empty((4, n))
    for i in range(n):
        t = i * dt
        cmd = np.radians(MAX_RATE) * stick if move[0] <= t < move[1] else 0.0
        ref_rate += np.clip(cmd - ref_rate, -np.radians(ACCEL) * dt, np.radians(ACCEL) * dt)
        ref += ref_rate * dt
        x = w
        for j, (b0, b1, b2, _, a1, a2) in enumerate(sos):
            y = b0 * x + z[j, 0]
            z[j, 0] = b1 * x - a1 * y + z[j, 1]
            z[j, 1] = b2 * x - a2 * y
            x = y
            if j == len(NOTCH) - 1:
                notched = x
        sp = ref_rate + A_P * (ref - psi)
        e = sp - x
        integ += KI * e * dt
        u = KP * e + integ
        hist[i % (nd + 1)] = u
        d = ku * dist_us if t >= t_dist else 0.0
        out[:, i] = t, np.degrees(ref), np.degrees(psi), np.degrees(w)
        psi += notched * dt
        w += dt * (1000 * ku * hist[(i - nd) % (nd + 1)] - c * w + d)
    return out


def metrics_tracking(r):
    t, ref, psi = r[0], r[1], r[2]
    end = ref[-1]
    after = t > 1.2
    over = max(0.0, psi[after].max() - end)
    outside = np.flatnonzero((np.abs(psi - end) > 1.0) & after)
    return dict(lag=float(np.max(ref - psi)), over=over, settle=float(t[outside[-1]] - 1.2) if len(outside) else 0.0, end=end)


def metrics_dist(r):
    t, psi = r[0], r[2]
    after = t >= 1.0
    peak = float(np.max(np.abs(psi[after])))
    outside = np.flatnonzero((np.abs(psi) > 1.0) & after)
    return dict(peak=peak, back=float(t[outside[-1]] - 1.0) if len(outside) else 0.0, final=float(abs(psi[-1])))


# ---- generated blocks ---------------------------------------------------------------------------
def build():
    data = prepared()
    fits = {td: fit(data, td) for td in (0.0, 0.024, TD, 0.096)}
    best = min(((fit(data, td / 1000)[2], td) for td in range(-24, 121, 8)))
    k, c, res = fits[TD]
    plant = (k, c)
    ev = explained(data, k, c, TD)
    ev0 = explained(data, *fits[0.0][:2], 0.0)
    corr = controller_copy(data)
    full, rate = loops(plant)
    mf, mr, wc = margins(full, 2), margins(rate, 1), worst_case(plant)
    pm_f = min(p for p, _ in mf["cross"])
    f_cross = ", ".join("%.2f Hz" % f for _, f in mf["cross"])
    r_cross = ", ".join("%.2f Hz" % f for _, f in mr["cross"])
    track, dist = simulate(plant, 0.5), simulate(plant, 0.0, dist_us=DIST_US, length=12.0)
    mt, md = metrics_tracking(track), metrics_dist(dist)
    ku = 1000 * k
    g = {}
    g["gains"] = "\n".join([
        "| Gain / filter | Source name | Value | Unit |", "|---|---|---|---|",
        "| Heading loop P | `YAW_ANGLE_P` | %g | rad/s per rad |" % A_P,
        "| Rate P | `kp[2]` | %g | output per rad/s |" % KP,
        "| Rate I | `ki[2]` | %g | output per rad |" % KI,
        "| Rate D | `kd[2]` | %g | not used |" % KD,
        "| Reference acceleration limit | `YAW_REF_ACCEL` | %g | °/s² |" % ACCEL,
        "| Stick rate at full stick | `MAX_YAW_RATE` | %g | °/s |" % MAX_RATE,
        "| Yaw bias slope and knee | `YAW_BIAS_K`, `YAW_BIAS_T0` | %g, %g | on the collective, 1.0 = 1000 µs |" % (BIAS_K, BIAS_T0),
        "| Gyro low-pass, 2nd order | `GYRO_LPF_HZ` | %g | Hz |" % GYRO_HZ,
        "| Sample rate | | %d | Hz |" % FS])
    g["limits"] = "\n".join([
        "| Block | Limit | Value | Source |", "|---|---|---|---|",
        "| Heading correction | ± | %g °/s | `YAW_CORR_MAX` |" % CORR_MAX,
        "| Rate setpoint | ± | %g °/s | `MAX_YAW_RATE` |" % MAX_RATE,
        "| Reference ahead of the drone | ≤ | %g ° | `YAW_LEAD_MAX` |" % LEAD_MAX,
        "| Heading error, beyond which the reference is dragged | ± | %g ° | `YAW_ERR_MAX` |" % ERR_MAX,
        "| Yaw torque, before the bias | ± | %g (%g µs) | `YAW_LIMIT` |" % (LIMIT, 1000 * LIMIT),
        "| Integrator | ± | %g (%g µs) | `I_LIMIT[2]` |" % (I_LIM, 1000 * I_LIM),
        "| Yaw torque under the per-motor cap | margin | %g (%g µs) | `YAW_CAP_MARGIN` |" % (CAP_MARGIN, 1000 * CAP_MARGIN),
        "| Extra torque to hold the heading, stick centred | + | %g (%g µs) | `YAW_HOLD_EXTRA` |" % (HOLD_EXTRA, 1000 * HOLD_EXTRA),
        "| Stick above which the plain limit applies | | %g | `YAW_LIMIT_STICK` |" % LIMIT_STICK])
    rows = ["| T<sub>d</sub> assumed | K [rad/s² per µs] | c [1/s] | Moment residual |", "|---|---|---|---|"]
    for td, (kk, cc, rr) in fits.items():
        rows.append("| %g ms%s | %.4f | %.2f | %.3f |" % (td * 1000, " (used)" if td == TD else "", kk, cc, rr))
    g["fit"] = "\n".join(rows)
    g["model"] = "\n".join([
        "| Parameter | Value | Unit | Source |", "|---|---|---|---|",
        "| K, gain from yaw torque to yaw acceleration | %.4f | rad/s² per µs (= %.1f per unit of output) | fitted, T<sub>d</sub> = %g ms |" % (k, ku, TD * 1000),
        "| c, damping | %.2f | 1/s | fitted, T<sub>d</sub> = %g ms |" % (c, TD * 1000),
        "| T<sub>d</sub>, lag and dead time together | %g | ms | **assumed**: the roll value |" % (TD * 1000)])
    g["check"] = "\n".join([
        "| Check | Result |", "|---|---|",
        "| Best moment residual over T<sub>d</sub> from −24 to 120 ms | %.3f at %d ms |" % best,
        "| 0.3–5 Hz yaw rate explained by the plant driven by the logged motors, T<sub>d</sub> = %g ms | %.0f %% |" % (TD * 1000, 100 * ev),
        "| Same, T<sub>d</sub> = 0 | %.0f %% |" % (100 * ev0),
        "| Logged yaw output less integrator vs. K<sub>p</sub> · (setpoint − rate), correlation per flight | %s |" % ", ".join(
            "%d: %.2f" % (f["n"], r) for f, r in zip(data, corr))])
    g["margins"] = "\n".join([
        "| Quantity | Nominal | Worst, gain and delay each ±%d %% |" % (100 * SPREAD), "|---|---|---|",
        "| Gain crossover of L, heading and rate loop together | %s | |" % f_cross,
        "| Phase margin | %.0f° | %.0f° |" % (pm_f, wc["pm"]),
        "| Gain margin upward (gain may rise by) | %s | %s |" % (fmt_db(mf["up"]), fmt_db(wc["up"])),
        "| Gain margin downward (gain may fall by) | %s | %s |" % (fmt_db(mf["down"]), fmt_db(wc["down"])),
        "| Peak sensitivity Ms = max 1/\\|1+L\\| | %.2f (%.1f dB) | %.2f (%.1f dB) |" % (mf["ms"], 20 * np.log10(mf["ms"]), wc["ms"], 20 * np.log10(wc["ms"])),
        "| Rate loop alone (inner), crossover | %s | |" % r_cross,
        "| Rate loop alone, phase margin | %s | |" % ", ".join("%.0f°" % p for p, _ in mr["cross"]),
        "| Rate loop alone, gain margin up / down | %s / %s | |" % (fmt_db(mr["up"]), fmt_db(mr["down"])),
        "| Heading loop bandwidth A<sub>p</sub> / 2π, and its ratio to the rate loop crossover | %.2f Hz, 1 : %.1f | |" % (
            A_P / (2 * np.pi), mr["cross"][0][1] / (A_P / (2 * np.pi)))])
    g["step"] = "\n".join([
        "| Response of the linear loop | Result |", "|---|---|",
        "| Half-stick turn (%g °/s for 1 s): largest lag of the heading behind the reference | %.1f ° |" % (0.5 * MAX_RATE, mt["lag"]),
        "| Same: overshoot past the final reference | %.1f ° |" % mt["over"],
        "| Same: time to settle within 1° after the stick returns | %.2f s |" % mt["settle"],
        "| Steady yaw torque step of %g µs, stick centred: peak heading error | %.1f ° |" % (DIST_US, md["peak"]),
        "| Same: time back within 1° | %.2f s |" % md["back"],
        "| Same: heading error after %g s | %.2f ° |" % (dist[0][-1], md["final"])])
    g["spec"] = "\n".join([
        "| Requirement | Target | Achieved (model) | Evidence |", "|---|---|---|---|",
        "| Phase margin | ≥ 30° (rule of thumb, proposed) | %.0f° nominal, %.0f° worst | §8, computed |" % (pm_f, wc["pm"]),
        "| Gain margin, upward | ≥ 6 dB (rule of thumb, proposed) | %s nominal, %s worst | §8, computed |" % (fmt_db(mf["up"]), fmt_db(wc["up"])),
        "| Peak sensitivity Ms | ≤ 2 (rule of thumb, proposed) | %.2f nominal, %.2f worst | §8, computed |" % (mf["ms"], wc["ms"]),
        "| Heading lag in a half-stick turn | none set | %.1f ° | §9, simulated, linear |" % mt["lag"],
        "| Overshoot after a turn | none set | %.1f ° (linear); about 35 to 55° after a full-stick turn with the torque limits | §9; `docs/control.md`, model with limits |" % mt["over"],
        "| Heading error to a %g µs steady torque | none set | %.1f ° peak, back in %.2f s | §9, simulated, linear |" % (DIST_US, md["peak"], md["back"]),
        "| Steady heading drift | 0 | the bench drift of the heading estimate was 1.5° in 90 s | `docs/control.md`, measured |"])
    return g, dict(track=track, dist=dist, plant=plant, mt=mt, md=md)


# ---- figures ------------------------------------------------------------------------------------
def figures(r):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = ROOT / "docs" / "loops"
    plant = r["plant"]
    lk.bode(out / "yaw_bode.svg", "Yaw: open loop L, heading and rate loop together (assumed delay)",
            lambda k, td: loops(plant, k, td)[0], 2, (-40, 80), (-330, -60), [-270, -180, -90], TD)
    lk.bode(out / "yaw_bode_rate.svg", "Yaw: inner rate loop alone (assumed delay)",
            lambda k, td: loops(plant, k, td)[1], 1, (-40, 60), (-300, -30), [-270, -180, -90], TD)
    fig, (a, b) = plt.subplots(2, 1, figsize=(8, 6.2))
    t = r["track"]
    a.plot(t[0], t[1], "k--", label="reference heading")
    a.plot(t[0], t[2], "k-", label="heading")
    a.set_ylabel("heading [°]")
    a.set_title("Half-stick turn, linear loop and model")
    a.legend()
    d = r["dist"]
    b.plot(d[0], d[2], "k-")
    b.axhline(0, color="grey", lw=.8)
    b.axvline(1.0, color="grey", ls=":", lw=.9)
    b.set_ylabel("heading error [°]")
    b.set_xlabel("time [s]")
    b.set_title("Steady yaw torque step of %g µs at 1 s, stick centred" % DIST_US)
    for ax in (a, b):
        ax.grid(True, alpha=.3)
    fig.tight_layout()
    lk.save_svg(fig, out / "yaw_step.svg")
    plt.close(fig)


def diagram(r):
    k, c = r["plant"]
    Y, ROW, BACK = 250, 450, 590
    R = BookDiagram.SR
    d = BookDiagram(1860, 1250)
    d.text(40, 45, "Yaw loop", 28, style="normal", weight="bold")

    # stick, reference model, reference heading
    d.text(40, Y - 14, "R(s)", 22)
    d.line([(40, Y), (110, Y)])
    d.block(180, Y, 140, 60, ["accel limit"], 18)
    d.line([(250, Y), (345, Y)])
    d.dot(300, Y)
    d.text(312, Y - 50, "ω_{ref}", 19)
    d.block(380, Y, 70, 70, [("frac", "1", "s")])
    d.line([(415, Y), (480 - R, Y)])
    d.sum(480, Y, left="+", bottom="−")
    d.line([(480 + R, Y), (570, Y)])
    d.block(620, Y, 100, 56, ["A_{p}"])
    d.line([(670, Y), (790 - R, Y)])

    # the reference rate goes straight to the rate setpoint
    d.line([(300, Y), (300, Y - 120), (790, Y - 120), (790, Y - R)])

    # rate loop
    d.sum(790, Y, left="+", top="+", bottom="−")
    d.line([(790 + R, Y), (860, Y)])
    d.text(838, Y - 14, "E(s)", 20, "middle")
    d.block(950, Y, 180, 70, ["K_{p} + ", ("frac", "K_{i}", "s")])
    d.line([(1040, Y), (1090, Y)])
    d.block(1135, Y, 90, 56, ["sat"], 20)
    d.line([(1180, Y), (1250 - R, Y)])
    d.sum(1250, Y, left="+", top="+")

    # yaw bias from the collective
    d.text(1010, Y - 132, "T", 20, "middle")
    d.line([(1010, Y - 120), (1070, Y - 120)])
    d.block(1150, Y - 120, 160, 56, ["K_{b}(T − T_{0})"], 20)
    d.line([(1230, Y - 120), (1250, Y - 120), (1250, Y - R)])
    d.line([(1250 + R, Y), (1380 - R, Y)])
    d.sum(1380, Y, left="+", top="+")
    d.text(1380, Y - 116, "D(s)", 22, "middle")
    d.line([(1380, Y - 98), (1380, Y - R)])
    d.line([(1380 + R, Y), (1470, Y)])
    d.text(1435, Y - 14, "U(s)", 20, "middle")

    # plant, integrator to the heading
    d.block(1520, Y, 100, 70, ["G_{p}(s)"])
    d.line([(1570, Y), (1660, Y)])
    d.dot(1620, Y)
    d.text(1632, 360, "ω(s)", 20)
    d.block(1690, Y, 60, 70, [("frac", "1", "s")])
    d.line([(1720, Y), (1830, Y)])
    d.dot(1780, Y)
    d.text(1815, Y - 14, "Y(s)", 22, "middle")

    # rate feedback: noise sum, H_ω, back to the rate-error sum
    d.line([(1620, Y), (1620, ROW), (1550 + R, ROW)])
    d.sum(1550, ROW, right="+", top="+")
    d.text(1550, ROW - 74, "N(s)", 20, "middle")
    d.line([(1550, ROW - 58), (1550, ROW - R)])
    d.line([(1550 - R, ROW), (1450, ROW)])
    d.block(1375, ROW, 150, 64, ["H_{ω}(s)"])
    d.line([(1300, ROW), (790, ROW), (790, Y + R)])

    # heading feedback through H_ψ
    d.line([(1780, Y), (1780, BACK), (1180, BACK)])
    d.block(1100, BACK, 160, 56, ["H_{ψ}(s)"])
    d.line([(1020, BACK), (480, BACK), (480, Y + R)])

    # parameters, from the source and the fit
    top, sans = 700, "DejaVu Sans, Arial, sans-serif"
    d.text(40, top, "Parameters", 22, style="normal", weight="bold")
    left = [
        ("A_{p} = %g rad/s per rad" % A_P, "YAW_ANGLE_P"),
        ("K_{p} = %g" % KP, "kp[2]"),
        ("K_{i} = %g" % KI, "ki[2]"),
        ("K_{d} = %g (not used)" % KD, "kd[2]"),
        ("a_{ref} = %g °/s²" % ACCEL, "YAW_REF_ACCEL"),
        ("K_{b} = %g, T_{0} = %g" % (BIAS_K, BIAS_T0), "YAW_BIAS_K, YAW_BIAS_T0"),
        ("T = collective, 1.0 = 1000 µs", "thr_us in the log"),
        ("R(s) = yaw stick rate, ±%g °/s" % MAX_RATE, "MAX_YAW_RATE"),
        ("sat = ±%g" % LIMIT, "YAW_LIMIT"),
    ]
    for i, (expr, name) in enumerate(left):
        y = top + 36 + 32 * i
        w = d.text(60, y, expr, 20)
        d.text(60 + w + 14, y, "[%s]" % name, 15, style="normal", fill="#666", family=sans)
    x2 = 800
    right = [
        ("G_{p}(s) = K e^(−s T_{d}) / (s + c)", "(includes the mixer, ESCs, motors, propellers, yaw inertia, drag and the delay)"),
        ("K = %.1f rad/s² per unit of U(s)" % (1000 * k), "[fitted to the logs, §4]"),
        ("c = %.2f 1/s" % c, "[fitted to the logs, §4]"),
        ("T_{d} = %g s" % TD, "[assumed: the roll value, §4]"),
        ("H_{ω}(s) = notch bank × low-pass %g Hz, 2nd order" % GYRO_HZ, "[GYRO_LPF_HZ]"),
        ("H_{ψ}(s) = notch bank", "(the heading integrates the notched gyro alone: no accelerometer, no magnetometer, so it drifts)"),
    ]
    y = top + 36
    for i, (expr, note) in enumerate(right):
        w = d.text(x2, y, expr, 20)
        if len(note) > 60:
            d.text(x2 + 20, y + 22, note, 15, style="normal", fill="#666", family=sans)
            y += 22
        else:
            d.text(x2 + w + 14, y, note, 15, style="normal", fill="#666", family=sans)
        y += 32

    # what the diagram leaves out: limits and feedforwards, in plain words
    top2 = 1060
    d.text(40, top2, "Left out of this diagram: limits and feedforwards (drawn in yaw_reference.svg and yaw_output.svg, §6)", 22, style="normal", weight="bold")
    out_left = [
        ("Heading correction limited to ±%g °/s" % CORR_MAX, "YAW_CORR_MAX"),
        ("Reference may run at most %g ° ahead of the drone" % LEAD_MAX, "YAW_LEAD_MAX"),
        ("Reference dragged along when the error exceeds %g °" % ERR_MAX, "YAW_ERR_MAX"),
        ("Integrator held while saturated (conditional integration)", "yaw_sat, motor_sat"),
    ]
    out_right = [
        ("Stick centred: yaw torque may exceed the limit by %g" % HOLD_EXTRA, "YAW_HOLD_EXTRA"),
        ("Yaw torque kept %g under the per-motor cap" % CAP_MARGIN, "YAW_CAP_MARGIN"),
        ("Collective raised by %g × the yaw P torque, at most %g" % (THRUST_K, THRUST_MAX), "YAW_THRUST_K, YAW_THRUST_MAX"),
    ]
    for x, items in ((60, out_left), (x2, out_right)):
        for i, (text, name) in enumerate(items):
            y = top2 + 36 + 32 * i
            w = d.text(x, y, text, 19, style="normal")
            d.text(x + w + 14, y, "[%s]" % name, 15, style="normal", fill="#666", family=sans)
    return d.save("docs/loops/yaw_blocks.svg")


def note(d, x, y, text, size=19):
    d.text(x, y, text, size, style="normal")


def diagram_reference():
    """The heading reference and the heading correction: what turns the stick into the rate setpoint."""
    Y, R, NL = 250, BookDiagram.SR, 17
    d = BookDiagram(1960, 770)
    d.text(40, 45, "Yaw loop, detail: from the stick to the rate setpoint", 28, style="normal", weight="bold")
    d.text(40, Y - 14, "stick, µs", 20, style="normal")
    d.line([(40, Y), (145, Y)])
    d.block(230, Y, 170, 60, ["dead band ±%d µs" % DEADBAND], NL)
    d.line([(315, Y), (355, Y)])
    d.block(395, Y, 80, 60, ["ω_{max}"], 20)
    d.line([(435, Y), (520, Y)])
    d.text(478, Y - 14, "R(s)", 20, "middle")
    d.block(625, Y, 210, 60, ["rate limit ±%g °/s²" % ACCEL], NL)
    d.line([(730, Y), (800, Y)])
    d.dot(775, Y)
    d.text(790, Y - 45, "ω_{ref}", 19)
    d.block(905, Y, 210, 70, [("frac", "1", "s"), "  lead ≤ %g °" % LEAD_MAX], NL)
    d.line([(1010, Y), (1100 - R, Y)])
    d.text(1036, Y - 14, "Y_{ref}", 19, "middle")
    d.sum(1100, Y, left="+", top="−")
    d.text(1100, Y - 100, "H_{ψ}(s) Y(s)", 20, "middle")
    d.line([(1100, Y - 85), (1100, Y - R)])
    d.line([(1100 + R, Y), (1155, Y)])
    d.block(1215, Y, 120, 60, ["sat ±%g °" % ERR_MAX], NL)
    d.line([(1275, Y), (1355, Y)])
    d.dot(1320, Y)
    d.text(1340, Y - 40, "e_{ψ}", 19)
    d.block(1390, Y, 70, 60, ["A_{p}"], 20)
    d.line([(1425, Y), (1455, Y)])
    d.block(1530, Y, 150, 60, ["sat ±%g °/s" % CORR_MAX], NL)
    d.line([(1605, Y), (1650 - R, Y)])
    d.sum(1650, Y, left="+", top="+")
    d.line([(1650 + R, Y), (1705, Y)])
    d.block(1770, Y, 130, 60, ["sat ±%g °/s" % MAX_RATE], NL)
    d.line([(1835, Y), (1925, Y)])
    d.text(1880, Y - 14, "ω_{sp}", 20, "middle")
    d.line([(775, Y), (775, Y - 150), (1650, Y - 150), (1650, Y - R)])
    d.line([(1320, Y), (1320, Y + 120), (905, Y + 120), (905, Y + 35)])
    d.text(1110, Y + 148, "reference ← ψ + e_{ψ}", 19, "middle")
    d.text(40, 470, "What each block does", 22, style="normal", weight="bold")
    lines = [
        "Dead band: a stick within ±%d µs of centre is zero; outside it the value grows from zero (continuous at the edge) to ±1 at ±500 µs." % DEADBAND,
        "ω_{max} = %g °/s turns the stick into a yaw rate R(s)  [MAX_YAW_RATE]." % MAX_RATE,
        "Rate limit: the reference rate ω_{ref} follows R(s) with at most %g °/s², about what the motors can turn the quad with  [YAW_REF_ACCEL]." % ACCEL,
        "Lead stop: the reference integrates ω_{ref}, but not while it would be more than %g ° ahead of the drone (it may always move back)  [YAW_LEAD_MAX]." % LEAD_MAX,
        "e_{ψ} = reference − heading, the shortest way round; beyond ±%g ° it is clamped and the reference is reset to ψ + e_{ψ}, i.e. dragged along behind  [YAW_ERR_MAX]." % ERR_MAX,
        "A_{p} = %g rad/s per rad turns e_{ψ} into a correction, limited to ±%g °/s  [YAW_ANGLE_P, YAW_CORR_MAX]; the reference rate ω_{ref} is added on top." % (A_P, CORR_MAX),
        "The sum is limited to ±%g °/s: this is the rate setpoint ω_{sp} of the rate loop  [MAX_YAW_RATE]." % MAX_RATE,
        "Below lift-off (collective under %.0f µs) the reference is the current heading and the stick sets the rate directly; none of this acts." % LIFT_OFF_US,
    ]
    for i, t in enumerate(lines):
        note(d, 60, 510 + 30 * i, t)
    return d.save("docs/loops/yaw_reference.svg")


def diagram_output():
    """From the rate PI output to the four motors: limits, bias, cap and thrust compensation."""
    Y, R, NL = 280, BookDiagram.SR, 17
    d = BookDiagram(1700, 760)
    d.text(40, 45, "Yaw loop, detail: from the rate PI to the motors", 28, style="normal", weight="bold")
    d.text(40, Y - 14, "U(s)", 20)
    d.line([(40, Y), (115, Y)])
    d.block(190, Y, 150, 60, ["sat ±%g" % LIMIT], NL)
    d.line([(265, Y), (360 - R, Y)])
    d.sum(360, Y, left="+", top="+")
    d.text(60, 130, "T", 20)
    d.line([(100, 125), (260, 125)])
    d.block(360, 125, 200, 60, ["K_{b}(T − T_{0})"], 20)
    d.line([(360, 155), (360, Y - R)])
    d.text(372, 205, "bias, 0 below T_{0}", 17, style="normal", fill="#666", family=SANS)
    d.line([(360 + R, Y), (500, Y)])
    d.block(630, Y, 260, 70, ["per-motor cap"], 20)
    d.line([(630, 150), (630, Y - 35)])
    d.text(630, 135, "roll and pitch torque, collective, stick", 17, "middle", style="normal", fill="#666", family=SANS)
    d.line([(760, Y), (950, Y)])
    d.dot(810, Y)
    d.text(870, Y - 14, "yaw torque", 18, "middle", style="normal")
    d.block(1060, Y, 220, 70, ["mixer, yaw column"], 19)
    d.line([(1170, Y), (1300, Y)])
    d.text(1330, Y + 7, "m_{1} … m_{4}", 20)
    d.text(1060, Y - 52, "(+  −  +  −)", 18, "middle", style="normal")
    d.line([(810, Y), (810, 430), (950, 430)])
    d.block(1060, 430, 220, 60, ["sat ±%g" % THRUST_MAX], NL)
    d.line([(1060, 400), (1060, Y + 35)])
    d.text(1075, 365, "collective adjust", 18, style="normal")
    d.text(830, 500, "P part = torque − bias − I,", 17, style="normal", fill="#666", family=SANS)
    d.text(830, 522, "× −%g" % THRUST_K, 17, style="normal", fill="#666", family=SANS)
    d.line([(630, Y + 35), (630, 560)], dash="7,5")
    d.text(630, 590, "yaw_sat: holds the integrator of the rate PI", 19, "middle", style="normal")
    d.text(630, 616, "(the sat block sets it too)", 19, "middle", style="normal")
    d.text(40, 670, "Cap and thrust compensation use the collective and the roll and pitch torques of the same cycle.", 19, style="normal")
    d.text(40, 700, "Parameters: K_{b} = %g, T_{0} = %g  [YAW_BIAS_K, YAW_BIAS_T0];  cap margin %g  [YAW_CAP_MARGIN];  "
                    "+%g when |stick| ≤ %g  [YAW_HOLD_EXTRA, YAW_LIMIT_STICK]." % (BIAS_K, BIAS_T0, CAP_MARGIN, HOLD_EXTRA, LIMIT_STICK), 19, style="normal")
    return d.save("docs/loops/yaw_output.svg")


if __name__ == "__main__":
    blocks, res = build()
    page = PAGE.read_text()
    new = render(page, blocks)
    if "--check" in sys.argv:
        if new != page:
            import difflib
            sys.stdout.writelines(difflib.unified_diff(page.splitlines(True), new.splitlines(True), "page", "source"))
            sys.exit("docs/loops/yaw.md no longer matches the source: run scripts/loop_yaw.py")
        print("docs/loops/yaw.md matches the source")
    else:
        PAGE.write_text(new)
        figures(res)
        print("wrote", PAGE, diagram(res), diagram_reference(), diagram_output())
        for name in ("fit", "check", "model", "margins", "step"):
            print(blocks[name], end="\n\n")
