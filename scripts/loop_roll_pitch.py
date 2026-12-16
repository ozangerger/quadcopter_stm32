#!/usr/bin/env python3
"""Roll and pitch attitude loop as an Ogata-style loop page (docs/loops/roll_pitch.md).

Reads the gains, limits and filters from src/controller.c and src/main.c, takes the plant
model from scripts/tune_attitude.py (K and TD, fitted to flights 23, 24 and 30), computes the
open-loop margins and a step response, and fills the generated blocks of the page. It also draws
the block diagram and the two figures.

    scripts/loop_roll_pitch.py            # rewrite the generated blocks, the diagram and the figures
    scripts/loop_roll_pitch.py --check    # exit 1 if the page no longer matches the source

The text of the page is written by hand; only what sits between `<!-- gen:NAME -->` and
`<!-- /gen -->` is generated. Needs numpy, scipy and matplotlib.
"""
import re
import sys
from pathlib import Path

import numpy as np
from scipy.signal import sosfreqz

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tune_attitude as ta
from svgdiagram import ROOT, read
import loopkit as lk
from loopkit import SPREAD, FS, W, BookDiagram, fmt_db, margins, render

PAGE = ROOT / "docs" / "loops" / "roll_pitch.md"
ctrl, main_c, control_md = read("src/controller.c"), read("src/main.c"), read("docs/control.md")


# ---- the source ------------------------------------------------------------------------------
def define(name, text=ctrl):
    return lk.define(name, text)


def gain_block(name):
    return lk.gain_block(name, ctrl)


PREDICTOR_ON = int(define("PREDICTOR_ENABLE", main_c)) == 1
if PREDICTOR_ON:
    raise SystemExit("this page describes the loop with the predictor off; PREDICTOR_ENABLE is 1")
KP, KI, KD, AP = gain_block("FIRST_GAINS")
if not (KP[0] == KP[1] and KI[0] == KI[1] and KD[0] == KD[1]):
    raise SystemExit("roll and pitch gains differ: this page treats them as one loop")
KP, KI, KD = KP[0], KI[0], KD[0]
I_LIM = float(re.search(r"I_LIMIT\[3\]\s*=\s*\{\s*([\d.]+)f", ctrl).group(1))
FF, FF_HZ = define("FF_ANGLE_GAIN"), define("FF_ANGLE_LPF_HZ")
GYRO_HZ, DTERM_HZ = define("GYRO_LPF_HZ"), define("DTERM_LPF_HZ")
MAX_ANGLE = float(re.search(r"MAX_ANGLE\s+\(([\d.]+)f", ctrl).group(1))
MAX_RATE = float(re.search(r"MAX_RP_RATE\s+\(([\d.]+)f", ctrl).group(1))
DEADBAND = int(define("DEADBAND_US"))

# scripts/tune_attitude.py keeps its own copy of these; the page is only right if they agree
for what, mine, theirs in (("FF_ANGLE_GAIN", FF, ta.FF), ("GYRO_LPF_HZ", GYRO_HZ, 50.0),
                           ("DTERM_LPF_HZ", DTERM_HZ, 50.0), ("roll/pitch I limit", I_LIM, 0.05),
                           ("FF_ANGLE_LPF_HZ", FF_HZ, 10.0), ("MAX_RP_RATE rad/s", np.radians(MAX_RATE), 2.618)):
    if abs(mine - theirs) > 1e-3:
        raise SystemExit("src/controller.c %s = %g but scripts/tune_attitude.py has %g" % (what, mine, theirs))
for needle in ("K = %g" % ta.K, "Td = %g ms" % (ta.TD * 1000)):
    if needle not in control_md:
        raise SystemExit("docs/control.md does not state the model value '%s' used by tune_attitude.py" % needle)

KU = 1000 * ta.K                   # rad/s^2 per unit of rate-loop output (1.0 = 1000 us)
S = 1j * W
HN = sosfreqz(ta.NOTCH, worN=W / (2 * np.pi), fs=FS)[1]
HL = sosfreqz(ta.LP50, worN=W / (2 * np.pi), fs=FS)[1]
HD = 1 / (1 + S / (2 * np.pi * DTERM_HZ))


# ---- frequency domain ---------------------------------------------------------------------------
def loops(k=1.0, td=ta.TD):
    """L(s) broken at the plant input. `full` has the angle loop folded in; `rate` is the inner loop."""
    gp = KU * k * np.exp(-S * td) / S
    pi = KP + KI / S
    rate = gp * (pi * HN * HL + KD * S * HD * HN * HL)
    full = gp * (pi * (AP * HN / S + HN * HL) + KD * S * HD * HN * HL)
    return full, rate


def worst_case():
    """Worst values with the model gain and delay each off by +-SPREAD."""
    out = dict(pm=np.inf, up=np.inf, down=np.inf, ms=0.0)
    for k in (1 - SPREAD, 1, 1 + SPREAD):
        for td in (ta.TD * (1 - SPREAD), ta.TD, ta.TD * (1 + SPREAD)):
            m = margins(loops(k, td)[0], 3)
            out["pm"] = min(out["pm"], min(p for p, _ in m["cross"]))
            out["up"], out["down"], out["ms"] = min(out["up"], m["up"]), min(out["down"], m["down"]), max(out["ms"], m["ms"])
    return out


# ---- time domain --------------------------------------------------------------------------------
def step(ff, deg=10.0, t_on=0.2, length=3.0):
    """Angle response to a setpoint step, linear loop with the copy of the controller in tune_attitude."""
    n = int(length * FS)
    asp = np.where(np.arange(n) / FS >= t_on, np.radians(deg), 0.0)
    d = {"asp": asp, "u": np.zeros(n), "w": np.zeros(n), "ang": np.zeros(n)}
    old, ta.FF = ta.FF, ff
    try:
        ang = ta.run(d, ta.K, ta.TD, np.zeros(n), (AP, KP, KI, KD))[1]
    finally:
        ta.FF = old
    t = np.arange(n) / FS - t_on
    y = np.degrees(ang) / deg
    m = t >= 0
    t, y = t[m], y[m]
    r10, r90 = t[np.argmax(y >= 0.1)], t[np.argmax(y >= 0.9)] if (y >= 0.9).any() else np.nan
    outside = np.flatnonzero(np.abs(y - 1) > 0.02)
    return dict(t=t, y=y, rise=r90 - r10, over=max(0.0, 100 * (y.max() - 1)), peak=100 * y.max(), settle=t[outside[-1]] if len(outside) else 0.0,
                final=y[-1], t90=r90)


# ---- generated blocks ---------------------------------------------------------------------------
def over(s):
    return "none (peak %.1f %%)" % s["peak"] if s["over"] == 0 else "%.1f %%" % s["over"]


def build():
    full, rate = loops()
    mf, mr = margins(full, 3), margins(rate, 2)
    wc = worst_case()
    s_ff, s_no = step(FF), step(0.0)
    pm_f = min(p for p, _ in mf["cross"])
    f_cross = ", ".join("%.2f Hz" % f for _, f in mf["cross"])
    r_cross = ", ".join("%.2f Hz" % f for _, f in mr["cross"])
    g = {}
    g["gains"] = "\n".join([
        "| Gain / filter | Source name | Value | Unit |", "|---|---|---|---|",
        "| Angle loop P | `angle_p` | %g | rad/s per rad |" % AP,
        "| Rate P | `kp` | %g | output per rad/s |" % KP,
        "| Rate I | `ki` | %g | output per rad |" % KI,
        "| Rate D (on the measured rate) | `kd` | %g | output per rad/s² |" % KD,
        "| Feedforward gain | `FF_ANGLE_GAIN` | %g | on d(angle setpoint)/dt |" % FF,
        "| Feedforward low-pass | `FF_ANGLE_LPF_HZ` | %g | Hz |" % FF_HZ,
        "| Gyro low-pass, 2nd order | `GYRO_LPF_HZ` | %g | Hz |" % GYRO_HZ,
        "| D-term low-pass, 1st order | `DTERM_LPF_HZ` | %g | Hz |" % DTERM_HZ,
        "| Sample rate | | %d | Hz |" % FS])
    g["limits"] = "\n".join([
        "| Block | Limit | Value | Source |", "|---|---|---|---|",
        "| Stick dead band | ± | %d µs around centre | `DEADBAND_US` |" % DEADBAND,
        "| Angle setpoint | ± | %g ° | `MAX_ANGLE` |" % MAX_ANGLE,
        "| Rate setpoint (clamp after the angle loop and feedforward) | ± | %g °/s | `MAX_RP_RATE` |" % MAX_RATE,
        "| Integrator | ± | %g (%g µs) | `I_LIMIT[0..1]` |" % (I_LIM, 1000 * I_LIM),
        "| Motor commands | idle, ceiling | 0.15, 0.70 | `CTRL_IDLE`, `CTRL_MOTOR_MAX` (mixer) |"])
    g["model"] = "\n".join([
        "| Parameter | Value | Unit | Source |", "|---|---|---|---|",
        "| K, gain from motor differential to body acceleration | %g | rad/s² per µs (= %g per unit of output) | `tune_attitude.K` |" % (ta.K, KU),
        "| T<sub>d</sub>, motor lag and dead time together | %g | ms | `tune_attitude.TD` |" % (ta.TD * 1000)])
    g["margins"] = "\n".join([
        "| Quantity | Nominal | Worst, gain and delay each ±%d %% |" % (100 * SPREAD), "|---|---|---|",
        "| Gain crossover of L, angle and rate loop together | %s | |" % f_cross,
        "| Phase margin | %.0f° | %.0f° |" % (pm_f, wc["pm"]),
        "| Gain margin upward (gain may rise by) | %s | %s |" % (fmt_db(mf["up"]), fmt_db(wc["up"])),
        "| Gain margin downward (gain may fall by) | %s | %s |" % (fmt_db(mf["down"]), fmt_db(wc["down"])),
        "| Peak sensitivity Ms = max 1/\\|1+L\\| | %.2f (%.1f dB) | %.2f (%.1f dB) |" % (mf["ms"], 20 * np.log10(mf["ms"]), wc["ms"], 20 * np.log10(wc["ms"])),
        "| Rate loop alone (inner), crossover | %s | |" % r_cross,
        "| Rate loop alone, phase margin | %s | |" % ", ".join("%.0f°" % p for p, _ in mr["cross"]),
        "| Rate loop alone, gain margin up / down | %s / %s | |" % (fmt_db(mr["up"]), fmt_db(mr["down"]))])
    g["step"] = "\n".join([
        "| 10° setpoint step | Time to 90 % | Rise 10–90 % | Overshoot | Settling (2 %) |", "|---|---|---|---|---|",
        "| With feedforward (as flown, FF = %g) | %.2f s | %.2f s | %s | %.2f s |" % (FF, s_ff["t90"], s_ff["rise"], over(s_ff), s_ff["settle"]),
        "| Feedback only (FF = 0) | %.2f s | %.2f s | %s | %.2f s |" % (s_no["t90"], s_no["rise"], over(s_no), s_no["settle"])])
    g["spec"] = "\n".join([
        "| Requirement | Target | Achieved (model) | Evidence |", "|---|---|---|---|",
        "| Phase margin | ≥ 30° (rule of thumb, proposed) | %.0f° nominal, %.0f° worst | §8, computed |" % (pm_f, wc["pm"]),
        "| Gain margin, upward | ≥ 6 dB (rule of thumb, proposed) | %s nominal, %s worst | §8, computed |" % (fmt_db(mf["up"]), fmt_db(wc["up"])),
        "| Peak sensitivity Ms | ≤ 2 (rule of thumb, proposed) | %.2f nominal, %.2f worst | §8, computed |" % (mf["ms"], wc["ms"]),
        "| Rise time 10–90 %% | none set | %.2f s | §9, simulated |" % s_ff["rise"],
        "| Overshoot | none set | %s | §9, simulated; flight 42 went 1.1° past a 14.5° move at FF 0.6 |" % over(s_ff),
        "| Settling time (2 %%) | none set | %.2f s | §9, simulated |" % s_ff["settle"],
        "| Steady-state error to a step | 0 | %.1f %% of the step left after %.0f s | §9, simulated (integrator) |" % (100 * abs(1 - s_ff["final"]), s_ff["t"][-1]),
        "| Command noise above 20 Hz | none set | 4.7 µs rms (flight 43) | `docs/control.md`, measured |"])
    return g, dict(mf=mf, mr=mr, wc=wc, s_ff=s_ff, s_no=s_no, full=full, rate=rate)


# ---- figures and diagram ------------------------------------------------------------------------
def figures(r):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    out = ROOT / "docs" / "loops"
    out.mkdir(exist_ok=True)
    lk.bode(out / "roll_pitch_bode.svg", "Roll or pitch: open loop L, angle and rate loop together",
         lambda k, td: loops(k, td)[0], 3, (-40, 100), (-420, -90), [-360, -270, -180, -90], ta.TD)
    lk.bode(out / "roll_pitch_bode_rate.svg", "Roll or pitch: inner rate loop alone",
         lambda k, td: loops(k, td)[1], 2, (-40, 80), (-300, -60), [-270, -180, -90], ta.TD)
    fig, ax = plt.subplots(figsize=(8, 3.8))
    ax.plot(r["s_ff"]["t"], r["s_ff"]["y"] * 10, "k-", label="with feedforward (as flown)")
    ax.plot(r["s_no"]["t"], r["s_no"]["y"] * 10, "C0--", label="feedback only")
    ax.axhline(10, color="grey", lw=.8)
    ax.set_xlabel("time after the step [s]")
    ax.set_ylabel("angle [°]")
    ax.set_title("Angle response to a 10° setpoint step, model and controller copy")
    ax.legend()
    ax.grid(True, alpha=.3)
    fig.tight_layout()
    lk.save_svg(fig, out / "roll_pitch_step.svg")
    plt.close(fig)


def diagram():
    Y, ROW, BACK = 250, 450, 640
    R = BookDiagram.SR
    d = BookDiagram(1700, 1240)
    d.text(40, 45, "Roll and pitch loop", 28, style="normal", weight="bold")

    # reference, angle error, angle P
    d.text(40, Y - 14, "R(s)", 22)
    d.line([(40, Y), (130 - R, Y)])
    d.sum(130, Y, left="+", bottom="−")
    d.line([(130 + R, Y), (220, Y)])
    d.dot(190, Y)
    d.block(270, Y, 100, 56, ["A_{p}"])
    d.line([(320, Y), (680 - R, Y)])

    # stick feedforward
    d.line([(190, Y), (190, Y - 120), (350, Y - 120)])
    d.block(450, Y - 120, 200, 70, [("frac", "K_{ff} s", "1 + s/ω_{ff}")])
    d.line([(550, Y - 120), (680, Y - 120), (680, Y - R)])

    # rate loop
    d.sum(680, Y, left="+", top="+", bottom="−")
    d.line([(680 + R, Y), (780, Y)])
    d.text(740, Y - 14, "E(s)", 20, "middle")
    d.block(875, Y, 190, 70, ["K_{p} + ", ("frac", "K_{i}", "s")])
    d.line([(970, Y), (1030 - R, Y)])
    d.sum(1030, Y, left="+", bottom="−")
    d.line([(1030 + R, Y), (1130 - R, Y)])
    d.sum(1130, Y, left="+", top="+")
    d.text(1130, Y - 116, "D(s)", 22, "middle")
    d.line([(1130, Y - 98), (1130, Y - R)])
    d.line([(1130 + R, Y), (1220, Y)])
    d.text(1185, Y - 14, "U(s)", 20, "middle")

    # plant, integrator to the angle
    d.block(1270, Y, 100, 70, ["G_{p}(s)"])
    d.line([(1320, Y), (1440, Y)])
    d.dot(1400, Y)
    d.text(1412, 360, "ω(s)", 20)
    d.block(1475, Y, 70, 70, [("frac", "1", "s")])
    d.line([(1510, Y), (1660, Y)])
    d.dot(1560, Y)
    d.text(1625, Y - 14, "Y(s)", 22, "middle")

    # rate feedback: noise sum, H_ω, back to the rate-error sum; hop over the D branch at x = 1030
    d.line([(1400, Y), (1400, ROW), (1330 + R, ROW)])
    d.sum(1330, ROW, right="+", top="+")
    d.text(1330, ROW - 74, "N(s)", 20, "middle")
    d.line([(1330, ROW - 58), (1330, ROW - R)])
    d.line([(1330 - R, ROW), (1250, ROW)])
    d.block(1175, ROW, 150, 64, ["H_{ω}(s)"])
    d.add('<path d="M1100,%d H1040 a10,10 0 0 0 -20,0 H680 V%d" fill="none" stroke="#000" stroke-width="2.2" '
          'marker-end="url(#a)"/>' % (ROW, Y + R))

    # D term: from the filtered rate, through D, to the torque sum
    d.dot(720, ROW)
    d.line([(720, ROW), (720, 540), (760, 540)])
    d.block(875, 540, 230, 80, [("frac", "K_{d} s", "1 + s/ω_{d}")])
    d.line([(990, 540), (1030, 540), (1030, Y + R)])

    # angle feedback through H_θ
    d.line([(1560, Y), (1560, BACK), (970, BACK)])
    d.block(900, BACK, 140, 56, ["H_{θ}(s)"])
    d.line([(830, BACK), (130, BACK), (130, Y + R)])

    # parameters, from the source
    top = 740
    d.text(40, top, "Parameters", 22, style="normal", weight="bold")
    sans = "DejaVu Sans, Arial, sans-serif"
    lines = [
        ("A_{p} = %g rad/s per rad" % AP, "angle_p"),
        ("K_{p} = %g" % KP, "kp"),
        ("K_{i} = %g" % KI, "ki"),
        ("K_{d} = %g" % KD, "kd"),
        ("K_{ff} = %g" % FF, "FF_ANGLE_GAIN"),
        ("ω_{ff} = 2π · %g rad/s" % FF_HZ, "FF_ANGLE_LPF_HZ"),
        ("ω_{d} = 2π · %g rad/s" % DTERM_HZ, "DTERM_LPF_HZ"),
    ]
    for i, (expr, name) in enumerate(lines):
        y = top + 36 + 32 * i
        w = d.text(60, y, expr, 20)
        d.text(60 + w + 14, y, "[%s]" % name, 15, style="normal", fill="#666", family=sans)
    x2 = 760
    plant = [
        ("G_{p}(s) = K e^(−s T_{d}) / s", "(includes the mixer, ESCs, motors, propellers, frame inertia and the delay)"),
        ("K = %g rad/s² per unit of U(s)" % KU, "[tune_attitude.K = %g rad/s² per µs]" % ta.K),
        ("T_{d} = %g s" % ta.TD, "[tune_attitude.TD]"),
        ("H_{ω}(s) = notch bank × low-pass %g Hz, 2nd order" % GYRO_HZ, "[GYRO_LPF_HZ]"),
        ("H_{θ}(s) = notch bank", "(the attitude estimate integrates the notched gyro; its accelerometer correction is not modelled)"),
    ]
    y = top + 36
    for i, (expr, note) in enumerate(plant):
        w = d.text(x2, y, expr, 20)
        if len(note) > 60:
            d.text(x2 + 20, y + 22, note, 15, style="normal", fill="#666", family=sans)
            y += 22
        else:
            d.text(x2 + w + 14, y, note, 15, style="normal", fill="#666", family=sans)
        y += 32

    # what the diagram leaves out
    top2 = 1040
    d.text(40, top2, "Left out of this diagram: input shaping and limits (§6)", 22, style="normal", weight="bold")
    left = [
        ("R(s) = stick × %g °, after a dead band of ±%d µs" % (MAX_ANGLE, DEADBAND), "MAX_ANGLE, DEADBAND_US"),
        ("Rate setpoint (angle P + feedforward) limited to ±%g °/s" % MAX_RATE, "MAX_RP_RATE"),
    ]
    right = [
        ("Integrator limited to ±%g, held while a motor it feeds is saturated" % I_LIM, "I_LIMIT, motor_sat"),
        ("Motor commands limited to 0.15 … 0.70", "CTRL_IDLE, CTRL_MOTOR_MAX"),
    ]
    for i, (text, name) in enumerate(left + right):
        y = top2 + 36 + 32 * i
        w = d.text(60, y, text, 19, style="normal")
        d.text(60 + w + 14, y, "[%s]" % name, 15, style="normal", fill="#666", family=sans)
    return d.save("docs/loops/roll_pitch_blocks.svg")


# ---- the page -----------------------------------------------------------------------------------
if __name__ == "__main__":
    blocks, res = build()
    page = PAGE.read_text()
    new = render(page, blocks)
    if "--check" in sys.argv:
        if new != page:
            import difflib
            sys.stdout.writelines(difflib.unified_diff(page.splitlines(True), new.splitlines(True), "page", "source"))
            sys.exit("docs/loops/roll_pitch.md no longer matches the source: run scripts/loop_roll_pitch.py")
        print("docs/loops/roll_pitch.md matches the source")
    else:
        PAGE.write_text(new)
        figures(res)
        print("wrote", PAGE, "and", diagram())
        print(blocks["margins"], blocks["step"], sep="\n\n")
