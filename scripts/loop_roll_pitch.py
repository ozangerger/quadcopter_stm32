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
from xml.sax.saxutils import escape

sys.path.insert(0, str(Path(__file__).resolve().parent))
import tune_attitude as ta
from svgdiagram import ROOT, RED, CYAN, YEL, WHITE, GREY, Diagram, read

PAGE = ROOT / "docs" / "loops" / "roll_pitch.md"
SPREAD = 0.30                      # gain and delay off by this much, each way
ctrl, main_c, control_md = read("src/controller.c"), read("src/main.c"), read("docs/control.md")


# ---- the source ------------------------------------------------------------------------------
def define(name, text=ctrl):
    m = re.search(r"#define\s+%s\s+\(?\s*(-?[\d.]+)f?\b" % name, text)
    if not m:
        raise SystemExit("not found in source: " + name)
    return float(m.group(1))


def gain_block(name):
    body = re.search(r"%s\s*=\s*\{(.*?)\n\};" % name, ctrl, re.S).group(1)

    def triple(field):
        t = re.search(r"\.%s\s*=\s*\{([^}]*)\}" % field, body).group(1)
        return [float(v.strip().rstrip("f")) for v in t.split(",")]

    return triple("kp"), triple("ki"), triple("kd"), float(re.search(r"\.angle_p\s*=\s*([\d.]+)f", body).group(1))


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
FS = 1000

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
W = np.logspace(-1, np.log10(1500), 4000)      # rad/s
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


def margins(L, low_slope):
    """Crossovers, phase margin, gain margins and Ms of one open-loop response.

    `low_slope` is the number of integrators at low frequency, which fixes the phase there
    (-90 degrees each). The loop is conditionally stable: it has a gain margin downward as well.
    """
    mag = np.abs(L)
    ph = np.unwrap(np.angle(L))
    ph -= 2 * np.pi * np.round((ph[0] + low_slope * np.pi / 2) / (2 * np.pi))
    cross = np.flatnonzero(np.diff(np.sign(mag - 1)))
    pm = [(np.degrees(ph[i]) + 180, W[i] / (2 * np.pi)) for i in cross]
    sheet = np.floor((ph + np.pi) / (2 * np.pi))
    half = np.flatnonzero(np.diff(sheet))
    up = [-20 * np.log10(mag[i]) for i in half if mag[i] < 1]
    down = [20 * np.log10(mag[i]) for i in half if mag[i] > 1]
    return dict(cross=pm, up=min(up) if up else np.inf, down=min(down) if down else np.inf,
                ms=float(np.max(1 / np.abs(1 + L))), ph=ph)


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
def fmt_db(v):
    return "no limit" if np.isinf(v) else "%.1f dB" % v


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
    f = W / (2 * np.pi)
    fig, (a, b) = plt.subplots(2, 1, figsize=(8, 6.4), sharex=True)
    for k, td, style, lab in ((1, ta.TD, "k-", "nominal"), (1 - SPREAD, ta.TD * (1 + SPREAD), "C3--", "gain −30 %, delay +30 %"),
                              (1 + SPREAD, ta.TD * (1 + SPREAD), "C0--", "gain +30 %, delay +30 %")):
        L = loops(k, td)[0]
        m = margins(L, 3)
        a.semilogx(f, 20 * np.log10(np.abs(L)), style, label=lab)
        b.semilogx(f, np.degrees(m["ph"]), style)
    a.axhline(0, color="grey", lw=.8)
    b.axhline(-180, color="grey", lw=.8)
    a.set_xlim(0.02, 100)
    a.set_ylim(-40, 100)
    b.set_ylim(-420, -90)
    b.set_yticks([-360, -270, -180, -90])
    a.set_ylabel("|L(jω)| [dB]")
    b.set_ylabel("phase [°]")
    b.set_xlabel("frequency [Hz]")
    a.set_title("Roll or pitch, open loop L at the plant input")
    a.legend()
    for ax in (a, b):
        ax.grid(True, which="both", alpha=.3)
    fig.tight_layout()
    fig.savefig(out / "roll_pitch_bode.svg")
    plt.close(fig)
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
    fig.savefig(out / "roll_pitch_step.svg")
    plt.close(fig)


class SubDiagram(Diagram):
    """Diagram whose text takes real subscripts: `G_{p}` is a G with a small, lowered p.

    Only the `_{...}` form counts, so source names such as `angle_sp` are left alone.
    """
    SUB = re.compile(r"_\{([^}]*)\}")

    def text(self, x, y, s, size=18, fill=WHITE, anchor="middle", weight="normal"):
        if "_{" not in s:
            return super().text(x, y, s, size, fill, anchor, weight)
        drop, parts, pos = round(size * 0.28, 1), [], 0
        for m in self.SUB.finditer(s):
            parts.append(escape(s[pos:m.start()]))
            nxt = self.SUB.search(s, m.end())
            end = nxt.start() if nxt else len(s)
            parts.append('<tspan dy="%g" font-size="%d">%s</tspan><tspan dy="%g">%s</tspan>'
                         % (drop, round(size * 0.72), escape(m.group(1)), -drop, escape(s[m.end():end])))
            pos = end
        self.add('<text x="%g" y="%g" font-size="%d" fill="%s" text-anchor="%s" font-weight="%s">%s</text>'
                 % (x, y, size, fill, anchor, weight, "".join(parts)))


def diagram():
    d = SubDiagram(1760, 720, "Roll and pitch loop",
                "One axis, linear model. Names in [ ] are source variables.")
    Y = 280
    # reference and angle error
    d.text(24, Y - 38, "R(s)", 20, anchor="start", weight="bold")
    d.text(24, Y - 16, "[angle_sp]", 15, YEL, anchor="start")
    d.line([(24, Y), (110, Y)])
    d.node(130, Y)
    d.text(98, Y + 26, "+", 20)
    d.text(152, Y + 40, "−", 22)
    d.line([(150, Y), (215, Y)])
    d.dot(180, Y, CYAN)
    d.box(215, Y - 40, 120, 80, "Angle", ["P = %g" % AP])
    # feedforward
    d.line([(180, Y), (180, 130), (330, 130)], CYAN, width=3.2, arrow=False)
    d.box(330, 100, 270, 60, "Feedforward", ["%g · s/(1 + s/(2π·%g))" % (FF, FF_HZ)], stroke=CYAN)
    d.line([(600, 130), (680, 130), (680, Y - 20)], CYAN, width=3.2)
    # rate setpoint sum
    d.line([(335, Y), (660, Y)])
    d.node(680, Y)
    d.text(656, Y - 26, "+", 20)
    d.text(704, Y - 26, "+", 20, CYAN)
    d.text(702, Y + 42, "−", 22)
    d.line([(700, Y), (760, Y)])
    d.text(730, Y - 12, "E(s)", 17, YEL)
    # PI and D
    d.box(760, Y - 40, 190, 80, "Rate PI", ["%g + %g/s" % (KP, KI)])
    d.line([(950, Y), (1010, Y)])
    d.node(1030, Y)
    d.text(1008, Y - 26, "+", 20)
    d.text(1054, Y + 40, "−", 22)
    d.line([(1050, Y), (1110, Y)])
    d.node(1130, Y)
    d.text(1108, Y - 26, "+", 20)
    d.text(1152, Y - 30, "+", 20)
    d.text(1130, Y - 118, "D(s) load disturbance", 16, YEL)
    d.line([(1130, Y - 100), (1130, Y - 20)])
    d.line([(1150, Y), (1200, Y)])
    d.text(1175, Y - 12, "U(s)", 17, YEL)
    # plant
    d.box(1200, Y - 45, 250, 90, "Plant G_{p}(s)", ["%g · e^(−s·%g) / s" % (KU, ta.TD)])
    d.line([(1450, Y), (1520, Y)])
    d.dot(1490, Y)
    d.box(1520, Y - 30, 70, 60, "1/s", [])
    d.line([(1590, Y), (1690, Y)])
    d.text(1655, Y - 38, "Y(s)", 20, weight="bold")
    d.text(1655, Y - 16, "[angle]", 15, YEL)
    # rate feedback: take-off after the plant, noise sum, filter, back to the rate-setpoint sum
    d.line([(1490, Y), (1490, 480), (1350, 480)])
    d.text(1500, 455, "ω(s) [rate]", 15, YEL, anchor="start")
    d.node(1330, 480)
    d.text(1312, 452, "+", 18)
    d.text(1364, 470, "+", 18)
    d.text(1330, 412, "N(s) [gyro noise]", 15, YEL)
    d.line([(1330, 420), (1330, 460)], width=1.8)
    d.line([(1310, 480), (1270, 480)])
    d.box(1070, 440, 200, 80, "H_{ω}(s)", ["notch bank ×", "low-pass %g Hz" % GYRO_HZ])
    d.line([(1070, 480), (680, 480), (680, Y + 20)])
    for i, line in enumerate(["Note: the gyro notch bank is shared by two paths.",
                              "Rate loop: notch bank × low-pass %g Hz = H_{ω}(s)." % GYRO_HZ,
                              "Angle: the attitude estimate integrates the notched",
                              "gyro (H_{θ}(s) = notch bank, no low-pass) and adds an",
                              "accelerometer correction that is not modelled."]):
        d.text(1070, 548 + 20 * i, line, 15, GREY, anchor="start", weight="bold" if i == 0 else "normal")
    # D term: from the filtered rate, through D, to the torque sum (subtracts)
    d.dot(720, 480)
    d.line([(720, 480), (720, 575), (740, 575)])
    d.box(740, 535, 270, 80, "D", ["%g · s/(1 + s/(2π·%g))" % (KD, DTERM_HZ), "on the measured rate"])
    d.line([(1010, 575), (1030, 575), (1030, Y + 20)])
    # angle feedback: the attitude estimate integrates the notched rate
    d.dot(1620, Y)
    d.line([(1620, Y), (1620, 650), (130, 650), (130, Y + 20)])
    d.text(1610, 676, "angle estimate, H_{θ}(s): see note", 15, YEL, anchor="end")
    d.text(40, 706, "G_{p}: motor differential to body rate. Includes the mixer, ESCs, motors, propellers, frame inertia and the delay.",
           15, GREY, anchor="start")
    return d.save("docs/loops/roll_pitch_blocks.svg")


# ---- the page -----------------------------------------------------------------------------------
GEN = re.compile(r"(<!-- gen:(\w+) -->)\n(.*?)\n?(<!-- /gen -->)", re.S)


def render(text, blocks):
    missing = [n for n in blocks if "<!-- gen:%s -->" % n not in text]
    if missing:
        raise SystemExit("page has no block for: " + ", ".join(missing))
    return GEN.sub(lambda m: m.group(1) + "\n" + blocks[m.group(2)] + "\n" + m.group(4) if m.group(2) in blocks else m.group(0), text)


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
