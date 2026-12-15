#!/usr/bin/env python3
"""Draw the roll and pitch attitude loops as docs/attitude_loops.svg.

Every number on the drawing is read from src/controller.c and src/main.c, so it
cannot go out of date without the next run showing it. Run from anywhere:

    python3 scripts/gen_attitude_diagram.py
"""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ctrl = (ROOT / "src" / "controller.c").read_text()
main = (ROOT / "src" / "main.c").read_text()


def define(name, text=ctrl):
    m = re.search(r"#define\s+%s\s+\(?\s*([-\d.]+)f?\b" % name, text)
    if not m:
        raise SystemExit("not found in source: " + name)
    return float(m.group(1))


def gains(block):
    m = re.search(r"%s\s*=\s*\{(.*?)\n\};" % block, ctrl, re.S)
    if not m:
        raise SystemExit("gain block not found: " + block)
    body = m.group(1)

    def triple(field):
        t = re.search(r"\.%s\s*=\s*\{([^}]*)\}" % field, body).group(1)
        return [float(v.strip().rstrip("f")) for v in t.split(",")]

    ap = float(re.search(r"\.angle_p\s*=\s*([\d.]+)f", body).group(1))
    return triple("kp"), triple("ki"), triple("kd"), ap


predictor_on = int(define("PREDICTOR_ENABLE", main)) == 1
kp, ki, kd, angle_p = gains("PRED_GAINS" if predictor_on else "FIRST_GAINS")
i_limit = define("PRED_I_LIMIT") if predictor_on else float(
    re.search(r"I_LIMIT\[3\]\s*=\s*\{\s*([\d.]+)f", ctrl).group(1))
ff_gain = define("FF_ANGLE_GAIN")
ff_hz = define("FF_ANGLE_LPF_HZ")
gyro_hz = define("GYRO_LPF_HZ")
dterm_hz = define("DTERM_LPF_HZ")
max_angle = float(re.search(r"MAX_ANGLE\s+\(([\d.]+)f", ctrl).group(1))
max_rate = float(re.search(r"MAX_RP_RATE\s+\(([\d.]+)f", ctrl).group(1))
deadband = int(define("DEADBAND_US"))
pred_steps = int(re.search(r"CTRL_PRED_STEPS\s+(\d+)", (ROOT / "src" / "controller.h").read_text()).group(1))
yaw_kp, yaw_ki, yaw_kd = kp[2], ki[2], kd[2]
yaw_limit = float(re.search(r"I_LIMIT\[3\]\s*=\s*\{[^}]*,\s*([\d.]+)f\s*\}", ctrl).group(1))


def g(v):
    return ("%g" % v)


W, H = 1740, 760
RED, CYAN, YEL, WHITE, GREY = "#ff5247", "#7fd4ff", "#ffd75f", "#f2f2f2", "#a8a8a8"
out = []


def add(s):
    out.append(s)


def text(x, y, s, size=18, fill=WHITE, anchor="middle", weight="normal"):
    add('<text x="%g" y="%g" font-size="%d" fill="%s" text-anchor="%s" font-weight="%s">%s</text>'
        % (x, y, size, fill, anchor, weight, s))


def box(x, y, w, h, title, lines=(), stroke=RED, dash=False):
    add('<rect x="%g" y="%g" width="%g" height="%g" rx="6" fill="#000" stroke="%s" stroke-width="2.5"%s/>'
        % (x, y, w, h, stroke, ' stroke-dasharray="9 6"' if dash else ""))
    n = len(lines)
    top = y + h / 2 - (22 + 24 * n + 4) / 2        # the title and lines are centred in the box
    text(x + w / 2, top + 18, title, 22, stroke, weight="bold")
    for i, line in enumerate(lines):
        text(x + w / 2, top + 44 + i * 24, line, 18, GREY if dash else WHITE)


def node(cx, cy):
    add('<circle cx="%g" cy="%g" r="20" fill="#000" stroke="%s" stroke-width="2.2"/>' % (cx, cy, WHITE))
    text(cx, cy + 7, "Σ", 22)


def dot(x, y, color=WHITE):
    add('<circle cx="%g" cy="%g" r="5" fill="%s"/>' % (x, y, color))


def line(pts, color=WHITE, dash=False, width=2.2, arrow=True):
    marker = {WHITE: "w", CYAN: "c", GREY: "g", YEL: "y", RED: "r"}[color]
    add('<polyline points="%s" fill="none" stroke="%s" stroke-width="%g"%s%s/>'
        % (" ".join("%g,%g" % p for p in pts), color, width,
           ' stroke-dasharray="9 6"' if dash else "",
           ' marker-end="url(#%s)"' % marker if arrow else ""))


add('<svg xml:space="preserve" xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
    'font-family="DejaVu Sans, Arial, sans-serif"><defs>' % (W, H, W, H))
for mid, col in (("w", WHITE), ("c", CYAN), ("g", GREY), ("y", YEL), ("r", RED)):
    add('<marker id="%s" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="13" markerHeight="13" '
        'markerUnits="userSpaceOnUse" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="%s"/></marker>' % (mid, col))
add('</defs><rect width="100%" height="100%" fill="#000"/>')
text(40, 45, "ROLL AND PITCH ATTITUDE LOOPS (%s)" % ("predictor ON" if predictor_on else "as flown: predictor off"),
     28, anchor="start", weight="bold")
text(40, 75, "Same structure for both axes. Numbers are read from src/controller.c by scripts/gen_attitude_diagram.py.",
     18, GREY, anchor="start")

CY = 330  # main signal row

# stick -> angle setpoint
box(40, CY - 50, 200, 100, "Stick to angle", ["deadband ±%d µs" % deadband, "× %g° full stick" % max_angle])
line([(240, CY), (330, CY)])
text(285, CY + 28, "θ sp [rad]", 16, YEL)

# sum: angle error
node(350, CY)
text(330, CY - 26, "+", 20)
text(372, CY + 40, "−", 22)
line([(370, CY), (440, CY)])
text(405, CY - 10, "error", 16, YEL)

# angle P
box(440, CY - 45, 170, 90, "Angle P", ["%s × error" % g(angle_p)])
line([(610, CY), (680, CY)])

# sum: rate setpoint (the stick feed-forward joins here)
node(700, CY)
text(676, CY - 26, "+", 20)
text(724, CY - 26, "+", 20, CYAN)
line([(720, CY), (790, CY)])

# clamp
box(790, CY - 45, 140, 90, "Clamp", ["±%g °/s" % max_rate])
line([(930, CY), (1040, CY)])
text(985, CY + 28, "rate sp [rad/s]", 16, YEL)

# stick feed-forward (cyan): taps the angle setpoint and joins the rate setpoint
line([(290, CY), (290, 160), (440, 160)], CYAN, width=3.2, arrow=False)
dot(290, CY, CYAN)
box(440, 120, 360, 80, "Stick feed-forward", ["%s × d(θ sp)/dt, %g Hz low-pass" % (g(ff_gain), ff_hz)], stroke=CYAN)
line([(700, 200), (700, CY - 20)], CYAN, width=3.2)
text(440, 105, "a stick move does not wait for an angle error to build up", 16, CYAN, anchor="start")

# sum: rate error
node(1060, CY)
text(1040, CY - 26, "+", 20)
text(1082, CY + 40, "−", 22)
line([(1080, CY), (1140, CY)])
dot(1110, CY)
line([(1110, CY), (1110, 235), (1140, 235)])

# rate PID: P and I act on the error, D on the measured rate
box(1140, 200, 230, 70, "P", ["%s × error" % g(kp[0])])
box(1140, 290, 230, 80, "I", ["%s, limit ±%s" % (g(ki[0]), g(i_limit)), "frozen at motor limit"])
box(1140, 390, 230, 80, "D on rate", ["%s × d(rate)/dt," % g(kd[0]), "%g Hz low-pass" % dterm_hz])

# torque sum
node(1450, CY)
line([(1370, 235), (1450, 235), (1450, CY - 20)])
line([(1370, CY), (1430, CY)])
line([(1370, 430), (1450, 430), (1450, CY + 20)])
text(1472, CY + 40, "−", 22)
line([(1470, CY), (1540, CY)])
text(1505, CY - 12, "τ [1]", 16, YEL)
box(1540, CY - 50, 150, 100, "Mixer", ["roll, pitch,", "yaw, collective"])

# feedback: attitude angle
box(260, 560, 200, 80, "Attitude", ["roll, pitch [° → rad]"])
line([(360, 560), (360, CY + 20)])

# feedback: gyro rate
box(1210, 560, 200, 80, "Gyro", ["[°/s → rad/s]"])
box(950, 560, 220, 80, "Low-pass", ["%g Hz, 2nd order" % gyro_hz])
line([(1210, 600), (1170, 600)])
line([(1060, 560), (1060, CY + 20)])
dot(1060, 430)
line([(1060, 430), (1140, 430)])
text(1050, 500, "rate [rad/s]", 16, YEL, anchor="end")

# delay predictor
if predictor_on:
    box(1140, 70, 330, 90, "Delay predictor", ["P terms look %d ms ahead" % pred_steps], stroke=RED)
    line([(1240, 160), (1240, 200)], RED)
else:
    box(1140, 70, 330, 90, "Delay predictor: OFF", ["PREDICTOR_ENABLE 0", "P terms would look %d ms ahead" % pred_steps],
        stroke=GREY, dash=True)
    line([(1240, 160), (1240, 200)], GREY, dash=True)

# yaw note and legend
text(40, 690, "Yaw: heading hold sets the rate setpoint (heading_hold in controller.c); rate loop Kp %s, Ki %s, Kd %s, I limit ±%s."
     % (g(yaw_kp), g(yaw_ki), g(yaw_kd), g(yaw_limit)), 18, anchor="start")
text(40, 725, "White = signal. Cyan = feed-forward. Grey dashed = disabled. Yellow = signal name and unit.", 18, GREY, anchor="start")
add("</svg>")

dest = ROOT / "docs" / "attitude_loops.svg"
dest.write_text("\n".join(out))
print("wrote", dest, "| predictor", "on" if predictor_on else "off",
      "| angle P", angle_p, "| FF", ff_gain, "| kp", kp[0], "ki", ki[0], "kd", kd[0])
