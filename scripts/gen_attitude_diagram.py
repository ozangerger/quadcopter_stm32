#!/usr/bin/env python3
"""Draw the roll and pitch attitude loops as docs/attitude_loops.svg.

Every number on the drawing is read from src/controller.c and src/main.c, so it
cannot go out of date without the next run showing it. Run from anywhere:

    python3 scripts/gen_attitude_diagram.py
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import ROOT, RED, CYAN, YEL, WHITE, GREY, Diagram, read

ctrl = read("src/controller.c")
main = read("src/main.c")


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
    return "%g" % v


d = Diagram(1740, 760, "ROLL AND PITCH ATTITUDE LOOPS (%s)" % ("predictor ON" if predictor_on else "as flown: predictor off"),
            "Same structure for both axes. Numbers are read from src/controller.c by scripts/gen_attitude_diagram.py.")
CY = 330  # main signal row

# stick -> angle setpoint
d.box(40, CY - 50, 200, 100, "Stick to angle", ["deadband ±%d µs" % deadband, "× %g° full stick" % max_angle])
d.line([(240, CY), (330, CY)])
d.text(285, CY + 28, "θ sp [rad]", 16, YEL)

# sum: angle error
d.node(350, CY)
d.text(330, CY - 26, "+", 20)
d.text(372, CY + 40, "−", 22)
d.line([(370, CY), (440, CY)])
d.text(405, CY - 10, "error", 16, YEL)

# angle P
d.box(440, CY - 45, 170, 90, "Angle P", ["%s × error" % g(angle_p)])
d.line([(610, CY), (680, CY)])

# sum: rate setpoint (the stick feed-forward joins here)
d.node(700, CY)
d.text(676, CY - 26, "+", 20)
d.text(724, CY - 26, "+", 20, CYAN)
d.line([(720, CY), (790, CY)])

# clamp
d.box(790, CY - 45, 140, 90, "Clamp", ["±%g °/s" % max_rate])
d.line([(930, CY), (1040, CY)])
d.text(985, CY + 28, "rate sp [rad/s]", 16, YEL)

# stick feed-forward (cyan): taps the angle setpoint and joins the rate setpoint
d.line([(290, CY), (290, 160), (440, 160)], CYAN, width=3.2, arrow=False)
d.dot(290, CY, CYAN)
d.box(440, 120, 360, 80, "Stick feed-forward", ["%s × d(θ sp)/dt, %g Hz low-pass" % (g(ff_gain), ff_hz)], stroke=CYAN)
d.line([(700, 200), (700, CY - 20)], CYAN, width=3.2)
d.text(440, 105, "a stick move does not wait for an angle error to build up", 16, CYAN, anchor="start")

# sum: rate error
d.node(1060, CY)
d.text(1040, CY - 26, "+", 20)
d.text(1082, CY + 40, "−", 22)
d.line([(1080, CY), (1140, CY)])
d.dot(1110, CY)
d.line([(1110, CY), (1110, 235), (1140, 235)])

# rate PID: P and I act on the error, D on the measured rate
d.box(1140, 200, 230, 70, "P", ["%s × error" % g(kp[0])])
d.box(1140, 290, 230, 80, "I", ["%s, limit ±%s" % (g(ki[0]), g(i_limit)), "frozen at motor limit"])
d.box(1140, 390, 230, 80, "D on rate", ["%s × d(rate)/dt," % g(kd[0]), "%g Hz low-pass" % dterm_hz])

# torque sum
d.node(1450, CY)
d.line([(1370, 235), (1450, 235), (1450, CY - 20)])
d.line([(1370, CY), (1430, CY)])
d.line([(1370, 430), (1450, 430), (1450, CY + 20)])
d.text(1472, CY + 40, "−", 22)
d.line([(1470, CY), (1540, CY)])
d.text(1505, CY - 12, "τ [1]", 16, YEL)
d.box(1540, CY - 50, 150, 100, "Mixer", ["roll, pitch,", "yaw, collective"])

# feedback: attitude angle
d.box(260, 560, 200, 80, "Attitude", ["roll, pitch [° → rad]"])
d.line([(360, 560), (360, CY + 20)])

# feedback: gyro rate
d.box(1210, 560, 200, 80, "Gyro", ["[°/s → rad/s]"])
d.box(950, 560, 220, 80, "Low-pass", ["%g Hz, 2nd order" % gyro_hz])
d.line([(1210, 600), (1170, 600)])
d.line([(1060, 560), (1060, CY + 20)])
d.dot(1060, 430)
d.line([(1060, 430), (1140, 430)])
d.text(1050, 500, "rate [rad/s]", 16, YEL, anchor="end")

# delay predictor
if predictor_on:
    d.box(1140, 70, 330, 90, "Delay predictor", ["P terms look %d ms ahead" % pred_steps], stroke=RED)
    d.line([(1240, 160), (1240, 200)], RED)
else:
    d.box(1140, 70, 330, 90, "Delay predictor: OFF", ["PREDICTOR_ENABLE 0", "P terms would look %d ms ahead" % pred_steps],
        stroke=GREY, dash=True)
    d.line([(1240, 160), (1240, 200)], GREY, dash=True)

# yaw note and legend
d.text(40, 690, "Yaw: heading hold sets the rate setpoint (heading_hold in controller.c); rate loop Kp %s, Ki %s, Kd %s, I limit ±%s."
     % (g(yaw_kp), g(yaw_ki), g(yaw_kd), g(yaw_limit)), 18, anchor="start")
d.text(40, 725, "Black = signal. Blue = feed-forward. Grey dashed = disabled. Brown = signal name and unit.", 18, GREY, anchor="start")

dest = d.save("docs/attitude_loops.svg")
print("wrote", dest, "| predictor", "on" if predictor_on else "off",
      "| angle P", angle_p, "| FF", ff_gain, "| kp", kp[0], "ki", ki[0], "kd", kd[0])
