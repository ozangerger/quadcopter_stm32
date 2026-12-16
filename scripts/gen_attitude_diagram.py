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
from svgdiagram import ROOT, RED, CYAN, YEL, WHITE, GREY, Diagram, kv, read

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


d = Diagram(1740, 780, "ROLL AND PITCH ATTITUDE LOOPS (%s)" % ("predictor ON" if predictor_on else "as flown: predictor off"),
            "Same structure for both axes. Names and values are read from src/controller.c by scripts/gen_attitude_diagram.py.")
CY = 340  # main signal row

# stick -> angle setpoint
d.box(25, CY - 55, 230, 110, "Stick to angle", [kv("DEADBAND_US", deadband, " µs"), "÷ %d µs, limit ±1" % (500 - deadband), kv("MAX_ANGLE", max_angle, "°")])
d.line([(255, CY), (330, CY)])
d.text(293, CY + 28, "θ sp [rad]", 16, YEL)

# sum: angle error
d.node(350, CY)
d.text(330, CY - 26, "+", 20)
d.text(372, CY + 40, "−", 22)
d.line([(370, CY), (440, CY)])
d.text(405, CY - 10, "error", 16, YEL)

# angle P
d.box(440, CY - 45, 190, 90, "Angle P", [kv("angle_p", angle_p)])
d.line([(630, CY), (680, CY)])

# sum: rate setpoint (the stick feed-forward joins here)
d.node(700, CY)
d.text(676, CY - 26, "+", 20)
d.text(724, CY - 26, "+", 20, CYAN)
d.line([(720, CY), (790, CY)])

# clamp
d.box(790, CY - 50, 150, 100, "Clamp", ["MAX_RP_RATE", "= %g °/s" % max_rate])
d.line([(940, CY), (1040, CY)])
d.text(990, CY + 38, "rate sp [rad/s]", 16, YEL)

# stick feed-forward (blue): taps the angle setpoint and joins the rate setpoint
d.line([(290, CY), (290, 170), (440, 170)], CYAN, width=3.2, arrow=False)
d.dot(290, CY, CYAN)
d.box(440, 115, 360, 110, "Stick feed-forward", [kv("FF_ANGLE_GAIN", ff_gain), "× d(θ sp)/dt, low-pass", kv("FF_ANGLE_LPF_HZ", ff_hz, " Hz")], stroke=CYAN)
d.line([(700, 225), (700, CY - 20)], CYAN, width=3.2)
d.text(440, 102, "a stick move does not wait for an angle error to build up", 16, CYAN, anchor="start")

# sum: rate error
d.node(1060, CY)
d.text(1040, CY - 26, "+", 20)
d.text(1082, CY + 40, "−", 22)
d.line([(1080, CY), (1140, CY)])
d.dot(1110, CY)
d.line([(1110, CY), (1110, 230), (1140, 230)])

# rate PID: P and I act on the error, D on the measured rate
d.box(1140, 195, 260, 70, "P", [kv("kp", kp[0]) + " × error"])
d.box(1140, 285, 260, 110, "I", [kv("ki", ki[0]), kv("I_LIMIT", i_limit).replace("= ", "= ±"), "frozen at motor limit"])
d.box(1140, 415, 260, 110, "D on rate", [kv("kd", kd[0]), "× d(rate)/dt, low-pass", kv("DTERM_LPF_HZ", dterm_hz, " Hz")])

# torque sum
d.node(1480, CY)
d.line([(1400, 230), (1480, 230), (1480, CY - 20)])
d.line([(1400, CY), (1460, CY)])
d.line([(1400, 470), (1480, 470), (1480, CY + 20)])
d.text(1502, CY + 40, "−", 22)
d.line([(1500, CY), (1560, CY)])
d.text(1530, CY - 12, "τ [1]", 16, YEL)
d.box(1560, CY - 50, 150, 100, "Mixer", ["roll, pitch,", "yaw, collective"])

# the mixer's lookup table, MIX[4][3], read from controller.c
mix = re.search(r"MIX\[4\]\[3\]\s*=\s*\{(.*?)\n\};", ctrl, re.S).group(1)
rows = []
for m in re.finditer(r"\{\s*(-?\d)\s*,\s*(-?\d)\s*,\s*(-?\d)\s*\}\s*,\s*//\s*(M\d)", mix):
    rows.append([m.group(4)] + [("+" if int(v) > 0 else "−") + "1" for v in m.groups()[:3]])
d.line([(1635, CY + 50), (1635, 435)])
d.text(1645, 420, "τ × table", 16, YEL, anchor="start")
d.text(1605, 452, "MIX[4][3] lookup table", 16, anchor="middle", weight="bold")
d.table(1500, 462, 55, 28, ["", "roll", "pitch", "yaw"], rows, first_w=60)

# feedback: attitude angle
d.box(260, 590, 200, 80, "Attitude", ["roll, pitch [° → rad]"])
d.line([(360, 590), (360, CY + 20)])

# feedback: gyro rate
d.box(1230, 590, 200, 80, "Gyro", ["[°/s → rad/s]"])
d.box(930, 590, 250, 80, "Low-pass", [kv("GYRO_LPF_HZ", gyro_hz, " Hz"), "2nd order"])
d.line([(1230, 630), (1180, 630)])
d.line([(1060, 590), (1060, CY + 20)])
d.dot(1060, 470)
d.line([(1060, 470), (1140, 470)])
d.text(1050, 530, "rate [rad/s]", 16, YEL, anchor="end")

# delay predictor
pred_lines = [kv("PREDICTOR_ENABLE", int(predictor_on)), kv("CTRL_PRED_STEPS", pred_steps, " steps")]
if predictor_on:
    d.box(1140, 60, 330, 90, "Delay predictor", pred_lines, stroke=RED)
    d.line([(1240, 150), (1240, 195)], RED)
else:
    d.box(1140, 60, 330, 90, "Delay predictor: OFF", pred_lines, stroke=GREY, dash=True)
    d.line([(1240, 150), (1240, 195)], GREY, dash=True)

# yaw note and legend
d.text(40, 715, "Yaw: heading_hold() sets the rate setpoint (heading_hold.svg); yaw rate loop %s, %s, %s, I_LIMIT = ±%s."
     % (kv("kp", yaw_kp), kv("ki", yaw_ki), kv("kd", yaw_kd), g(yaw_limit)), 18, anchor="start")
d.text(40, 750, "Black = signal. Blue = feed-forward. Grey dashed = disabled. Brown = signal name and unit.", 18, GREY, anchor="start")

dest = d.save("docs/attitude_loops.svg")
print("wrote", dest, "| predictor", "on" if predictor_on else "off",
      "| angle P", angle_p, "| FF", ff_gain, "| kp", kp[0], "ki", ki[0], "kd", kd[0])
