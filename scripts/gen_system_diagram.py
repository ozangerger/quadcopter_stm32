#!/usr/bin/env python3
"""Draw the whole flight controller as one page, docs/system_loop.svg.

The roll and pitch loops are a single box here; their detail is
docs/attitude_loops.svg (scripts/gen_attitude_diagram.py). Numbers are read from
the sources, so a change in a limit shows up the next time this runs:

    python3 scripts/gen_system_diagram.py
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import RED, CYAN, YEL, GREY, WHITE, Diagram, define, g, read  # noqa: E402

ctrl, ctrl_h, main = read("src/controller.c"), read("src/controller.h"), read("src/main.c")
arm, notch, vassist = read("src/arming.h"), read("src/estimation/notch.h"), read("src/estimation/vert_assist.h")

predictor_on = int(define("PREDICTOR_ENABLE", main)) == 1
block = re.search(r"%s\s*=\s*\{(.*?)\n\};" % ("PRED_GAINS" if predictor_on else "FIRST_GAINS"), ctrl, re.S).group(1)
angle_p = float(re.search(r"\.angle_p\s*=\s*([\d.]+)f", block).group(1))
rate_kp = float(re.search(r"\.kp\s*=\s*\{\s*([\d.]+)f", block).group(1))
ff_gain = define("FF_ANGLE_GAIN", ctrl)
max_angle = float(re.search(r"MAX_ANGLE\s+\(([\d.]+)f", ctrl).group(1))
max_yaw = float(re.search(r"MAX_YAW_RATE\s+\(([\d.]+)f", ctrl).group(1))
gyro_hz = define("GYRO_LPF_HZ", ctrl)
deadband = int(define("DEADBAND_US", ctrl))
idle_us = int(round(1000 * define("CTRL_IDLE", ctrl_h)))
motor_max_us = int(round(1000 + 1000 * define("CTRL_MOTOR_MAX", ctrl_h)))
notch_n = int(define("NOTCH_N", notch))
notch_res = define("NOTCH_RES_HZ", notch)
acc_hz = define("ACC_LPF_HZ", main)
att_kp, att_kp_flight = define("ATT_KP", main), define("ATT_KP_FLIGHT", main)
comp_min, comp_max = define("BATT_COMP_MIN", main), define("BATT_COMP_MAX", main)
va_max = define("VA_MAX_US", vassist)
alt_hold = int(define("ALT_HOLD_ENABLE", main)) == 1
tilt_deg, tilt_ms = define("ARM_TILT_MAX_DEG", arm), int(define("ARM_TILT_MS", arm))
rate_dps = define("ARM_RATE_MAX_DPS", arm)
stick_low = int(define("ARM_THR_LOW_MAX_US", arm))
stale_ms = int(define("CTRL_STALE_MS", main))

d = Diagram(1700, 820, "FLIGHT CONTROLLER: SYSTEM LEVEL",
            "Roll and pitch loops are one box; the parts are drawn in detail in the other diagrams. "
            "Numbers are read from the sources by scripts/gen_system_diagram.py.")

# ---- main chain, y 250..370
d.box(40, 250, 180, 390, "Transmitter", ["FS-i6X, iBUS", "", "CH1-4 sticks", "CH5 SwA arm", "CH8 SwD height"])
d.box(320, 260, 180, 100, "Stick shaping", ["deadband ±%d µs" % deadband, "×%g° · ×%g °/s" % (max_angle, max_yaw)])
d.line([(220, 310), (320, 310)])
d.text(270, 296, "sticks [µs]", 16, YEL)
d.box(600, 225, 340, 170, "ATTITUDE LOOPS",
      ["angle P %s + feed-forward %s" % (g(angle_p), g(ff_gain)), "→ rate PID  (roll, pitch)",
       "heading hold → rate PID  (yaw)", "gyro low-pass %g Hz" % gyro_hz, "detail: attitude_loops, heading_hold"],
      width=4, line_colors={4: GREY})
d.line([(500, 310), (600, 310)])
d.text(550, 296, "setpoints", 16, YEL)
d.box(1050, 250, 200, 120, "Mixer + output",
      ["X quad, M1-M4", "motors %d-%d µs" % (idle_us + 1000, motor_max_us), "400 Hz PWM"])
d.line([(940, 310), (1050, 310)])
d.text(995, 296, "τ [1]", 16, YEL)
d.box(1360, 250, 200, 120, "Motors, frame", ["ESC, motor, prop", "lag ≈ 50-80 ms"])
d.line([(1250, 310), (1360, 310)])
d.text(1305, 296, "PWM [µs]", 16, YEL)

# ---- arming and safety, above the mixer
d.box(1050, 95, 400, 115, "Arming and safety",
      ["SwA up or link lost → disarm", "tilt > %g° for %d ms → disarm" % (tilt_deg, tilt_ms),
       "rate > %g °/s, gyro silent %d ms → disarm" % (rate_dps, stale_ms)])
d.line([(1150, 210), (1150, 250)])
d.text(1162, 236, "overrides: motors off", 16, YEL, anchor="start")

# ---- estimation and throttle, y 500..630
d.box(600, 500, 190, 110, "Gyro", ["bias removed,", "%d tracking notches" % notch_n, "+ %g Hz notch" % notch_res])
d.line([(695, 500), (695, 395)])
d.text(705, 450, "p q r [°/s]", 16, YEL, anchor="start")
d.box(820, 500, 220, 110, "Attitude", ["Mahony filter", "accel %g Hz" % acc_hz, "Kp %g → %g in flight" % (att_kp, att_kp_flight)])
d.line([(930, 500), (930, 395)])
d.text(940, 450, "φ θ [°]", 16, YEL, anchor="start")

height_lines = ["stick curve, battery comp", "×%g…%g" % (comp_min, comp_max), "height help ±%g µs (SwD)" % va_max,
                "altitude hold: " + ("on" if alt_hold else "off in this build"), "detail: height_help, altitude_hold"]
d.box(300, 500, 280, 150, "Throttle path", height_lines, line_colors={3: GREY if not alt_hold else WHITE, 4: GREY})
d.line([(220, 565), (300, 565)])
d.text(260, 551, "CH3", 16, YEL)
d.line([(500, 650), (500, 668), (1150, 668), (1150, 370)])
d.text(1160, 600, "collective [1]", 16, YEL, anchor="start")

# ---- sensors, below the estimation; the airframe moves them
d.box(600, 690, 440, 90, "Sensors", ["IMU1 gyro + accel 1 kHz", "DPS310 baro, battery divider"])
d.line([(695, 690), (695, 610)])
d.line([(930, 690), (930, 610)])
d.line([(600, 735), (380, 735), (380, 650)])
d.text(490, 721, "baro, accel, battery", 16, YEL)
d.line([(1460, 370), (1460, 735), (1040, 735)], GREY, dash=True)
d.text(1470, 560, "airframe motion", 16, GREY, anchor="start")

d.text(40, 800, "Lines that cross do not connect; a dot marks a junction. Altitude hold is built but disabled; height help is the vertical damping on SwD.",
       16, GREY, anchor="start")

dest = d.save("docs/system_loop.svg")
print("wrote", dest, "| predictor", "on" if predictor_on else "off", "| altitude hold", "on" if alt_hold else "off")
