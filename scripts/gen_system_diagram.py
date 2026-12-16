#!/usr/bin/env python3
"""Draw the whole flight controller as one page, docs/system_loop.svg.

The roll and pitch loops are a single box here; their detail is
docs/attitude_loops.svg (scripts/gen_attitude_diagram.py). Names and values are
read from the sources, so a change in a limit shows up the next time this runs:

    python3 scripts/gen_system_diagram.py
"""
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import YEL, GREY, WHITE, Diagram, define, g, kv, read  # noqa: E402

ctrl, ctrl_h, main = read("src/controller.c"), read("src/controller.h"), read("src/main.c")
arm, notch, vassist = read("src/arming.h"), read("src/estimation/notch.h"), read("src/estimation/vert_assist.h")

predictor_on = int(define("PREDICTOR_ENABLE", main)) == 1
block = re.search(r"%s\s*=\s*\{(.*?)\n\};" % ("PRED_GAINS" if predictor_on else "FIRST_GAINS"), ctrl, re.S).group(1)
angle_p = float(re.search(r"\.angle_p\s*=\s*([\d.]+)f", block).group(1))
alt_hold = int(define("ALT_HOLD_ENABLE", main)) == 1
idle, motor_max = define("CTRL_IDLE", ctrl_h), define("CTRL_MOTOR_MAX", ctrl_h)

d = Diagram(1700, 870, "FLIGHT CONTROLLER: SYSTEM LEVEL",
            "Roll and pitch loops are one box; the parts are drawn in detail in the other diagrams. "
            "Names and values are read from the sources by scripts/gen_system_diagram.py.")

# ---- main chain, centre line y = 310
d.box(20, 250, 170, 390, "Transmitter", ["FS-i6X, iBUS", "", "CH1-4 sticks", "CH5 SwA arm", "CH8 SwD"])
d.box(280, 250, 240, 120, "Stick shaping", [kv("DEADBAND_US", define("DEADBAND_US", ctrl), " µs"),
                                           kv("MAX_ANGLE", define("MAX_ANGLE", ctrl), "°"),
                                           kv("MAX_YAW_RATE", define("MAX_YAW_RATE", ctrl), " °/s")])
d.line([(190, 310), (280, 310)])
d.text(236, 296, "stick µs", 16, YEL)
d.box(610, 215, 340, 190, "ATTITUDE LOOPS",
      [kv("angle_p", angle_p), kv("FF_ANGLE_GAIN", define("FF_ANGLE_GAIN", ctrl)),
       "→ rate PID (roll, pitch)", "heading hold → rate PID (yaw)",
       kv("GYRO_LPF_HZ", define("GYRO_LPF_HZ", ctrl), " Hz"), "detail: attitude_loops, heading_hold"],
      width=4, line_colors={5: GREY})
d.line([(520, 310), (610, 310)])
d.text(565, 296, "setpoints", 16, YEL)
d.box(1000, 245, 340, 130, "Mixer + output",
      ["X quad, 400 Hz PWM",
       kv("CTRL_IDLE", idle, " (%d µs)" % round(1000 + 1000 * idle)),
       kv("CTRL_MOTOR_MAX", motor_max, " (%d µs)" % round(1000 + 1000 * motor_max))])
d.line([(950, 310), (1000, 310)])
d.text(975, 296, "τ [1]", 16, YEL)
d.box(1420, 250, 200, 120, "Motors, frame", ["ESC, motor, prop", "lag ≈ 50-80 ms"])
d.line([(1340, 310), (1420, 310)])
d.text(1380, 296, "PWM [µs]", 16, YEL)

# ---- arming and safety, above the mixer
d.box(1030, 88, 560, 134, "Arming and safety",
      ["SwA up or link lost → disarm",
       "%s, %s" % (kv("ARM_TILT_MAX_DEG", define("ARM_TILT_MAX_DEG", arm), "°"), kv("ARM_TILT_MS", define("ARM_TILT_MS", arm), " ms")),
       "%s, %s" % (kv("ARM_RATE_MAX_DPS", define("ARM_RATE_MAX_DPS", arm), " °/s"), kv("CTRL_STALE_MS", define("CTRL_STALE_MS", main), " ms")),
       "stick ≤ %s: motors off" % kv("ARM_THR_LOW_MAX_US", define("ARM_THR_LOW_MAX_US", arm), " µs")])
d.line([(1150, 222), (1150, 245)])
d.text(1162, 240, "overrides: motors off", 16, YEL, anchor="start")

# ---- estimation and throttle, y 440..650
d.box(590, 450, 250, 130, "Gyro", ["bias removed", "%s (tracking)" % kv("NOTCH_N", define("NOTCH_N", notch)),
                                    kv("NOTCH_RES_HZ", define("NOTCH_RES_HZ", notch), " Hz")])
d.line([(715, 450), (715, 405)])
d.text(725, 430, "p q r [°/s]", 16, YEL, anchor="start")
d.box(860, 450, 230, 130, "Attitude", ["Mahony filter", kv("ACC_LPF_HZ", define("ACC_LPF_HZ", main), " Hz"),
                                        kv("ATT_KP", define("ATT_KP", main)), kv("ATT_KP_FLIGHT", define("ATT_KP_FLIGHT", main))])
d.line([(900, 450), (900, 405)])
d.text(910, 430, "φ θ [°]", 16, YEL, anchor="start")

# throttle curve: a lookup with a knee (stick_to_throttle in arming.c)
run_min = round(1000 + 1000 * idle)
thr_max, knee_f, knee_us = define("ARM_THR_MAX_US", arm), define("ARM_THR_KNEE_F", arm), define("ARM_THR_KNEE_US", arm)
d.frame(240, 400, 330, 175, "Throttle curve (lookup)")
d.plot(270, 440, 270, 80, [(0, run_min), (knee_f, knee_us), (1, thr_max)], (0, 1), (run_min, thr_max),
       [(0, run_min, "%d" % run_min, 22, -8), (knee_f, knee_us, "%g, %d" % (knee_f, knee_us), -4, -12), (1, thr_max, "%d" % thr_max, -22, 20)])
d.text(405, 560, "stick above dead zone → collective [µs]", 14, GREY)
d.line([(190, 490), (240, 490)])
d.text(215, 476, "CH3", 16, YEL)
d.line([(405, 575), (405, 600)])
d.text(415, 593, "µs", 16, YEL, anchor="start")
d.box(240, 600, 330, 175, "Throttle path",
      ["battery comp:", kv("BATT_COMP_MIN", define("BATT_COMP_MIN", main)), kv("BATT_COMP_MAX", define("BATT_COMP_MAX", main)),
       "+ height help ±%g µs" % define("VA_MAX_US", vassist), kv("ALT_HOLD_ENABLE", int(alt_hold))],
      line_colors={4: GREY if not alt_hold else WHITE})
d.line([(570, 680), (1150, 680), (1150, 375)])
d.text(1160, 630, "collective [1]", 16, YEL, anchor="start")

# ---- sensors, below the estimation; the airframe moves them
d.box(600, 720, 490, 100, "Sensors", ["IMU1 gyro + accel 1 kHz (IMU2: log only)", "DPS310 baro, battery divider"])
d.line([(715, 720), (715, 580)])
d.line([(975, 720), (975, 580)])
d.line([(600, 795), (405, 795), (405, 775)])
d.text(500, 785, "baro, accel, battery", 16, YEL)
d.line([(1520, 370), (1520, 770), (1090, 770)], GREY, dash=True)
d.text(1530, 560, "airframe motion", 16, GREY, anchor="start")

d.text(40, 850, "Lines that cross do not connect; a dot marks a junction. Altitude hold is built but disabled; height help is the vertical damping on SwD.",
       16, GREY, anchor="start")

dest = d.save("docs/system_loop.svg")
print("wrote", dest, "| predictor", "on" if predictor_on else "off", "| altitude hold", "on" if alt_hold else "off")
