#!/usr/bin/env python3
"""Draw three detail diagrams from the sources:

  docs/heading_hold.svg   relative yaw tracking (heading_hold in controller.c)
  docs/height_help.svg    vertical observer and height help (SwD), estimation/vert_assist.c
  docs/altitude_hold.svg  altitude hold, estimation/alt_hold.c (built, disabled)

Every name and value is read from the sources. Run from anywhere:

    python3 scripts/gen_detail_diagrams.py
"""
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import RED, CYAN, YEL, GREY, WHITE, Diagram, define, g, kv, read  # noqa: E402

ctrl, ctrl_h, main = read("src/controller.c"), read("src/controller.h"), read("src/main.c")
va, alt = read("src/estimation/vert_assist.h"), read("src/estimation/alt_hold.h")
alt_c = read("src/estimation/alt_hold.c")


def build_heading():
    d_ctrl = lambda n: define(n, ctrl)            # noqa: E731
    predictor_on = int(define("PREDICTOR_ENABLE", main)) == 1
    block = re.search(r"%s\s*=\s*\{(.*?)\n\};" % ("PRED_GAINS" if predictor_on else "FIRST_GAINS"), ctrl, re.S).group(1)
    yaw = {f: float(re.search(r"\.%s\s*=\s*\{[^}]*,[^}]*,\s*([\d.]+)f" % f, block).group(1)) for f in ("kp", "ki", "kd")}
    i_lim = float(re.search(r"I_LIMIT\[3\]\s*=\s*\{[^}]*,\s*([\d.]+)f\s*\}", ctrl).group(1))

    d = Diagram(2260, 700, "HEADING HOLD: RELATIVE YAW TRACKING",
                "heading_hold() in src/controller.c. Names and values are read from the sources by scripts/gen_detail_diagrams.py.")
    cy = 300
    d.box(40, 250, 140, 100, "Yaw stick", ["CH4 [µs]"])
    d.line([(180, cy), (220, cy)])
    d.box(220, 240, 250, 120, "Stick shaping", [kv("DEADBAND_US", d_ctrl("DEADBAND_US"), " µs"), kv("MAX_YAW_RATE", d_ctrl("MAX_YAW_RATE"), " °/s")])
    d.line([(470, cy), (530, cy)])
    d.text(500, cy - 14, "rate", 16, YEL)
    d.dot(500, cy)

    d.box(530, 240, 290, 120, "Reference rate", [kv("YAW_REF_ACCEL", d_ctrl("YAW_REF_ACCEL"), " °/s²"), "slew to the stick rate"])
    d.line([(820, cy), (880, cy)])
    d.dot(850, cy)
    d.box(880, 225, 290, 150, "Reference heading", ["+ ref rate × dt", kv("YAW_LEAD_MAX", d_ctrl("YAW_LEAD_MAX"), "° ahead"),
                                                    kv("YAW_ERR_MAX", d_ctrl("YAW_ERR_MAX"), "° then dragged")])
    d.line([(1170, cy), (1230, cy)])
    d.node(1250, cy)
    d.text(1228, cy - 26, "+", 20)
    d.text(1272, cy + 40, "−", 22)
    d.line([(1270, cy), (1330, cy)])
    d.text(1300, cy - 10, "err", 16, YEL)
    d.box(1330, 250, 270, 100, "P", [kv("YAW_ANGLE_P", d_ctrl("YAW_ANGLE_P")), kv("YAW_CORR_MAX", d_ctrl("YAW_CORR_MAX"), " °/s")])
    d.line([(1600, cy), (1640, cy)])
    d.node(1660, cy)
    d.text(1638, cy - 26, "+", 20)
    d.text(1682, cy - 26, "+", 20, CYAN)
    d.line([(1680, cy), (1730, cy)])
    d.box(1730, 255, 190, 90, "Clamp", ["MAX_YAW_RATE", "= %g °/s" % d_ctrl("MAX_YAW_RATE")])
    d.line([(1920, cy), (1960, cy)])
    d.text(1940, cy - 14, "sp", 16, YEL)
    d.box(1960, 240, 280, 120, "Yaw rate PID", [kv("kp", yaw["kp"]) + ", " + kv("ki", yaw["ki"]), kv("kd", yaw["kd"]),
                                                "I_LIMIT = ±%g" % i_lim])

    # the reference rate goes straight to the rate setpoint (feed-forward)
    d.line([(850, cy), (850, 170), (1660, 170), (1660, cy - 20)], CYAN, width=3.2)
    d.text(1255, 156, "reference rate added directly (feed-forward)", 16, CYAN)

    # heading estimate
    d.box(1000, 430, 360, 90, "Heading ψ", ["gyro only, no compass", "relative to take-off"])
    d.line([(1250, 430), (1250, cy + 20)])
    d.line([(1050, 430), (1050, 375)])

    # not flying: the stick rate passes straight through
    d.line([(500, cy), (500, 600), (1825, 600), (1825, 345)], GREY, dash=True)
    d.text(1160, 588, "collective < TILT_MIN_COLL = %g, or yaw off: reference := ψ, stick rate passes straight through"
           % d_ctrl("TILT_MIN_COLL"), 16, GREY)

    d.text(40, 645, "After the PID: torque limited to YAW_LIMIT = %g, then yaw bias YAW_BIAS_K = %g × (collective − YAW_BIAS_T0 = %g) added (never limited),"
           % (d_ctrl("YAW_LIMIT"), d_ctrl("YAW_BIAS_K"), d_ctrl("YAW_BIAS_T0")), 16, GREY, anchor="start")
    d.text(40, 667, "the sum kept under the motor cap, and a thrust trim (YAW_THRUST_K = %g) cancels the net thrust the yaw torque changes. See docs/control.md."
           % d_ctrl("YAW_THRUST_K"), 16, GREY, anchor="start")
    print("wrote", d.save("docs/heading_hold.svg"))


def build_height_help():
    v = lambda n: define(n, va)                   # noqa: E731
    omega, baro_age = define("ALT_OMEGA", alt), define("ALT_BARO_MAX_AGE_MS", alt)
    k = float(re.search(r"a_up_f \+= .*\* ([\d.]+)f;", main).group(1))
    acc_hz = -math.log(1 - k) * 1000 / (2 * math.pi)
    tilt = float(re.search(r"fabsf\(r - tr\) < ([\d.]+)f && fabsf\(p - tp\)", main).group(1))

    d = Diagram(2140, 800, "HEIGHT HELP: VERTICAL ACCELERATION AND CLIMB-RATE DAMPING (SwD)",
                "estimation/vert_assist.c, with the height observer from estimation/alt_hold.c. Names and values are read from the "
                "sources by scripts/gen_detail_diagrams.py.")
    d.box(25, 140, 205, 90, "Accelerometer", ["IMU1, 1 kHz", "body frame [g]"])
    d.line([(230, 185), (270, 185)])
    d.box(270, 120, 320, 110, "Vertical accel", ["rotate with φ θ, −1 g", "a_up_f gain %g (≈ %.0f Hz)" % (k, acc_hz)])
    d.line([(590, 195), (640, 195)])
    d.text(615, 181, "a_up", 16, YEL)
    d.box(40, 330, 180, 90, "Barometer", ["DPS310, I2C"])
    d.line([(220, 375), (270, 375)])
    d.box(270, 320, 320, 110, "Pa → height", ["zero: mean of first 16", "samples, step guard"])
    d.line([(590, 375), (620, 375), (620, 285), (640, 285)])
    d.text(600, 400, "h_baro", 16, YEL, anchor="start")
    d.box(640, 130, 270, 180, "Height observer", ["3 states: h, v, a bias", kv("ALT_OMEGA", omega, " rad/s"), "predict 1 kHz,", "baro per sample"])

    d.box(1010, 90, 660, 140, "Engage gate", ["%s for %s" % (kv("VA_ENGAGE_M", v("VA_ENGAGE_M"), " m"), kv("VA_ENGAGE_S", v("VA_ENGAGE_S"), " s")),
                                              "SwD on, %s, tilt < %g°" % (kv("VA_ENGAGE_US", v("VA_ENGAGE_US"), " µs"), tilt),
                                              "release: %s or %s" % (kv("VA_RELEASE_M", v("VA_RELEASE_M"), " m"), kv("VA_RELEASE_US", v("VA_RELEASE_US"), " µs")),
                                              "baro age < %s" % kv("ALT_BARO_MAX_AGE_MS", baro_age, " ms")])
    d.line([(910, 170), (960, 170), (960, 150), (1010, 150)])
    d.text(932, 160, "h", 16, YEL)
    d.box(1010, 255, 320, 90, "Climb damping", [kv("VA_DAMP_US", v("VA_DAMP_US"), " µs per m/s"), kv("VA_DAMP_MAX_US", v("VA_DAMP_MAX_US"), " µs").replace("= ", "= ±")])
    d.line([(910, 295), (1010, 295)])
    d.text(960, 287, "v", 16, YEL)
    d.box(1010, 385, 320, 100, "Unexpected accel", ["(a − ba) − expected", kv("VA_EST_HZ", v("VA_EST_HZ"), " Hz low-pass")])
    d.line([(775, 310), (775, 435), (1010, 435)])
    d.text(785, 400, "a − ba", 16, YEL, anchor="start")
    d.box(1010, 545, 420, 130, "Expected accel", [kv("VA_ACC_PER_US", v("VA_ACC_PER_US"), " m/s² per µs"),
                                                  "× (command − %s)" % kv("VA_HOVER_US", v("VA_HOVER_US"), " µs"),
                                                  "command lag %s" % kv("VA_LAG_S", v("VA_LAG_S"), " s")])
    d.line([(1170, 545), (1170, 485)])
    d.box(720, 565, 200, 90, "Stick", ["collective [µs]", "CH3, through curve"])
    d.line([(920, 610), (1010, 610)])

    d.box(1490, 330, 360, 150, "Correction", ["−unexpected ÷ VA_ACC_PER_US", "− damping", kv("VA_MAX_US", v("VA_MAX_US"), " µs").replace("= ", "limit ±")])
    d.line([(1330, 435), (1490, 435)])
    d.line([(1330, 300), (1420, 300), (1420, 375), (1490, 375)])
    d.line([(1670, 160), (1760, 160), (1760, 330)])
    d.text(1770, 250, "on / off, fade %s" % kv("VA_FADE_S", v("VA_FADE_S"), " s"), 16, YEL, anchor="start")
    d.line([(1850, 405), (1900, 405)])
    d.text(1875, 391, "µs", 16, YEL)
    d.box(1900, 355, 200, 100, "Collective", ["stick + correction", "before battery comp"])
    d.line([(1670, 480), (1670, 735), (1220, 735), (1220, 675)], GREY, dash=True)
    d.text(1440, 723, "own correction goes back into the command", 16, GREY)

    d.text(40, 780, "The stick still sets thrust; height help only cancels vertical acceleration the throttle did not ask for. "
           "Off with the altitude hold, on the rig, tipped far, or without a barometer sample.", 16, GREY, anchor="start")
    print("wrote", d.save("docs/height_help.svg"))


def build_altitude_hold():
    a = lambda n: define(n, alt)                  # noqa: E731
    on = int(define("ALT_HOLD_ENABLE", main)) == 1
    vlim = float(re.search(r"float vt = clampf\(vc \+ ALT_KH \* \(a->target - a->h\), -([\d.]+)f", alt_c).group(1))
    lead = float(re.search(r"a->h \+ a->v \* ([\d.]+)f", alt_c).group(1))
    sw_ch = int(define("ALT_SW_CH", main)) + 1
    stroke, dash = (RED, False) if on else (GREY, True)
    ink = WHITE if on else GREY

    d = Diagram(2220, 690, "ALTITUDE HOLD (%s)" % ("on" if on else "built, disabled: ALT_HOLD_ENABLE = 0"),
                "estimation/alt_hold.c. Names and values are read from the sources by scripts/gen_detail_diagrams.py.")
    cy = 300
    d.box(40, 250, 140, 100, "Stick", ["CH3 [µs]"], stroke, dash)
    d.line([(180, cy), (220, cy)], ink, dash)
    d.box(220, 235, 310, 130, "Climb command", [kv("ALT_STICK_DEAD_US", a("ALT_STICK_DEAD_US"), " µs"), kv("ALT_STICK_FULL_US", a("ALT_STICK_FULL_US"), " µs"),
                                                kv("ALT_VUP_MPS", a("ALT_VUP_MPS"), " m/s"), kv("ALT_VDOWN_MPS", a("ALT_VDOWN_MPS"), " m/s")], stroke, dash)
    d.line([(530, cy), (590, cy)], ink, dash)
    d.text(570, cy - 14, "vc", 16, YEL)
    d.dot(555, cy)
    d.box(590, 245, 240, 110, "Target height", ["∫ vc", kv("ALT_FLOOR_M", a("ALT_FLOOR_M"), " m"), kv("ALT_MAX_M", a("ALT_MAX_M"), " m")], stroke, dash)
    d.line([(830, cy), (880, cy)], ink, dash)
    d.node(900, cy)
    d.text(878, cy - 26, "+", 20)
    d.text(922, cy + 40, "−", 22)
    d.line([(920, cy), (960, cy)], ink, dash)
    d.box(960, 265, 190, 70, "Height P", [kv("ALT_KH", a("ALT_KH"), " /s")], stroke, dash)
    d.line([(1150, cy), (1190, cy)], ink, dash)
    d.node(1210, cy)
    d.text(1188, cy - 26, "+", 20)
    d.text(1234, cy - 26, "+", 20, CYAN)
    d.line([(1230, cy), (1270, cy)], ink, dash)
    d.box(1270, 265, 190, 70, "Clamp", ["±%g m/s" % vlim], stroke, dash)
    d.line([(1460, cy), (1490, cy)], ink, dash)
    d.node(1510, cy)
    d.text(1488, cy - 26, "+", 20)
    d.text(1532, cy + 40, "−", 22)
    d.line([(1530, cy), (1570, cy)], ink, dash)
    d.text(1550, cy - 10, "ev", 16, YEL)
    d.box(1570, 235, 310, 130, "Climb-rate PI", [kv("ALT_KV_US", a("ALT_KV_US"), " µs per m/s"), kv("ALT_KI_US", a("ALT_KI_US")),
                                                 kv("ALT_I_MAX_US", a("ALT_I_MAX_US"), " µs").replace("= ", "= ±"),
                                                 kv("ALT_DTHR_MAX_US", a("ALT_DTHR_MAX_US"), " µs").replace("= ", "= ±")], stroke, dash)
    d.line([(1880, cy), (1920, cy)], ink, dash)
    d.node(1940, cy)
    d.text(1918, cy - 26, "+", 20)
    d.text(1962, cy - 26, "+", 20)
    d.line([(1960, cy), (2030, cy)], ink, dash)
    d.text(1995, cy - 14, "µs", 16, YEL)
    d.box(2030, 260, 170, 80, "Collective", ["to mixer"], stroke, dash)

    # climb command also goes straight into the climb-rate target (feed-forward)
    d.line([(555, cy), (555, 170), (1210, 170), (1210, cy - 20)], CYAN, width=3.2, dash=not on)
    d.text(880, 156, "climb command added directly (feed-forward)", 16, CYAN)
    d.box(1700, 100, 300, 70, "Stick at engage", ["collective base"], stroke, dash)
    d.line([(1940, 170), (1940, cy - 20)], ink, dash)

    # feedback from the observer
    d.box(800, 450, 420, 90, "Height observer", ["h [m], v [m/s]", "see height_help.svg"])
    d.line([(900, 450), (900, cy + 20)])
    d.text(912, 420, "h", 16, YEL, anchor="start")
    d.line([(1220, 495), (1510, 495), (1510, cy + 20)])
    d.text(1360, 483, "v", 16, YEL)

    d.box(40, 430, 720, 170, "Engage and release",
          ["engage: %s = CH%d > 1700 µs" % ("ALT_SW_CH", sw_ch),
           "%s, %s" % (kv("ALT_ENGAGE_M", a("ALT_ENGAGE_M"), " m"), kv("ALT_BARO_MAX_AGE_MS", a("ALT_BARO_MAX_AGE_MS"), " ms")),
           "target starts at h + %g × v; stick position = zero climb" % lead,
           "release: %s, baro lost, stick cut" % kv("ALT_RELEASE_M", a("ALT_RELEASE_M"), " m"),
           "hand-back: %s, then the switch must go off first" % kv("ALT_FADE_S", a("ALT_FADE_S"), " s")], stroke, dash)
    d.text(40, 650, "Disabled in this build; flights use height help (SwD) instead. The diagram turns solid red if ALT_HOLD_ENABLE becomes 1.",
           16, GREY, anchor="start")
    print("wrote", d.save("docs/altitude_hold.svg"))


build_heading()
build_height_help()
build_altitude_hold()
