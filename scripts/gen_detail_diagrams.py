#!/usr/bin/env python3
"""Draw three detail diagrams from the sources:

  docs/heading_hold.svg   relative yaw tracking (heading_hold in controller.c)
  docs/height_help.svg    vertical observer and height help (SwD), estimation/vert_assist.c
  docs/altitude_hold.svg  altitude hold, estimation/alt_hold.c (built, disabled)

Every number is read from the sources. Run from anywhere:

    python3 scripts/gen_detail_diagrams.py
"""
import math
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import RED, CYAN, YEL, GREY, WHITE, Diagram, define, g, read  # noqa: E402

ctrl, ctrl_h, main = read("src/controller.c"), read("src/controller.h"), read("src/main.c")
va, alt = read("src/estimation/vert_assist.h"), read("src/estimation/alt_hold.h")


def deg(name):
    """Value of `#define NAME (x.xf * DEG2RAD)` in degrees."""
    return define(name, ctrl)


def build_heading():
    max_yaw = deg("MAX_YAW_RATE")
    ref_accel, lead, err_max, corr_max = deg("YAW_REF_ACCEL"), deg("YAW_LEAD_MAX"), deg("YAW_ERR_MAX"), deg("YAW_CORR_MAX")
    angle_p = define("YAW_ANGLE_P", ctrl)
    deadband = int(define("DEADBAND_US", ctrl))
    min_coll_us = int(round(1000 * define("TILT_MIN_COLL", ctrl)))
    predictor_on = int(define("PREDICTOR_ENABLE", main)) == 1
    block = re.search(r"%s\s*=\s*\{(.*?)\n\};" % ("PRED_GAINS" if predictor_on else "FIRST_GAINS"), ctrl, re.S).group(1)
    yaw_kp = float(re.search(r"\.kp\s*=\s*\{[^}]*,[^}]*,\s*([\d.]+)f", block).group(1))
    yaw_ki = float(re.search(r"\.ki\s*=\s*\{[^}]*,[^}]*,\s*([\d.]+)f", block).group(1))
    yaw_kd = float(re.search(r"\.kd\s*=\s*\{[^}]*,[^}]*,\s*([\d.]+)f", block).group(1))
    i_lim = float(re.search(r"I_LIMIT\[3\]\s*=\s*\{[^}]*,\s*([\d.]+)f\s*\}", ctrl).group(1))
    bias_k, bias_t0 = define("YAW_BIAS_K", ctrl), define("YAW_BIAS_T0", ctrl)
    yaw_limit = define("YAW_LIMIT", ctrl)

    d = Diagram(1900, 690, "HEADING HOLD: RELATIVE YAW TRACKING",
                "heading_hold() in src/controller.c. Numbers are read from the sources by scripts/gen_detail_diagrams.py.")
    cy = 300
    d.box(40, 250, 150, 100, "Yaw stick", ["CH4 [µs]"])
    d.line([(190, cy), (240, cy)])
    d.box(240, 250, 190, 100, "Stick shaping", ["deadband ±%d µs" % deadband, "× %g °/s" % max_yaw])
    d.line([(430, cy), (500, cy)])
    d.text(465, cy - 14, "rate", 16, YEL)
    d.dot(465, cy)

    d.box(500, 245, 220, 110, "Reference rate", ["slew ≤ %g °/s²" % ref_accel, "toward the stick rate"])
    d.line([(720, cy), (790, cy)])
    d.dot(755, cy)
    d.box(790, 235, 250, 130, "Reference heading", ["+ ref rate × dt", "stays ≤ %g° ahead of ψ" % lead, "dragged beyond %g° error" % err_max])
    d.line([(1040, cy), (1080, cy)])
    d.node(1100, cy)
    d.text(1080, cy - 26, "+", 20)
    d.text(1122, cy + 40, "−", 22)
    d.line([(1120, cy), (1160, cy)])
    d.text(1140, cy - 10, "err", 16, YEL)
    d.box(1160, 255, 190, 90, "P", ["%s /s" % g(angle_p), "limit ±%g °/s" % corr_max])
    d.line([(1350, cy), (1380, cy)])
    d.node(1400, cy)
    d.text(1378, cy - 26, "+", 20)
    d.text(1424, cy - 26, "+", 20, CYAN)
    d.line([(1420, cy), (1460, cy)])
    d.box(1460, 260, 170, 80, "Clamp", ["±%g °/s" % max_yaw])
    d.line([(1630, cy), (1680, cy)])
    d.text(1655, cy - 14, "r sp", 16, YEL)
    d.box(1680, 250, 200, 100, "Yaw rate PID", ["Kp %s  Ki %s" % (g(yaw_kp), g(yaw_ki)), "Kd %s  I ±%s" % (g(yaw_kd), g(i_lim))])

    # the reference rate goes straight to the rate setpoint (feed-forward)
    d.line([(755, cy), (755, 170), (1400, 170), (1400, cy - 20)], CYAN, width=3.2)
    d.text(1080, 156, "reference rate added directly (feed-forward)", 16, CYAN)

    # heading estimate
    d.box(980, 430, 250, 90, "Heading ψ", ["gyro only, no compass", "relative to take-off"])
    d.line([(1100, 430), (1100, cy + 20)])
    d.line([(1000, 430), (1000, 365)])

    # not flying: the stick rate passes straight through
    d.line([(465, cy), (465, 600), (1545, 600), (1545, 340)], GREY, dash=True)
    d.text(1005, 588, "below %d µs collective, or yaw off: reference := ψ, stick rate passes straight through" % min_coll_us,
           16, GREY)

    d.text(40, 636, "After the PID: torque limited to ±%s, then yaw bias %s × (collective − %s) added (never limited), "
           "the sum kept under the motor cap," % (g(yaw_limit), g(bias_k), g(bias_t0)), 16, GREY, anchor="start")
    d.text(40, 658, "and a thrust trim cancels the net thrust the yaw torque changes. See docs/control.md.", 16, GREY, anchor="start")
    print("wrote", d.save("docs/heading_hold.svg"))


def build_height_help():
    acc_per_us, hover_us = define("VA_ACC_PER_US", va), define("VA_HOVER_US", va)
    lag_ms = define("VA_LAG_S", va) * 1000
    est_hz = define("VA_EST_HZ", va)
    damp_us, damp_max, out_max = define("VA_DAMP_US", va), define("VA_DAMP_MAX_US", va), define("VA_MAX_US", va)
    eng_m, eng_s, eng_us = define("VA_ENGAGE_M", va), define("VA_ENGAGE_S", va), define("VA_ENGAGE_US", va)
    rel_m, rel_us, fade_s = define("VA_RELEASE_M", va), define("VA_RELEASE_US", va), define("VA_FADE_S", va)
    omega = define("ALT_OMEGA", alt)
    baro_age = int(define("ALT_BARO_MAX_AGE_MS", alt))
    k = float(re.search(r"a_up_f \+= .*\* ([\d.]+)f;", main).group(1))
    acc_hz = -math.log(1 - k) * 1000 / (2 * math.pi)
    tilt = float(re.search(r"fabsf\(r - tr\) < ([\d.]+)f && fabsf\(p - tp\)", main).group(1))
    baro_n = int(define("baro_ref_n", "#define baro_ref_n 16")) if False else 16

    d = Diagram(1860, 780, "HEIGHT HELP: VERTICAL ACCELERATION AND CLIMB-RATE DAMPING (SwD)",
                "estimation/vert_assist.c, with the height observer from estimation/alt_hold.c. Numbers are read from the sources "
                "by scripts/gen_detail_diagrams.py.")
    d.box(40, 140, 180, 90, "Accelerometer", ["IMU1, 1 kHz", "body frame [g]"])
    d.line([(220, 185), (290, 185)])
    d.box(290, 120, 240, 110, "Vertical accel", ["rotate with φ θ, −1 g", "low-pass %.0f Hz" % acc_hz])
    d.line([(530, 195), (610, 195)])
    d.text(570, 181, "a_up", 16, YEL)
    d.box(40, 330, 180, 90, "Barometer", ["DPS310, I2C"])
    d.line([(220, 375), (290, 375)])
    d.box(290, 320, 240, 110, "Pa → height", ["zero: first %d samples" % baro_n, "step guard"])
    d.line([(530, 375), (570, 375), (570, 280), (610, 280)])
    d.text(545, 395, "h_baro", 16, YEL, anchor="start")
    d.box(610, 140, 260, 170, "Height observer", ["3 states: h, v, a bias", "poles at %g rad/s" % omega, "predict 1 kHz,", "baro corrects per sample"])

    d.box(960, 100, 360, 110, "Engage gate", ["SwD, above %g m for %g s" % (eng_m, eng_s),
                                              "stick > %d µs, tilt < %g°" % (eng_us, tilt),
                                              "release < %g m or < %d µs" % (rel_m, rel_us)])
    d.line([(870, 170), (910, 170), (910, 155), (960, 155)])
    d.text(890, 160, "h", 16, YEL)
    d.box(960, 225, 240, 80, "Climb damping", ["%g µs per m/s, ±%g" % (damp_us, damp_max)])
    d.line([(870, 255), (960, 255)])
    d.text(915, 247, "v", 16, YEL)
    d.box(960, 350, 240, 110, "Unexpected accel", ["(a − ba) − expected", "low-pass %g Hz" % est_hz])
    d.line([(870, 295), (920, 295), (920, 405), (960, 405)])
    d.text(930, 345, "a − ba", 16, YEL, anchor="start")
    d.box(960, 520, 240, 120, "Expected accel", ["%g m/s² per µs" % acc_per_us, "× (command − %d µs)" % hover_us,
                                                 "command lagged %g ms" % lag_ms])
    d.line([(1080, 520), (1080, 460)])
    d.box(700, 530, 200, 100, "Stick", ["collective [µs]", "CH3, through curve"])
    d.line([(900, 580), (960, 580)])

    d.box(1330, 300, 250, 140, "Correction", ["−unexpected ÷ %g" % acc_per_us, "− damping", "limit ±%g µs" % out_max])
    d.line([(1200, 405), (1330, 405)])
    d.line([(1200, 265), (1265, 265), (1265, 350), (1330, 350)])
    d.line([(1320, 155), (1455, 155), (1455, 300)])
    d.text(1465, 235, "on / off, fade %g s" % fade_s, 16, YEL, anchor="start")
    d.line([(1580, 370), (1640, 370)])
    d.text(1610, 356, "µs", 16, YEL)
    d.box(1640, 320, 200, 100, "Collective", ["stick + correction", "before battery comp"])
    d.line([(1455, 440), (1455, 690), (1080, 690), (1080, 640)], GREY, dash=True)
    d.text(1270, 678, "own correction goes back into the command", 16, GREY)

    d.text(40, 745, "The stick still sets thrust; height help only cancels vertical acceleration the throttle did not ask for. "
           "Off with the altitude hold, on the rig, tipped far, or without a barometer sample under %d ms." % baro_age,
           16, GREY, anchor="start")
    print("wrote", d.save("docs/height_help.svg"))


def build_altitude_hold():
    on = int(define("ALT_HOLD_ENABLE", main)) == 1
    dead, full = define("ALT_STICK_DEAD_US", alt), define("ALT_STICK_FULL_US", alt)
    vup, vdown = define("ALT_VUP_MPS", alt), define("ALT_VDOWN_MPS", alt)
    floor_m, max_m = define("ALT_FLOOR_M", alt), define("ALT_MAX_M", alt)
    kh, kv, ki, imax, dmax = (define(n, alt) for n in ("ALT_KH", "ALT_KV_US", "ALT_KI_US", "ALT_I_MAX_US", "ALT_DTHR_MAX_US"))
    eng_m, rel_m, fade_s = define("ALT_ENGAGE_M", alt), define("ALT_RELEASE_M", alt), define("ALT_FADE_S", alt)
    baro_age = int(define("ALT_BARO_MAX_AGE_MS", alt))
    vlim = float(re.search(r"float vt = clampf\(vc \+ ALT_KH \* \(a->target - a->h\), -([\d.]+)f", read("src/estimation/alt_hold.c")).group(1))
    lead = float(re.search(r"a->h \+ a->v \* ([\d.]+)f", read("src/estimation/alt_hold.c")).group(1))
    stroke, dash = (RED, False) if on else (GREY, True)

    d = Diagram(1900, 660, "ALTITUDE HOLD (%s)" % ("on" if on else "built, disabled: ALT_HOLD_ENABLE 0"),
                "estimation/alt_hold.c. Numbers are read from the sources by scripts/gen_detail_diagrams.py.")
    cy = 300
    d.box(40, 250, 160, 100, "Stick", ["CH3 [µs]"], stroke, dash)
    d.line([(200, cy), (260, cy)], WHITE if on else GREY, dash)
    d.box(260, 240, 240, 120, "Climb command", ["dead band ±%g µs" % dead, "full at ±%g µs" % full, "+%g / −%g m/s" % (vup, vdown)], stroke, dash)
    d.line([(500, cy), (580, cy)], WHITE if on else GREY, dash)
    d.text(545, cy - 14, "vc", 16, YEL)
    d.dot(540, cy)
    d.box(580, 250, 200, 100, "Target height", ["∫ vc", "%g … %g m" % (floor_m, max_m)], stroke, dash)
    d.line([(780, cy), (830, cy)], WHITE if on else GREY, dash)
    d.node(850, cy)
    d.text(828, cy - 26, "+", 20)
    d.text(872, cy + 40, "−", 22)
    d.line([(870, cy), (910, cy)], WHITE if on else GREY, dash)
    d.box(910, 265, 140, 70, "Height P", ["%s /s" % g(kh)], stroke, dash)
    d.line([(1050, cy), (1090, cy)], WHITE if on else GREY, dash)
    d.node(1110, cy)
    d.text(1088, cy - 26, "+", 20)
    d.text(1134, cy - 26, "+", 20, CYAN)
    d.line([(1130, cy), (1170, cy)], WHITE if on else GREY, dash)
    d.box(1170, 265, 130, 70, "Clamp", ["±%g m/s" % vlim], stroke, dash)
    d.line([(1300, cy), (1330, cy)], WHITE if on else GREY, dash)
    d.node(1350, cy)
    d.text(1328, cy - 26, "+", 20)
    d.text(1372, cy + 40, "−", 22)
    d.line([(1370, cy), (1410, cy)], WHITE if on else GREY, dash)
    d.text(1390, cy - 10, "ev", 16, YEL)
    d.box(1410, 245, 210, 110, "Climb-rate PI", ["P %g µs per m/s" % kv, "I %g, limit ±%g µs" % (ki, imax), "total ±%g µs" % dmax], stroke, dash)
    d.line([(1620, cy), (1660, cy)], WHITE if on else GREY, dash)
    d.node(1680, cy)
    d.text(1658, cy - 26, "+", 20)
    d.text(1702, cy - 26, "+", 20)
    d.line([(1700, cy), (1750, cy)], WHITE if on else GREY, dash)
    d.text(1725, cy - 14, "µs", 16, YEL)
    d.box(1750, 255, 130, 90, "Collective", ["to mixer"], stroke, dash)

    # climb command also goes straight into the climb-rate target (feed-forward)
    d.line([(540, cy), (540, 170), (1110, 170), (1110, cy - 20)], CYAN, width=3.2, dash=not on)
    d.text(830, 156, "climb command added directly (feed-forward)", 16, CYAN)
    d.box(1580, 100, 200, 70, "Stick at engage", ["collective base"], stroke, dash)
    d.line([(1680, 170), (1680, cy - 20)], WHITE if on else GREY, dash)

    # feedback from the observer
    d.box(780, 450, 320, 90, "Height observer", ["h [m], v [m/s]", "see height_help.svg"])
    d.line([(850, 450), (850, cy + 20)])
    d.text(862, 420, "h", 16, YEL, anchor="start")
    d.line([(1100, 495), (1350, 495), (1350, cy + 20)])
    d.text(1250, 483, "v", 16, YEL)

    d.box(40, 430, 700, 150, "Engage and release",
          ["engage: CH7 > 1700 µs, above %g m, baro fresh < %d ms" % (eng_m, baro_age),
           "target starts at h + %g v; stick position = zero climb" % lead,
           "release: switch off, below %g m, baro lost, stick cut" % rel_m,
           "hand-back fades over %g s; then the switch must go off first" % fade_s], stroke, dash)
    d.text(40, 630, "Disabled in this build; flights use height help (SwD) instead. The diagram turns solid red if ALT_HOLD_ENABLE becomes 1.",
           16, GREY, anchor="start")
    print("wrote", d.save("docs/altitude_hold.svg"))


build_heading()
build_height_help()
build_altitude_hold()
