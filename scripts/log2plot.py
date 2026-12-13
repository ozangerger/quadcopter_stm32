#!/usr/bin/env python3
"""Prepare a log for PlotJuggler: no comment or end lines, time in seconds in column `t`.

    scripts/log2plot.py                      # the newest logs/flight_NN.csv
    scripts/log2plot.py logs/flight_29.csv [more files]

Flight logs from the SD card also get the controller's terms for each axis, rebuilt from what was
logged (tabs "Roll control", "Pitch control", "Yaw control"; docs/flight_log.md).

Works on flight logs (`l` and SD card), identification (`k`) and raw captures (`g`). Writes
logs/plot/<same name>.csv and <same name>.xml (the layout scripts/plotjuggler.xml, pointed at that
file) and prints the command that opens them. Standard library only.
"""
import argparse
import math
import pathlib
import re
import sys
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent.parent

# The controller as in src/controller.c and src/main.c. Keep in step with them.
ANGLE_FF_UP_TO = {42: 0.6}          # FF_ANGLE_GAIN by flight number; later flights: FF
FF, FF_LPF_HZ, DTERM_LPF_HZ, MAX_RP_RATE = 0.45, 10.0, 50.0, 150.0
CTRL_IDLE, RUN_MIN_US, MOTOR_MAX_US = 0.15, 1150.0, 2000.0
TILT_MIN_COLL, YAW_BIAS_K, YAW_BIAS_T0 = 0.385, 0.40, 0.33
MAX_YAW_RATE, YAW_REF_ACCEL, DEADBAND_US = 90.0, 150.0, 8
BATT_REF_V, BATT_COMP_EXP, BATT_COMP_TAU_S = 11.1, 1.6, 2.0
HEADING_HOLD_FROM = 37              # first flight that ramped the yaw stick
NEEDED = {"roll", "pitch", "sp_roll", "sp_pitch", "rate_r", "rate_p", "rate_z", "sp_z", "thr_us", "vbat",
          "tq_r_us", "tq_p_us", "tq_y_us", "int_r_us", "int_p_us", "int_y_us", "rc_yaw"}


def read_gains(path):
    """(rate P, rate I, rate D per axis, angle P) from the log's header, or None."""
    with open(path) as f:
        for line in f:
            if not line.startswith("#"):
                return None
            m = re.search(r"rate kp (.+?), ki (.+?), kd (.+?), angle p ([\d.]+?)\. ", line)
            if m:
                kp, ki, kd = ([float(x) for x in m[i].split()] for i in (1, 2, 3))
                return kp, ki, kd, float(m[4])


def controller_terms(columns, rows, gains, ff_gain, ramp_yaw):
    """Extra columns: what each part of the controller asked for. Angles in deg, rates in deg/s,
    torques in us of motor command. The *_rest_us columns are the logged total minus the rebuilt
    parts: close to zero unless the yaw cap acted (or this file is out of step with the firmware)."""
    kp, _, kd, angle_p = gains
    col = {n: [float(r[i]) for r in rows] for i, n in enumerate(columns) if n in NEEDED or n == "ms"}
    n = len(rows)
    dt = (col["ms"][1] - col["ms"][0]) / 1000 if n > 1 else 0.004
    alpha = lambda hz: dt / (dt + 1 / (2 * math.pi * hz))
    out = {}
    for axis, k, i in (("roll", "r", 0), ("pitch", "p", 1)):
        sp, att, rate = col["sp_" + axis], col[axis], col["rate_" + k]
        tq, integ = col[f"tq_{k}_us"], col[f"int_{k}_us"]
        cmd_rate = d_lpf = 0.0
        t = {s: [0.0] * n for s in ("angle_p_dps", "ff_dps", "rate_sp_dps", "gyro_dps", "p_us", "d_us", "rest_us")}
        for j in range(n):
            if j:
                cmd_rate += alpha(FF_LPF_HZ) * ((sp[j] - sp[j - 1]) / dt - cmd_rate)
                d_lpf += alpha(DTERM_LPF_HZ) * ((rate[j] - rate[j - 1]) / dt - d_lpf)
            t["angle_p_dps"][j] = angle_p * (sp[j] - att[j])
            t["ff_dps"][j] = ff_gain * cmd_rate
            t["rate_sp_dps"][j] = max(-MAX_RP_RATE, min(MAX_RP_RATE, t["angle_p_dps"][j] + t["ff_dps"][j]))
            t["gyro_dps"][j] = rate[j]
            t["p_us"][j] = 1000 * kp[i] * math.radians(t["rate_sp_dps"][j] - rate[j])
            t["d_us"][j] = -1000 * kd[i] * math.radians(d_lpf)
            t["rest_us"][j] = tq[j] - t["p_us"][j] - integ[j] - t["d_us"][j]
        out.update({f"{axis}_{s}": v for s, v in t.items()})

    t = {s: [0.0] * n for s in ("stick_dps", "hold_dps", "p_us", "bias_us", "rest_us")}
    vf, ramped = col["vbat"][0] if n else 0.0, 0.0
    for j in range(n):
        d = col["rc_yaw"][j] - 1500
        d = 0.0 if -DEADBAND_US < d < DEADBAND_US else d - math.copysign(DEADBAND_US, d)
        want = max(-1.0, min(1.0, d / (500 - DEADBAND_US))) * MAX_YAW_RATE
        thr = max(0.0, col["thr_us"][j] - RUN_MIN_US) / (MOTOR_MAX_US - RUN_MIN_US)
        flying = CTRL_IDLE + thr * (1 - CTRL_IDLE) >= TILT_MIN_COLL
        step = YAW_REF_ACCEL * dt
        ramped = ramped + max(-step, min(step, want - ramped)) if flying and ramp_yaw else want
        t["stick_dps"][j] = ramped
        t["hold_dps"][j] = col["sp_z"][j] - ramped
        t["p_us"][j] = 1000 * kp[2] * math.radians(col["sp_z"][j] - col["rate_z"][j])
        # The yaw bias follows the throttle before battery compensation, so undo that first.
        vf += (col["vbat"][j] - vf) * dt / (dt + BATT_COMP_TAU_S)
        comp = max(0.75, min(1.25, (BATT_REF_V / vf) ** BATT_COMP_EXP)) if vf > 6 else 1.0
        coll = CTRL_IDLE + thr / comp * (1 - CTRL_IDLE)
        t["bias_us"][j] = 1000 * YAW_BIAS_K * max(0.0, coll - YAW_BIAS_T0)
        t["rest_us"][j] = col["tq_y_us"][j] - t["p_us"][j] - col["int_y_us"][j] - t["bias_us"][j]
    out.update({f"yaw_{s}": v for s, v in t.items()})
    return out


def export(path, out_dir, ff_gain=None):
    header, rows = None, []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or line.endswith(" end"):
                continue
            p = line.split(",")
            if header is None:
                if p[0] not in ("F", "I", "R"):
                    continue                            # console noise above the log
                header = p
            elif p[0] == header[0] and len(p) == len(header):
                rows.append(p)
    if header is None or not rows:
        sys.exit(f"{path}: no log rows")
    # second column: ms since the start, or the sample number at 1 kHz (raw capture)
    if header[1] not in ("ms", "i"):
        sys.exit(f"{path}: unknown time column {header[1]!r}")
    extra = {}
    gains = read_gains(path)
    if gains and NEEDED <= set(header):
        m = re.fullmatch(r"flight_(\d+)", path.stem)
        number = int(m[1]) if m else None
        if ff_gain is None:
            ff_gain = next((g for last, g in sorted(ANGLE_FF_UP_TO.items()) if number and number <= last), FF)
        extra = controller_terms(header, rows, gains, ff_gain, number is None or number >= HEADING_HOLD_FROM)
        print(f"{path.name}: controller terms rebuilt with angle feedforward {ff_gain}")
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / (path.stem + ".csv")
    with open(out, "w") as f:
        f.write("t," + ",".join(header[2:] + list(extra)) + "\n")
        for j, p in enumerate(rows):
            f.write(f"{int(p[1]) / 1000:.3f}," + ",".join(p[2:] + [f"{v[j]:.2f}" for v in extra.values()]) + "\n")
    return out


def layout_for(csv):
    """A layout for one log: curves the log lacks are left out (older logs have fewer columns), and the
    data file is named in it, because PlotJuggler takes the CSV settings (time column t) without
    asking only then."""
    with open(csv) as f:
        columns = set(f.readline().strip().split(","))
    root = ET.parse(ROOT / "scripts" / "plotjuggler.xml").getroot()
    window = root.find("tabbed_widget")
    for tab in window.findall("Tab"):
        split = tab.find("Container/DockSplitter")
        for area in split.findall("DockArea"):
            plot = area.find("plot")
            for curve in plot.findall("curve"):
                if curve.get("name") not in columns:
                    plot.remove(curve)
            if not plot.findall("curve"):
                split.remove(area)
        n = len(split)
        if n:
            split.set("count", str(n))
            split.set("sizes", ";".join([f"{1 / n:.4f}"] * n))
        else:
            window.remove(tab)
    fi = ET.SubElement(ET.SubElement(root, "previouslyLoaded_Datafiles"), "fileInfo",
                       filename=csv.name, prefix="")
    ET.SubElement(ET.SubElement(fi, "plugin", ID="DataLoad CSV"), "parameters",
                  time_axis="t", delimiter="0", skip_rows="0")
    out = csv.with_suffix(".xml")
    ET.ElementTree(root).write(out, encoding="UTF-8", xml_declaration=True)
    return out


def newest():
    logs = [(int(m[1]), p) for p in (ROOT / "logs").glob("flight_*.csv")
            if (m := re.fullmatch(r"flight_(\d+)\.csv", p.name))]
    if not logs:
        sys.exit("no logs/flight_NN.csv")
    return max(logs)[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="*", type=pathlib.Path)
    ap.add_argument("-o", "--out", type=pathlib.Path, default=ROOT / "logs" / "plot", help="output folder")
    ap.add_argument("--ff", type=float, help="angle feedforward the flight flew with (default: by flight number)")
    args = ap.parse_args()
    for path in args.files or [newest()]:
        out = export(path, args.out, args.ff)
        print(f"{out}\n  ros2 run plotjuggler plotjuggler -l {layout_for(out)}")


if __name__ == "__main__":
    main()
