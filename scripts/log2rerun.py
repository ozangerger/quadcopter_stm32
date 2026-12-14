#!/usr/bin/env python3
"""Replay a flight log as a 3D quadcopter in Rerun, with the plots on the same time line.

    scripts/log2rerun.py                        # the newest logs/flight_NN.csv
    scripts/log2rerun.py logs/flight_52.csv [more files]
    rerun logs/plot/flight_54.rrd               # open it

Writes logs/plot/<same name>.rrd. Needs rerun-sdk (pip install rerun-sdk).

In the 3D view: the drone takes the logged roll, pitch and yaw, at the barometer height (cleaned up, see replay_height); the thin green
outline is the roll and pitch setpoint; the arrows are the motor commands. Front is red, rear blue. The log has no horizontal
position, so the drone stays above one spot.
"""
import argparse
import math
import pathlib
import re
import sys

import numpy as np
import rerun as rr
import rerun.blueprint as rrb

ROOT = pathlib.Path(__file__).resolve().parent.parent

ARM = 0.225 * math.sin(math.radians(45))   # motor offset in x and y, m (docs/control.md)
PROP_R = 0.12                              # drawn only
# Motor positions M1..M4 in the viewer's axes: x forward, y LEFT, z up. M1 front-right, then
# clockwise seen from above (MIX in src/controller.c).
MOTORS = np.array([[ARM, -ARM, 0], [-ARM, -ARM, 0], [-ARM, ARM, 0], [ARM, ARM, 0]])
FRONT, REAR = [230, 70, 60], [50, 110, 210]
COLOURS = [FRONT, REAR, REAR, FRONT]
SETPOINT = [60, 170, 90]
LINES = [[31, 119, 180], [255, 127, 14], [44, 160, 44], [214, 39, 40]]   # plot curves, in order
THRUST_M_PER_US = 0.3 / 700.0              # arrow length: 0.3 m at 1700 us

PLOTS = [  # view name, entity path, columns
    ("Roll (deg)", "plots/roll", ["roll", "sp_roll"]),
    ("Pitch (deg)", "plots/pitch", ["pitch", "sp_pitch"]),
    ("Height (cm)", "plots/height", ["alt_cm", "alt_tgt_cm", "replay_cm"]),
    ("Motors (us)", "plots/motors", ["m1", "m2", "m3", "m4"]),
    ("Sticks (us)", "plots/sticks", ["rc_roll", "rc_pitch", "rc_thr", "rc_yaw"]),
    ("Battery (V)", "plots/battery", ["vbat"]),
]


def read_log(path):
    """{column: array} of a flight log."""
    header, rows = None, []
    with open(path) as f:
        for line in f:
            p = line.strip().split(",")
            if header is None:
                if p[0] == "F":
                    header = p
            elif p[0] == "F" and len(p) == len(header):
                rows.append(p[1:])
    if header is None or not rows:
        sys.exit(f"{path}: no flight log rows")
    data = np.array(rows, dtype=float)
    return {name: data[:, i] for i, name in enumerate(header[1:])}


def replay_height(log):
    """Height in m for the 3D drone. The barometer jumps when the props spin up near the ground and
    often does not return to zero after landing, so: zero until take-off and once the motors stop,
    the reading left after landing is taken out as a linear drift over the flight, and 1 s centred
    averages smooth the rest. The take-off time is a guess from the throttle. A log that never gets
    above 50 cm with the motors on is left as it is."""
    t, alt, thr = log["ms"] / 1000, log["alt_cm"] / 100, log["thr_us"]
    running = np.max([log[f"m{i}"] for i in range(1, 5)], axis=0) > 1000
    high = running & (alt > 0.5)
    if not high.any():
        return alt
    first = np.argmax(thr >= np.median(thr[high]) - 40)              # first near-hover throttle
    last = len(t) - 1 - np.argmax(running[::-1])                     # last sample with motors on
    width = min(len(t), int(round(1 / (t[1] - t[0]))) | 1)           # 1 s of samples

    def average(x):
        return np.convolve(np.pad(x, width // 2, mode="edge"), np.ones(width) / width, "valid")

    after = alt[last + 1:]                                           # empty if it never stopped
    left = np.median(after) if after.size else 0.0
    height = average(alt) - np.interp(t, [t[first], t[last]], [0.0, left])
    height[:first] = 0
    height[last + 1:] = 0
    return np.clip(average(height), 0, None)                         # the second turns steps into ramps


def quaternions(roll, pitch, yaw):
    """(x, y, z, w) rows from angles in degrees. The firmware is front-right-down (roll: right side
    down, pitch: nose up, yaw: nose right); the viewer is front-left-up, so pitch and yaw change sign."""
    r, p, y = (np.radians(a) / 2 for a in (roll, -pitch, -yaw))
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.column_stack([sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy])


def circle(centre):
    a = np.linspace(0, 2 * math.pi, 33)
    return centre + PROP_R * np.column_stack([np.cos(a), np.sin(a), np.zeros_like(a)])


def draw_drone(path, colours, radius):
    arms = [[[0, 0, 0], m] for m in MOTORS]
    props = [circle(m) for m in MOTORS]
    nose = [[0, 0, 0], [0.12, 0, 0]]
    rr.log(f"{path}/frame", rr.LineStrips3D(arms + props + [nose], radii=radius,
                                            colors=colours + colours + [FRONT]), static=True)


def export(path, out_dir):
    log = read_log(path)
    n = len(log["ms"])
    seconds = log["ms"] / 1000
    zero = np.zeros(n)
    col = lambda name: log.get(name, zero)

    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / (path.stem + ".rrd")
    plots = [rrb.TimeSeriesView(name=name, origin=origin) for name, origin, cols in PLOTS
             if any(c in log for c in cols)]
    blueprint = rrb.Blueprint(
        rrb.Horizontal(rrb.Spatial3DView(name="Replay (height: cleaned-up barometer)", origin="world",
                                         eye_controls=rrb.EyeControls3D(position=[-2.6, 1.6, 1.9],
                                                                        look_target=[0, 0, 0.8])),
                       rrb.Vertical(*plots), column_shares=[3, 2]),
        rrb.TimePanel(timeline="time", state="expanded"),
        collapse_panels=True)
    rr.init("quadcopter_replay", recording_id=path.stem)
    rr.save(out, default_blueprint=blueprint)

    rr.log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
    draw_drone("world/drone", COLOURS, 0.008)
    draw_drone("world/setpoint", [SETPOINT] * 4, 0.003)

    index = [rr.TimeColumn("time", duration=seconds)]
    height = replay_height(log) if "alt_cm" in log else zero
    log = {**log, "replay_cm": height * 100}
    position = np.column_stack([zero, zero, height])
    for entity, roll, pitch in (("world/drone", col("roll"), col("pitch")),
                                ("world/setpoint", col("sp_roll"), col("sp_pitch"))):
        rr.send_columns(entity, indexes=index, columns=rr.Transform3D.columns(
            translation=position, quaternion=quaternions(roll, pitch, col("yaw"))))

    # Motor arrows, in the drone's own frame. 50 Hz is enough to watch and keeps the file small.
    every = slice(None, None, 5)
    pulses = np.column_stack([col(f"m{i}") for i in range(1, 5)])[every]
    vectors = np.zeros((len(pulses), 4, 3))
    vectors[:, :, 2] = np.clip(pulses - 1000, 0, None) * THRUST_M_PER_US
    rr.log("world/drone/thrust", rr.Arrows3D.from_fields(colors=COLOURS, radii=0.006), static=True)
    rr.send_columns("world/drone/thrust", indexes=[rr.TimeColumn("time", duration=seconds[every])],
                    columns=rr.Arrows3D.columns(
                        origins=np.tile(MOTORS, (len(pulses), 1)),
                        vectors=vectors.reshape(-1, 3)).partition([4] * len(pulses)))

    for _, origin, cols in PLOTS:
        for name, colour in zip(cols, LINES):
            if name in log and not (name == "alt_tgt_cm" and not log[name].any()):
                rr.log(f"{origin}/{name}", rr.SeriesLines(names=name, colors=colour), static=True)
                rr.send_columns(f"{origin}/{name}", indexes=index, columns=rr.Scalars.columns(scalars=log[name]))
    rr.disconnect()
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
    args = ap.parse_args()
    for path in args.files or [newest()]:
        out = export(path, args.out)
        print(f"{out}\n  rerun {out}")


if __name__ == "__main__":
    main()
