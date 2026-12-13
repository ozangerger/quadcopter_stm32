#!/usr/bin/env python3
"""Turn the SD card logs (LOGnnnn.BIN) into CSV files with the columns of console key `l`.

    scripts/sdlog2csv.py /Volumes/FLIGHT/LOG0001.BIN [more files]

Each arming becomes logs/flight_NN.csv, numbered after the highest one there. The extra columns
gx_dps..az_mg are IMU1's unfiltered gyro and accelerometer, mean over each record. From version 3
every 1 kHz sample of both IMUs goes to logs/imu/flight_NN.csv as well. Standard library only.
"""
import argparse
import pathlib
import re
import struct
import sys

MAGIC, VERSIONS = 0x51A7, (1, 2, 3)
REC = {1: 128, 2: 128, 3: 256}           # bytes per record
HEADER, DATA, END, BARO = 1, 2, 3, 4
HEAD = struct.Struct("<HBBIII")          # magic, type, version, session, seq, ms
BARO_EVENT = struct.Struct("<48s8B8f2f4BIIBB2x")   # baro_event_t
INFO = struct.Struct("<I12f")            # sdlog_info_t
BIAS = struct.Struct("<6f")              # version 3: gyro bias of IMU1, IMU2, after INFO
SAMPLE = {1: struct.Struct("<36h3h3h"),  # fl_sample_t, gyro, acc
          2: struct.Struct("<36h3h3h10HHh")}   # ... rc channels, link, yaw
SAMPLE[3] = SAMPLE[2]
TICKS = struct.Struct("<48h8H4B2h")      # version 3, after the sample: sdlog_ticks_t
TAIL = struct.Struct("<48sI")            # why, dropped

# (column, divisor) in the order of fl_sample_t; divisor 0 = integer
F = [("roll", 10), ("pitch", 10), ("sp_roll", 10), ("sp_pitch", 10), ("gyro_r", 10), ("gyro_p", 10),
     ("rate_r", 10), ("rate_p", 10), ("tq_r_us", 10), ("tq_p_us", 10), ("gyro_z", 10), ("sp_z", 10),
     ("rate_z", 10), ("tq_y_us", 10), ("int_r_us", 10), ("int_p_us", 10), ("int_y_us", 10),
     ("thr_us", 0), ("m1", 0), ("m2", 0), ("m3", 0), ("m4", 0), ("vbat", 100), ("acc_roll", 10),
     ("acc_pitch", 10), ("acc_norm_mg", 0), ("acc_vib_mg", 10), ("acc_used", 0), ("i2_roll", 10),
     ("i2_pitch", 10), ("baro_cm", 0), ("alt_cm", 0), ("vz_cms", 0), ("alt_tgt_cm", 0),
     ("alt_dthr_us", 10), ("alt_hold", 0),
     ("gx_dps", 10), ("gy_dps", 10), ("gz_dps", 10), ("ax_mg", 0), ("ay_mg", 0), ("az_mg", 0)]
# Version 2 adds the receiver channels (us) as received, named after what the firmware uses them for.
F2 = F + [(n, 0) for n in ("rc_roll", "rc_pitch", "rc_thr", "rc_yaw", "rc_swa", "rc_swc", "rc_swb",
                           "rc_ch8", "rc_ch9", "rc_ch10", "rc_ok")] + [("yaw", 10)]
COLUMNS = {1: F, 2: F2, 3: F2}
DIV = 4                                  # IMU samples per record
IMU_COLUMNS = ["ms", "t1_us", "t2_us", "ok1", "ok2", "new1", "new2",
               *[f"{s}{n}{a}" for n in (1, 2) for s, u in (("g", ""), ("a", "")) for a in "xyz"],
               "temp1_c", "temp2_c", "use1", "use2"]


def segments(path):
    """Yields one dict per arming: info, rows of (ms, raw values), why, dropped, lost."""
    seg, session, last_seq = None, None, None
    with open(path, "rb") as f:
        head = f.read(HEAD.size)
        size = REC.get(head[3], 128) if len(head) == HEAD.size else 128    # by the first record's version
        f.seek(0)
        while True:
            r = f.read(size)
            if len(r) < size:
                break
            magic, kind, version, ses, seq, ms = HEAD.unpack_from(r)
            if magic == 0 and seg:                       # padding after a disarm
                continue
            if magic != MAGIC:
                break
            if version not in VERSIONS:
                sys.exit(f"{path}: log version {version}, this script reads {VERSIONS}")
            # A file left uncut by a power cut ends in old data: another session or an old count.
            if session is None:
                if kind != HEADER:
                    break
                session = ses
            elif ses != session or seq <= last_seq:
                break
            gap = 0 if last_seq is None else seq - last_seq - 1
            last_seq = seq
            body = r[HEAD.size:]
            if kind == HEADER:
                if seg:
                    yield seg
                seg = {"info": INFO.unpack_from(body), "version": version, "rows": [], "why": None, "dropped": 0,
                       "lost": 0, "events": [], "imu": [],
                       "bias": BIAS.unpack_from(body, INFO.size) if version >= 3 else None}
                continue
            seg["lost"] += gap
            if kind == DATA:
                seg["rows"].append((ms, SAMPLE[version].unpack_from(body)))
                if version >= 3:
                    seg["imu"].append((ms, TICKS.unpack_from(body, SAMPLE[version].size)))
            elif kind == BARO:
                seg["events"].append((ms, BARO_EVENT.unpack_from(body)))
            elif kind == END:
                why, dropped = TAIL.unpack_from(body)
                seg["why"] = why.split(b"\0")[0].decode(errors="replace")
                seg["dropped"] = dropped
    if seg:
        yield seg


def event_lines(ms, v):
    """Comment lines for one barometer step: what the sensor sent around it."""
    raw, rdy, pa, temp, cfg = v[0], v[1:9], v[9:17], v[17:19], v[19:23]
    i2c_ok, i2c_err, n, cfg_ok = v[23:27]
    regs = " ".join(f"{c:02x}" for c in cfg) if cfg_ok else "not read"
    out = [f"# baro step at {ms} ms: temp {temp[0]:.2f} -> {temp[1]:.2f} C, registers 06-09 {regs},"
           f" i2c ok {i2c_ok} err {i2c_err}"]
    for i in range(min(n, 8)):
        b = raw[6 * i:6 * i + 6]
        out.append(f"#   {i - 4:+d} raw {b[:3].hex()} {b[3:].hex()} rdy {rdy[i]:02x} {pa[i]:.1f} Pa")
    return out


def imu_rows(seg):
    """Every IMU sample: gyro in deg/s with the boot bias removed, accel in g, body axes."""
    bias = seg["bias"]
    for ms, v in seg["imu"]:
        lsb, t_us, flags, temp = v[:48], v[48:56], v[56:60], v[60:62]
        for k in range(DIV):
            f = flags[k]
            row = [ms - (DIV - 1 - k), t_us[2 * k], t_us[2 * k + 1], f & 1, f >> 1 & 1, f >> 2 & 1, f >> 3 & 1]
            for i in range(2):
                s = lsb[12 * k + 6 * i:12 * k + 6 * i + 6]
                row += [f"{s[a] / 16.4 - bias[3 * i + a]:.3f}" for a in range(3)]
                row += [f"{s[a] / 2048:.4f}" for a in range(3, 6)]
            yield row + [f"{temp[0] / 100:.2f}", f"{temp[1] / 100:.2f}", f >> 4 & 1, f >> 5 & 1]


def write_imu_csv(seg, source, out):
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "x") as f:
        f.write(f"# every IMU sample of {source}. g1/a1 = IMU1 gyro (deg/s) and accel (g), body axes FRD,"
                " not filtered. t1_us, t2_us: read time, wraps at 65536."
                " use1, use2: went into the estimate (both 0 before this was logged).\n")
        f.write("# gyro bias removed, IMU1 %+.4f %+.4f %+.4f, IMU2 %+.4f %+.4f %+.4f deg/s\n" % seg["bias"])
        f.write(",".join(IMU_COLUMNS) + "\n")
        for row in imu_rows(seg):
            f.write(",".join(map(str, row)) + "\n")


def write_csv(seg, source, out):
    """Writes the flight's CSV at `out` and, from version 3, the IMU samples in imu/ beside it."""
    period, *g = seg["info"]
    columns = COLUMNS[seg["version"]]
    why = seg["why"] or "not recorded (power lost or card write failed)"
    with open(out, "x") as f:
        f.write(f"# last disarm: {why}. {len(seg['rows'])} samples, {period} ms each. From {source}."
                f" Records lost: {seg['lost']}.\n")
        f.write("# gains: rate kp %g %g %g, ki %g %g %g, kd %g %g %g, angle p %g. level trim %.2f %.2f deg\n"
                % tuple(g))
        for ms, v in seg["events"]:
            f.write("\n".join(event_lines(ms, v)) + "\n")
        f.write("F,ms," + ",".join(n for n, _ in columns) + "\n")
        for ms, v in seg["rows"]:
            f.write(f"F,{ms}," + ",".join(str(x) if not d else f"{x / d:.{2 if d == 100 else 1}f}"
                                          for x, (_, d) in zip(v, columns)) + "\n")
    if seg["imu"]:
        write_imu_csv(seg, source, pathlib.Path(out).parent / "imu" / pathlib.Path(out).name)


def next_number(folder):
    nums = [int(m[1]) for p in folder.iterdir() if (m := re.match(r"flight_(\d+)", p.name))]
    return max(nums, default=0) + 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", type=pathlib.Path)
    ap.add_argument("-o", "--out", type=pathlib.Path,
                    default=pathlib.Path(__file__).resolve().parent.parent / "logs", help="output folder")
    ap.add_argument("--min-seconds", type=float, default=0.0, help="skip shorter armings (bench arming)")
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    for path in args.files:
        found = False
        for seg in segments(path):
            found = True
            secs = seg["rows"][-1][0] / 1000 if seg["rows"] else 0.0
            if not seg["rows"] or secs < args.min_seconds:
                print(f"{path.name}: skipped, {secs:.1f} s")
                continue
            out = args.out / f"flight_{next_number(args.out):02d}.csv"
            write_csv(seg, path.name, out)
            print(f"{path.name}: {out}  {secs:.1f} s, ended by {seg['why'] or 'power loss'},"
                  f" {seg['lost']} records lost")
        if not found:
            print(f"{path.name}: no log in it (an unused, prepared file)")


if __name__ == "__main__":
    main()
