#!/usr/bin/env python3
"""Replay logged flights through attitude filters and compare them with an after-the-fact reference.

    scripts/replay_att.py logs/flight_41.csv [more]

With logs/imu/flight_NN.csv (log version 3) both IMUs are used at 1 kHz; otherwise IMU1 from the
flight's own CSV at 250 Hz. There is no true attitude in flight, so the reference is built from the
gyro alone: it starts from the accelerometer at rest before take-off, and a constant gyro bias is
chosen so that it ends where the accelerometer at rest says after landing. It uses no accelerometer
in between, which is the part the filters get wrong. It assumes the bias did not change in flight;
with two IMUs, the gap between their two references shows how far that holds. Needs numpy, scipy.
"""
import argparse
import pathlib

import numpy as np
from scipy.signal import butter, sosfilt, sosfilt_zi

D2R = np.pi / 180
KP_GROUND, KP_FLIGHT_US = 1.0, 1300          # as in main.c


def read_csv(path, prefix):
    lines = [ln.split(",") for ln in path.read_text().splitlines()
             if ln.startswith(prefix) and not ln.endswith(" end")]
    names, data = lines[0], lines[1:]
    values = np.array([row[1:] if prefix == "F," else row for row in data], float)
    return {n: values[:, i] for i, n in enumerate(names[1:] if prefix == "F," else names)}


def load(path):
    """Time (s), throttle (us), and per IMU the gyro (deg/s, boot bias removed) and accel (g)."""
    c = read_csv(path, "F,")
    imu_path = path.parent / "imu" / path.name
    if imu_path.exists():
        text = [ln for ln in imu_path.read_text().splitlines() if not ln.startswith("#")]
        names = text[0].split(",")
        v = np.array([ln.split(",") for ln in text[1:]], float)
        d = {n: v[:, i] for i, n in enumerate(names)}
        t = d["ms"] / 1000
        imus = [(np.c_[d[f"g{k}x"], d[f"g{k}y"], d[f"g{k}z"]], np.c_[d[f"a{k}x"], d[f"a{k}y"], d[f"a{k}z"]])
                for k in (1, 2)]
    else:
        t = c["ms"] / 1000
        imus = [(np.c_[c["gx_dps"], c["gy_dps"], c["gz_dps"]],
                 np.c_[c["ax_mg"], c["ay_mg"], c["az_mg"]] / 1000)]
    return t, np.interp(t, c["ms"] / 1000, c["thr_us"]), imus


def tilt(a):
    """Roll and pitch (deg) of a body with accelerometer reading `a` at rest."""
    return np.array([np.arctan2(-a[1], -a[2]), np.arctan2(a[0], np.hypot(a[1], a[2]))]) / D2R


def quat(roll, pitch):
    cr, sr = np.cos(roll * D2R / 2), np.sin(roll * D2R / 2)
    cp, sp = np.cos(pitch * D2R / 2), np.sin(pitch * D2R / 2)
    return [cr * cp, sr * cp, cr * sp, -sr * sp]


def run(t, gyro, acc, thr, start, kp=0.0, ki=0.0):
    """Mahony filter as in attitude.c, with an optional integrator that learns the gyro bias.
    kp is the in-flight accelerometer gain; kp = 0 integrates the gyro alone. Returns roll, pitch."""
    fs = 1 / np.median(np.diff(t))
    lp = butter(2, 15.0, fs=fs, output="sos")
    zi = sosfilt_zi(lp)[:, :, None] * acc[0]
    af = sosfilt(lp, acc, axis=0, zi=zi)[0]
    q0, q1, q2, q3 = quat(*start)
    ix = iy = iz = 0.0
    out = np.empty((len(t), 2))
    dts = np.diff(t, prepend=t[0] - 1 / fs)
    for k, ((gx, gy, gz), (ax, ay, az), dt, us) in enumerate(zip((gyro * D2R).tolist(), af.tolist(),
                                                                 dts.tolist(), thr.tolist())):
        n = (ax * ax + ay * ay + az * az) ** 0.5
        if kp and abs(n - 1) < 0.25:
            mx, my, mz = -ax / n, -ay / n, -az / n
            vx, vy = 2 * (q1 * q3 - q0 * q2), 2 * (q0 * q1 + q2 * q3)
            vz = q0 * q0 - q1 * q1 - q2 * q2 + q3 * q3
            ex, ey, ez = my * vz - mz * vy, mz * vx - mx * vz, mx * vy - my * vx
            ix, iy, iz = ix + ki * ex * dt, iy + ki * ey * dt, iz + ki * ez * dt
            g = kp if us >= KP_FLIGHT_US else KP_GROUND
            gx, gy, gz = gx + g * ex, gy + g * ey, gz + g * ez
        gx, gy, gz = gx + ix, gy + iy, gz + iz
        h = 0.5 * dt
        q0, q1, q2, q3 = (q0 + h * (-q1 * gx - q2 * gy - q3 * gz), q1 + h * (q0 * gx + q2 * gz - q3 * gy),
                          q2 + h * (q0 * gy - q1 * gz + q3 * gx), q3 + h * (q0 * gz + q1 * gy - q2 * gx))
        n = (q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3) ** 0.5
        q0, q1, q2, q3 = q0 / n, q1 / n, q2 / n, q3 / n
        s = max(-1.0, min(1.0, 2 * (q0 * q2 - q3 * q1)))
        out[k] = (np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)), np.arcsin(s))
    return out / D2R


def windows(t, thr):
    """Sample masks: still on the ground before take-off, airborne, still after landing."""
    up = np.flatnonzero(thr > 1350)
    if not len(up):
        return None
    t_up, t_dn = t[up[0]], t[up[-1]]
    before = (t > 0.3) & (t < t_up - 1.0)
    after = (t > t_dn + 1.0) & (t < t[-1] - 0.1)
    air = (t > t_up + 1.5) & (t < t_dn - 1.0)
    rate = 1 / np.median(np.diff(t))
    if before.sum() < 0.8 * rate or after.sum() < 0.8 * rate or air.sum() < 15 * rate:
        return None
    return before, air, after


def reference(t, gyro, acc, thr, before, after):
    """Gyro alone between two still spots, with the constant x/y bias that joins them. Returns the
    roll/pitch history and that bias (deg/s)."""
    i0, i1 = (int(np.median(np.flatnonzero(m))) for m in (before, after))
    seg = slice(i0, i1 + 1)
    start, end = tilt(acc[before].mean(0)), tilt(acc[after].mean(0))

    def path(b):
        return run(t[seg], gyro[seg] - np.array([b[0], b[1], 0.0]), acc[seg], thr[seg], start)

    b = np.zeros(2)
    for _ in range(3):                                   # Newton, numeric Jacobian
        base = path(b)
        err = base[-1] - end
        jac = np.column_stack([(path(b + d)[-1] - base[-1]) / 0.01 for d in np.eye(2) * 0.01])
        b = b - np.linalg.solve(jac, err)
    out = np.full((len(t), 2), np.nan)
    out[seg] = path(b)
    return out, b


def align(imus, before, air):
    """IMU2 turned and offset into IMU1's frame: the rotation from the two gyros in flight, the accel
    offset from both at rest before take-off."""
    (g1, a1), (g2, a2) = imus
    lp = butter(4, 10.0, fs=1000, output="sos")
    x, y = sosfilt(lp, g2, axis=0)[air], sosfilt(lp, g1, axis=0)[air]
    m = np.linalg.lstsq(np.c_[x, np.ones(len(x))], y, rcond=None)[0][:3].T
    u, _, vt = np.linalg.svd(m)                          # nearest rotation: drop the scale errors
    r = u @ vt
    offset = a1[before].mean(0) - (a2 @ r.T)[before].mean(0)
    return r, g2 @ r.T, a2 @ r.T + offset


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("flights", nargs="+", type=pathlib.Path)
    args = ap.parse_args()
    totals = {}
    for path in args.flights:
        t, thr, imus = load(path)
        w = windows(t, thr)
        if w is None:
            print(f"\n{path.name}: skipped (needs a still spot before and after, and 15 s in the air)")
            continue
        before, air, after = w
        sources = {"IMU1": imus[0]}
        refs = [reference(t, *imus[0], thr, before, after)]
        if len(imus) == 2:
            r, g2, a2 = align(imus, before, air)
            sources["IMU2"] = (g2, a2)
            sources["both"] = ((imus[0][0] + g2) / 2, (imus[0][1] + a2) / 2)
            refs.append(reference(t, g2, a2, thr, before, after))
            angles = np.array([r[2, 1], r[0, 2], r[1, 0]]) / D2R
            print(f"\n{path.name}: {t[air].ptp():.0f} s airborne. IMU2 turned {angles[0]:+.2f} {angles[1]:+.2f}"
                  f" {angles[2]:+.2f} deg about x y z against IMU1")
            gap = refs[0][0][air] - refs[1][0][air]
            print(f"  reference: the two IMUs' own differ by {np.sqrt((gap ** 2).mean()):.2f} deg rms"
                  f" (bias found, x y deg/s: IMU1 {refs[0][1][0]:+.3f} {refs[0][1][1]:+.3f},"
                  f" IMU2 {refs[1][1][0]:+.3f} {refs[1][1][1]:+.3f})")
        else:
            print(f"\n{path.name}: {t[air].ptp():.0f} s airborne, IMU1 only. Reference bias x y:"
                  f" {refs[0][1][0]:+.3f} {refs[0][1][1]:+.3f} deg/s")
        ref = sum(p for p, _ in refs) / len(refs)

        print(f"  {'filter':30}{'error against the reference, deg rms (roll, pitch)':>52}{'mean':>16}")
        variants = [("kp 0.1 (as flown)", 0.1, 0.0), ("kp 0.2", 0.2, 0.0),
                    ("kp 0.1 + bias, ki 0.003", 0.1, 0.003), ("kp 0.2 + bias, ki 0.01", 0.2, 0.01)]
        start = tilt(imus[0][1][before].mean(0))
        for src, (gyro, acc) in sources.items():
            for name, kp, ki in variants:
                start = tilt(acc[before].mean(0))
                e = (run(t, gyro, acc, thr, start, kp, ki) - ref)[air]
                rms, mean = np.sqrt((e ** 2).mean(0)), e.mean(0)
                label = f"{src}, {name}"
                totals.setdefault((len(imus), label), []).append(rms)
                print(f"  {label:30}{rms[0]:40.2f} {rms[1]:5.2f}{mean[0]:+12.2f} {mean[1]:+5.2f}")

    single = {k[1]: v for k, v in totals.items() if k[0] == 1}
    if single and len(next(iter(single.values()))) > 1:
        print(f"\nmean over {len(next(iter(single.values())))} single-IMU flights, deg rms (roll, pitch)")
        for label, v in single.items():
            m = np.mean(v, axis=0)
            print(f"  {label:30}{m[0]:6.2f} {m[1]:5.2f}")


if __name__ == "__main__":
    main()
