#!/usr/bin/env python3
"""Compare attitude estimators on a simulated hover: one tilt axis, angle loop closed on the estimate.

    scripts/sim_ekf.py                  # table of tilt error and speed per estimator and case

Estimators: Mahony as flown (accel gain 0.1), with its best gain, and with a gyro-bias integrator; an EKF that treats the
accelerometer as gravity (tilt, gyro bias); an EKF with rotor drag (tilt, velocity, gyro bias); and,
for comparison, the same with a ground-speed sensor (optical flow, not fitted yet), accel bias and wind.
Each is tuned once, on the "expected" case, and then left alone in the others. Small angles make both
EKFs linear, so one gain sequence serves all runs. Needs numpy and scipy.

The model is only as good as its assumptions. Measured from flights 36-40: accelerometer noise
(about 12 mg/sqrt(Hz), 0.1-15 Hz). Assumed: the drag coefficient (flights 23/24 show a weak signal
of about 10 mg), accelerometer and gyro bias, wind, and a pilot who stops the drift by eye.
"""
import numpy as np
from scipy.signal import butter, lfilter

G, DT, T, SKIP, RUNS = 9.81, 0.004, 70.0, 10.0, 60
N = int(T / DT)
DRAG = 0.30                   # 1/s: horizontal specific force = -DRAG * airspeed
ACC_DENS = 0.012 * G          # (m/s2)/sqrt(Hz)
ANGLE_P, RATE_TAU = 3.0, 0.1  # angle loop as flown; rate loop as a first-order lag
PILOT_GAIN, PILOT_LAG = 0.05, 0.3          # rad of setpoint per m/s of drift, seen after this long

# name: accel bias (mg rms), wind gusts (m/s rms), gyro bias (deg/s rms), true drag / assumed, its spread
CASES = {
    "ideal":            (0,  0.0, 0.05, 1.0, 0.0),
    "expected":         (10, 0.3, 0.05, 1.0, 0.3),
    "accel bias 16 mg": (16, 0.3, 0.05, 1.0, 0.3),
    "wind 1 m/s":       (10, 1.0, 0.05, 1.0, 0.3),
    "drag half":        (10, 0.3, 0.05, 0.5, 0.3),
    "gyro bias 0.3":    (10, 0.3, 0.30, 1.0, 0.3),
}


def ou(rng, rms, tau, shape):
    """Noise with the given rms and correlation time."""
    a = np.exp(-DT / tau)
    w = rng.standard_normal(shape) * rms * np.sqrt(1 - a * a)
    w[0] = rng.standard_normal(shape[1]) * rms
    return lfilter([1], [1, -a], w, axis=0)


def gains(F, H, Q, r, p0):
    """Kalman gain at every step, from the initial uncertainty p0 (standard deviations)."""
    P, out = np.diag(np.square(p0)), np.empty((N, len(p0)))
    for i in range(N):
        P = F @ P @ F.T + Q
        K = P @ H.T / (H @ P @ H.T + r)
        P = P - K @ H @ P
        out[i] = K[:, 0]
    return out


TILT0, BIAS0 = np.radians(0.3), np.radians(0.1)     # what the filters assume at take-off


def mahony(kp, ki=0.0):
    b, a = butter(2, 15.0, fs=1 / DT)

    def step(state, gyro, acc, i):
        th, bg, z = state
        f, z = lfilter(b, a, acc[None, :], axis=0, zi=z)
        e = -f[0] / G - th
        bg = bg - DT * ki * e
        th = th + DT * (gyro - bg + kp * e)
        return (th, bg, z), th

    return (np.zeros(RUNS), np.zeros(RUNS), np.zeros((2, RUNS))), step


def ekf_gravity(sigma_tilt):
    """sigma_tilt: how wrong the accelerometer is as a tilt sensor, rad per sqrt(Hz)."""
    F = np.array([[1, -DT], [0, 1]])
    H = np.array([[1.0, 0]])
    Q = np.diag([(0.002 ** 2) * DT, (2e-5 ** 2) * DT])
    K = gains(F, H, Q, sigma_tilt ** 2 / DT, [TILT0, BIAS0])

    def step(x, gyro, acc, i):
        th, bg = x
        th = th + DT * (gyro - bg)
        e = -acc / G - th
        th, bg = th + K[i, 0] * e, bg + K[i, 1] * e
        return (th, bg), th

    return (np.zeros(RUNS), np.zeros(RUNS)), step


def ekf_drag(q_vel):
    """q_vel: how far the velocity can stray from the drag model, m/s per sqrt(s)."""
    F = np.array([[1, 0, -DT], [G * DT, 1 - DRAG * DT, 0], [0, 0, 1]])
    H = np.array([[0, -DRAG, 0.0]])
    Q = np.diag([(0.002 ** 2) * DT, q_vel ** 2 * DT, (2e-5 ** 2) * DT])
    K = gains(F, H, Q, ACC_DENS ** 2 / DT, [TILT0, 0.05, BIAS0])

    def step(x, gyro, acc, i):
        th, v, bg = x
        th, v = th + DT * (gyro - bg), v + DT * (G * th - DRAG * v)
        e = acc + DRAG * v
        th, v, bg = th + K[i, 0] * e, v + K[i, 1] * e, bg + K[i, 2] * e
        return (th, v, bg), th

    return (np.zeros(RUNS), np.zeros(RUNS), np.zeros(RUNS)), step


FLOW_EVERY, FLOW_NOISE = 5, 0.10      # optical flow: 50 Hz, m/s rms per sample, no delay modelled


def ekf_flow(q_ba):
    """Drag EKF plus ground speed from optical flow, with accel bias and wind states.
    q_ba: accel bias walk, (m/s2) per sqrt(s)."""
    w_tau, w_rms = 3.0, 0.3                                    # the gusts the filter expects
    a = 1 - DT / w_tau
    F = np.array([[1, 0, -DT, 0, 0], [G * DT, 1 - DRAG * DT, 0, 0, DRAG * DT], [0, 0, 1, 0, 0],
                  [0, 0, 0, 1, 0], [0, 0, 0, 0, a]])
    Q = np.diag([(0.002 ** 2) * DT, 0.02 ** 2 * DT, (2e-5 ** 2) * DT, q_ba ** 2 * DT, w_rms ** 2 * (1 - a * a)])
    H = np.array([[0, -DRAG, 0, 1.0, DRAG], [0, 1.0, 0, 0, 0]])
    R = np.diag([ACC_DENS ** 2 / DT, FLOW_NOISE ** 2])
    P = np.diag(np.square([TILT0, 0.05, BIAS0, 0.01 * G, w_rms]))
    K = np.zeros((N, 5, 2))
    for i in range(N):
        P = F @ P @ F.T + Q
        m = 2 if i % FLOW_EVERY == 0 else 1
        k = P @ H[:m].T @ np.linalg.inv(H[:m] @ P @ H[:m].T + R[:m, :m])
        P = P - k @ H[:m] @ P
        K[i, :, :m] = k

    def step(x, gyro, acc, i, flow):
        th, v, bg, ba, w = x
        th, v, w = th + DT * (gyro - bg), v + DT * (G * th - DRAG * (v - w)), a * w
        e = np.array([acc - (ba - DRAG * (v - w)), flow - v])
        d = K[i] @ e
        th, v, bg, ba, w = th + d[0], v + d[1], bg + d[2], ba + d[3], w + d[4]
        return (th, v, bg, ba, w), th

    step.wants_flow = True
    return tuple(np.zeros(RUNS) for _ in range(5)), step


def simulate(case, estimator, seed=1):
    """Returns (rms tilt estimation error in deg, rms ground speed in m/s)."""
    ba_mg, gust, bg_dps, drag_ratio, drag_spread = CASES[case]
    rng = np.random.default_rng(seed)                  # same noise for every estimator
    k = DRAG * drag_ratio * np.exp(rng.standard_normal(RUNS) * drag_spread)
    ba = rng.standard_normal(RUNS) * ba_mg * G / 1000 + ou(rng, 0.3 * ba_mg * G / 1000, 20.0, (N, RUNS))
    bg = rng.standard_normal(RUNS) * np.radians(bg_dps)
    wind = ou(rng, gust, 3.0, (N, RUNS)) if gust else np.zeros((N, RUNS))
    shake = ou(rng, np.radians(3.0), 0.3, (N, RUNS))   # rate disturbance: about 1 deg of tilt jitter
    n_acc = rng.standard_normal((N, RUNS)) * ACC_DENS * np.sqrt(0.5 / DT)
    n_gyro = rng.standard_normal((N, RUNS)) * np.radians(0.02) * np.sqrt(0.5 / DT)

    n_flow = np.random.default_rng(seed + 100).standard_normal((N, RUNS)) * FLOW_NOISE
    state, step = estimator
    th, q, v, est = (np.zeros(RUNS) for _ in range(4))
    lag = int(PILOT_LAG / DT)
    seen = np.zeros((lag, RUNS))
    err2, v2 = np.zeros(RUNS), np.zeros(RUNS)
    for i in range(N):
        sp = np.clip(-PILOT_GAIN * seen[i % lag], -0.1, 0.1)
        seen[i % lag] = v
        q += DT * (ANGLE_P * (sp - est) + shake[i] - q) / RATE_TAU
        th += DT * q
        v += DT * (G * th - k * (v - wind[i]))
        acc = -k * (v - wind[i]) + ba[i] + n_acc[i]
        if getattr(step, "wants_flow", False):
            state, est = step(state, q + bg + n_gyro[i], acc, i, v + n_flow[i])
        else:
            state, est = step(state, q + bg + n_gyro[i], acc, i)
        if i * DT >= SKIP:
            err2 += (est - th) ** 2
            v2 += v ** 2
    n = N - int(SKIP / DT)
    return np.degrees(np.sqrt(err2.mean() / n)), np.sqrt(v2.mean() / n)


def best(make, values):
    scores = [simulate("expected", make(x), seed=2)[0] for x in values]
    return values[int(np.argmin(scores))]


def main():
    kp = best(mahony, [0.02, 0.05, 0.1, 0.2, 0.4, 0.8])
    pi = best(lambda g: mahony(*g), [(p, i) for p in (0.1, 0.2, 0.4) for i in (0.003, 0.01, 0.03, 0.1)])
    st = best(ekf_gravity, [0.001, 0.003, 0.01, 0.03, 0.1, 0.3, 1.0])
    qv = best(ekf_drag, [0.001, 0.003, 0.01, 0.02, 0.05, 0.1, 0.2, 0.4, 0.8])
    qa = best(ekf_flow, [0.003, 0.01, 0.03, 0.1])
    estimators = {
        "Mahony as flown": lambda: mahony(0.1),
        f"Mahony kp {kp:g}": lambda: mahony(kp),
        f"Mahony PI {pi[0]:g}/{pi[1]:g}": lambda: mahony(*pi),
        "EKF gravity": lambda: ekf_gravity(st),
        "EKF with drag": lambda: ekf_drag(qv),
        "EKF drag + flow": lambda: ekf_flow(qa),
    }
    print(f"tuned on 'expected': Mahony kp {kp:g}, PI {pi[0]:g}/{pi[1]:g}, gravity EKF sigma {st:g}, drag EKF q_vel {qv:g}, flow EKF q_ba {qa:g}")
    for title, col in (("tilt estimation error, deg rms", 0), ("ground speed with the same pilot, m/s rms", 1)):
        print(f"\n{title}\n{'case':18}" + "".join(f"{n:>20}" for n in estimators))
        for case in CASES:
            print(f"{case:18}" + "".join(f"{simulate(case, make())[col]:20.2f}" for make in estimators.values()))


if __name__ == "__main__":
    main()
