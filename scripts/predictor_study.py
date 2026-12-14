#!/usr/bin/env python3
"""Would a delay predictor or LQR beat the angle and rate cascade? Roll and pitch, offline.

    scripts/predictor_study.py            # both parts, a few minutes
    scripts/predictor_study.py table      # gain sets compared on the model of tune_attitude.py
    scripts/predictor_study.py flight42   # aggressive pitch flight: delay fit and replay

The predictor integrates the commands already sent, to estimate angle and rate HORIZON ms
ahead. The P terms use the estimate, the integrators the measured values.

The gains below came from a local (Nelder-Mead) search on the flights they are scored on, so
treat differences of about 0.1 deg as noise. Linear, no motor saturation, notch filters fixed
at hover. The split of the delay into motor lag and dead time is assumed. Nothing here has
been flown. Needs numpy and scipy.
"""
import pathlib
import sys

import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.signal import butter, lfilter, sosfiltfilt

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))
import tune_attitude as ta

ROOT, H = ta.ROOT, 0.001
KU = ta.K * 1000                      # rad/s2 per unit of motor command (1.0 = 1000 us)
TAU, DEAD = 0.030, 0.018              # assumed split of the 48 ms
HORIZON = 30                          # ms the predictor looks ahead
LP = butter(2, 50, fs=1000)

# cascade: (angle P, rate P, rate I, rate D, stick feedforward, horizon)
TODAY = (3, .040, .04, .0005, .45, 0)
RETUNED = (2.53, .0393, .0776, .0005, .4, 0)
PRED = (3.23, .0508, .0989, .00043, .3, HORIZON)
# LQR: (weight on rate, weight on the angle integral, weight on the command)
LQR_Q = (2e-5, 2.596, 16.47)
# with a disturbance observer: LQR weights, observer bandwidth (Hz), share cancelled
LQG_Q = (1e-9, 1.00166, 41.76)
LQG_OBS = (0.707, 0.779)


# ---------------- z-domain model, x = z^-1 ----------------
def poly(b, x):
    return sum(c * x ** i for i, c in enumerate(b))


class Grid:
    def __init__(self, x):
        self.x = x
        self.hn = 1
        for s in ta.NOTCH:
            self.hn = self.hn * poly(s[:3], x) / poly(s[3:], x)
        self.hl = poly(LP[0], x) / poly(LP[1], x)
        self.gi = H / (1 - x)
        ad, af = H / (H + 1 / (2 * np.pi * 50)), H / (H + 1 / (2 * np.pi * 10))
        self.hd = ad / (1 - (1 - ad) * x)
        self.ff = af / (1 - (1 - af) * x) * (1 - x) / H
        self.p = self.gi * x
        self.ta = self.p * self.hn

    def plant(self, k=1.0, tau=TAU, dead=DEAD):
        al = np.exp(-H / tau)
        return self.p * KU * k * self.x ** int(round(dead / H)) * (1 - al) * self.x / (1 - al * self.x)

    def predictor(self, n):
        """Motor state n steps ahead, and what it adds to the rate and angle, per unit command."""
        x = self.x
        al = np.exp(-H / TAU)
        g = (1 - al) * x / (1 - al * x)
        s0 = sum((x ** m for m in range(1, n + 1)), 0 * x)
        s1 = sum(((m - 1) * x ** m for m in range(1, n + 1)), 0 * x)
        return g, KU * H * s0 * g, KU * H * H * s1 * g


# A controller is (Ctheta, Comega, Cref, Delta): u = Cref*ref - Ctheta*angle - Comega*rate.
def cascade(g, p):
    ap, kp, ki, kd, ffg, n = p
    _, pw, pth = g.predictor(n)
    d = 1 + kp * ap * pth + kp * pw
    cth = kp * ap / d + ki * g.gi * ap
    cw = (kp * ap * n * H + kp + kd * g.hd * (1 - g.x) / H) / d + ki * g.gi
    return cth, cw, (kp / d + ki * g.gi) * (ap + ffg * g.ff), d


def lqr_gains(q):
    qw, qi, r = q
    al = np.exp(-H / TAU)
    a = np.array([[1, H, 0, 0], [0, 1, KU * H, 0], [0, 0, al, 0], [H, 0, 0, 1.0]])
    b = np.array([[0], [0], [1 - al], [0.0]])
    p = solve_discrete_are(a, b, np.diag([1, qw, 0, qi]) * H, np.array([[r * H]]))
    return np.linalg.solve(np.array([[r * H]]) + b.T @ p @ b, b.T @ p @ a)[0]


def lqr(g, q, ffg, obs=None, n=HORIZON):
    kth, kw, ka, ki = lqr_gains(q)
    gm, pw, pth = g.predictor(n)
    d = 1 + kth * pth + kw * pw + ka * gm
    extra = 0
    if obs:
        fd, share = obs
        af = H / (H + 1 / (2 * np.pi * fd))
        f = af / (1 - (1 - af) * g.x)
        t = n * H
        extra = (kth * t * t / 2 + kw * t + share / KU) * f
        d = d - extra * KU * g.x ** n * gm
    cth = (kth + (ki * g.gi if obs else 0)) / d
    if not obs:
        cth = cth + ki * g.gi          # without observer the integrator stays out of the prediction
    cw = (kw + kth * n * H + extra * (1 - g.x) / H) / d
    return cth, cw, cth + ffg * kw * g.ff / d, d


SETS = {
    "today": lambda g: cascade(g, TODAY),
    "cascade retuned": lambda g: cascade(g, RETUNED),
    "LQR + predictor": lambda g: lqr(g, LQR_Q, 0.6),
    "LQR + predictor + observer": lambda g: lqr(g, LQG_Q, 0.4, LQG_OBS),
    "predictor, today's gains": lambda g: cascade(g, TODAY[:4] + (.3, HORIZON)),
    "predictor, retuned": lambda g: cascade(g, PRED),
}

# (gain factor, lag, dead time): K and the 48 ms off by 30%, three splits
MODELS = [(k, .048 * s * f, .048 * s * (1 - f))
          for k in (0.7, 1.0, 1.3) for s in (0.7, 1.0, 1.3) for f in (1e-3, 0.625, 0.85)]
NFFT = 1 << 17


def lagdel(u, tau, dead):
    """Command `u` as the motors deliver it."""
    n = int(round(dead / H))
    late = np.r_[np.full(n, u[0]), u[:len(u) - n]]
    al = np.exp(-H / tau)
    return lfilter([0, 1 - al], [1, -al], late - late[0]) + late[0]


def disturbances(names):
    out = []
    for name in names:
        c = ta.load(ROOT / "logs" / name)
        for axis in ta.AXES:
            d = ta.prepare(c, axis)
            u = sosfiltfilt(ta.LP8, d["u"]) / 1000
            dist = np.gradient(d["w"], H) - KU * lagdel(u, TAU, DEAD)
            out.append((np.fft.rfft(dist - dist.mean(), NFFT), len(dist), ta.still(d["asp"][1500:-200])))
    return out


def table():
    dense = np.logspace(np.log10(0.1 * H), np.log10(np.pi * 0.999), 1500)
    marg = Grid(np.exp(-1j * dense))
    fg = Grid((1 - 1e-9) * np.exp(-2j * np.pi * np.arange(NFFT // 2 + 1) / NFFT))
    ng = Grid((1 - 1e-9) * np.exp(-2j * np.pi * np.arange(2049) / 4096))
    dist = disturbances(["flight_23_ident_250hz.csv", "flight_24_ident_250hz.csv", "flight_30.csv",
                         "flight_42.csv", "flight_43.csv"])
    # motor ripple from the 1 kHz gyro samples of flight 43
    lines = [l for l in (ROOT / "logs/imu/flight_43.csv").read_text().splitlines() if not l.startswith("#")]
    col = dict(zip(lines[0].split(","), np.genfromtxt(lines[1:], delimiter=",").T))
    fl = ta.load(ROOT / "logs/flight_43.csv")
    air = (col["ms"] >= fl["ms"][0]) & (col["ms"] <= fl["ms"][-1])
    spec = []
    for ax in "xy":
        x = np.radians((col["g1" + ax][air] + col["g2" + ax][air]) / 2)
        x = x[np.isfinite(x)]
        seg = x[:len(x) // 4096 * 4096].reshape(-1, 4096) * np.hanning(4096)
        spec.append(np.mean(np.abs(np.fft.rfft(seg, axis=1)) ** 2, axis=0) / np.sum(np.hanning(4096) ** 2))
    band = np.arange(2049) * 1000 / 4096 > 20

    def error(make, model):
        cth, cw, _, _ = make(fg)
        n = cth * fg.ta + cw * fg.hn * fg.hl
        te = fg.ta * fg.p / (1 + fg.plant(*model) * n)
        e = [np.fft.irfft(d * te, NFFT)[:ln][1500:-200][q] for d, ln, q in dist]
        return np.degrees(np.concatenate(e).std())

    def step(make):
        cth, cw, cr, _ = make(fg)
        m = fg.plant()
        tr = fg.ta * m * cr / (1 + m * (cth * fg.ta + cw * fg.hn * fg.hl))
        t = np.arange(30000) * H
        r = np.radians(14.5) * np.clip((t - 0.5) / 0.1, 0, 1)
        y = np.degrees(np.fft.irfft(np.fft.rfft(r, NFFT) * tr, NFFT)[:6000])
        return np.argmax(y > 0.9 * 14.5) * H - 0.5, max(0, y.max() - 14.5)

    print("error: angle minus setpoint, sticks still, deg rms. worst: over K and delay +-30%")
    for name, make in SETS.items():
        cth, cw, _, _ = make(marg)
        loop = marg.plant() * (cth * marg.ta + cw * marg.hn * marg.hl)
        pm = min(abs(np.degrees(np.angle(-loop[i]))) for i in np.flatnonzero(np.diff(np.sign(np.abs(loop) - 1))))
        cth, cw, _, _ = make(ng)
        n = cth * ng.ta + cw * ng.hn * ng.hl
        gain = np.abs(n / (1 + ng.plant() * n)) ** 2 * 1e6
        ripple = np.mean([np.sqrt(np.sum((gain * s)[band]) * 2 / 4096) for s in spec])
        t90, over = step(make)
        print(f"  {name:28s} error {error(make, (1.0, TAU, DEAD)):.2f} (worst {max(error(make, m) for m in MODELS):.2f})"
              f"  ripple {ripple:.1f} us  phase margin {pm:2.0f} deg  14.5 deg step: 90% in {t90:.2f} s, over {over:.2f} deg")


# ---------------- flight 42: aggressive pitch ----------------
def stick_part(sp, y):
    """What of `y` follows from the setpoint (least-squares FIR, -0.2..1.2 s)."""
    x = np.stack([np.roll(sp, lag) for lag in range(-200, 1201, 12)], 1)
    return x @ np.linalg.lstsq(x[1500:-1500:4], y[1500:-1500:4], rcond=1e-6)[0]


def fit(c):
    bp = butter(2, [0.4, 6], "bandpass", fs=1000, output="sos")
    for axis, (u_col, w_col, sp_col) in ta.AXES.items():
        t = np.arange(len(c[w_col])) / ta.FS
        up = lambda x: sosfiltfilt(bp, np.interp(np.arange(0, t[-1], H), t, x))
        sp = up(c[sp_col])
        u, w = stick_part(sp, up(c[u_col])), stick_part(sp, up(np.radians(c[w_col])))[1500:-1500]
        res = {}
        for tau in np.arange(1e-4, 0.0701, 0.005):
            for dead in np.arange(0, 0.0601, 0.004):
                m = sosfiltfilt(bp, np.cumsum(lagdel(u, tau, dead)) * H)[1500:-1500]
                k = (m @ w) / (m @ m)
                res[tau, dead] = (1 - ((w - k * m) ** 2).sum() / (w @ w), k)
        best = max(res, key=lambda p: res[p][0])
        sums = [1000 * sum(p) for p in res if res[p][0] > res[best][0] - 0.01]
        print(f"  {axis:5s} K {res[best][1]:.3f}, lag + dead time {1000 * sum(best):.0f} ms"
              f" ({min(sums):.0f}-{max(sums):.0f} fit within 1%), explains {100 * res[best][0]:.0f}% of the stick response")


def simulate(d, plant, dist, gains):
    """The cascade in the time domain, with the clamps of src/controller.c."""
    ap, kp, ki, kd, ffg, n = gains
    k, tau, dead = plant
    nd, al, al_p = int(round(dead / H)), np.exp(-H / tau), np.exp(-H / TAU)
    sos = np.vstack([ta.NOTCH, np.r_[LP[0], LP[1]]]).tolist()
    z = [[0.0, 0.0] for _ in sos]
    aff, ad = H / (H + 1 / (2 * np.pi * 10)), H / (H + 1 / (2 * np.pi * 50))
    w = prev = float(d["w"][0])
    ang, motor = float(d["ang"][0]), float(d["u"][0])
    integ, dlp, ff, ahead = max(-.05, min(.05, motor)), 0.0, 0.0, 0.0
    ubuf, hist = [motor] * (nd + 1), [0.0] * n
    asp_l, dist_l = d["asp"].tolist(), dist.tolist()
    last = asp_l[0]
    out = np.empty((3, len(asp_l)))
    for i, asp in enumerate(asp_l):
        x = w
        for j, (b0, b1, b2, _, a1, a2) in enumerate(sos):
            y = b0 * x + z[j][0]
            z[j][0] = b1 * x - a1 * y + z[j][1]
            z[j][1] = b2 * x - a2 * y
            x = y
            if j == len(ta.NOTCH) - 1:
                notched = x
        ff += aff * ((asp - last) / H - ff)
        last = asp
        sp = max(-2.618, min(2.618, ap * (asp - ang) + ffg * ff))
        integ = max(-.05, min(.05, integ + ki * (sp - x) * H))
        dlp += ad * ((x - prev) / H - dlp)
        prev = x
        rate_p, ang_p = x, ang
        if n:                          # hist[m - 1]: predicted motor state m steps ago
            rate_p = x + KU * H * sum(hist)
            ang_p = ang + n * H * x + KU * H * H * sum(m * v for m, v in enumerate(hist))
        u = kp * (max(-2.618, min(2.618, ap * (asp - ang_p) + ffg * ff)) - rate_p) + integ - kd * dlp
        if n:
            hist.insert(0, ahead)
            hist.pop()
            ahead = al_p * ahead + (1 - al_p) * (u - integ)
        ubuf[i % (nd + 1)] = u
        out[:, i] = ang, u, integ
        ang += notched * H
        w += H * (k * 1000 * motor + dist_l[i])
        motor = al * motor + (1 - al) * ubuf[(i - nd) % (nd + 1)]
    return out


def flight42():
    c = ta.load(ROOT / "logs/flight_42.csv")
    print("flight 42, delay fitted to the stick response:")
    fit(c)
    sets = {"flown (rate P .035, ff .6)": (3, .035, .04, .00025, .6, 0), "today": TODAY,
            "today, rate I 0.1": (3, .040, .10, .0005, .45, 0), "cascade retuned": RETUNED,
            "predictor, ff 0.3": PRED, "predictor, ff 0.45": PRED[:4] + (.45, HORIZON),
            "predictor, ff 0.6": PRED[:4] + (.6, HORIZON)}
    for axis, plant in (("pitch", (.297, .030, .036)), ("roll", (.267, .005, .048))):
        d = ta.prepare(c, axis)
        d["u"] = sosfiltfilt(ta.LP8, d["u"]) / 1000
        dist = np.gradient(d["w"], H) - plant[0] * 1000 * lagdel(d["u"], *plant[1:])
        cut = slice(1500, -200)
        flown = np.degrees((d["ang"] - d["asp"])[cut])
        print(f"{axis}, plant (K, lag, dead) {plant}; error as flown {flown.std():.2f} deg rms")
        for name, gains in sets.items():
            ang, u, integ = simulate(d, plant, dist, gains)
            e = np.degrees((ang - d["asp"])[cut])
            copy = f"  copy vs flown: corr {np.corrcoef(e, flown)[0, 1]:.2f}" if name.startswith("flown") else ""
            print(f"  {name:28s} error {e.std():.2f} max {np.abs(e).max():4.1f} deg"
                  f"  integrator max {1000 * np.abs(integ[cut]).max():2.0f} us{copy}")


if __name__ == "__main__":
    what = sys.argv[1:] or ["table", "flight42"]
    if "table" in what:
        table()
    if "flight42" in what:
        flight42()
