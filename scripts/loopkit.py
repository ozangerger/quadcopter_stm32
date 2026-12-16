"""Shared code of the loop page generators (loop_roll_pitch.py, loop_yaw.py).

    margins    crossovers, phase margin, gain margins and Ms of an open loop
    bode       the annotated Bode plot of an open loop
    BookDiagram  block diagrams in the style of the textbook
    render     fills the `<!-- gen:NAME -->` blocks of a page
"""
import re
import sys
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from svgdiagram import ROOT, read

SPREAD = 0.30                      # gain and delay off by this much, each way
FS = 1000                          # controller rate, Hz
W = np.logspace(-1, np.log10(1500), 4000)      # rad/s


# ---- the source ------------------------------------------------------------------------------
def define(name, text):
    m = re.search(r"#define\s+%s\s+\(?\s*(-?[\d.]+)f?\b" % name, text)
    if not m:
        raise SystemExit("not found in source: " + name)
    return float(m.group(1))


def gain_block(name, ctrl):
    body = re.search(r"%s\s*=\s*\{(.*?)\n\};" % name, ctrl, re.S).group(1)

    def triple(field):
        t = re.search(r"\.%s\s*=\s*\{([^}]*)\}" % field, body).group(1)
        return [float(v.strip().rstrip("f")) for v in t.split(",")]

    return triple("kp"), triple("ki"), triple("kd"), float(re.search(r"\.angle_p\s*=\s*([\d.]+)f", body).group(1))




# ---- frequency domain ---------------------------------------------------------------------------
def margins(L, low_slope):
    """Crossovers, phase margin, gain margins and Ms of one open-loop response.

    `low_slope` is the number of integrators at low frequency, which fixes the phase there
    (-90 degrees each). The loop is conditionally stable: it has a gain margin downward as well.
    """
    mag = np.abs(L)
    ph = np.unwrap(np.angle(L))
    ph -= 2 * np.pi * np.round((ph[0] + low_slope * np.pi / 2) / (2 * np.pi))
    cross = np.flatnonzero(np.diff(np.sign(mag - 1)))
    pm = [(np.degrees(ph[i]) + 180, W[i] / (2 * np.pi)) for i in cross]
    half = np.flatnonzero(np.diff(np.sign(ph + np.pi)))      # -180 degrees only, not -540, -900 ... from the delay
    up = [-20 * np.log10(mag[i]) for i in half if mag[i] < 1]
    down = [20 * np.log10(mag[i]) for i in half if mag[i] > 1]
    return dict(cross=pm, up=min(up) if up else np.inf, down=min(down) if down else np.inf,
                ms=float(np.max(1 / np.abs(1 + L))), ph=ph, cross_at=cross,
                up_at=[i for i in half if mag[i] < 1], down_at=[i for i in half if mag[i] > 1])


def save_svg(fig, path):
    """Same bytes for the same figure: no date, fixed ids, so a rerun does not change the file."""
    import matplotlib
    matplotlib.rcParams["svg.hashsalt"] = "loopkit"
    fig.savefig(path, metadata={"Date": None})


def bode(path, title, Lfun, low_slope, ylim_mag, ylim_ph, yticks, td0):
    """Bode plot of an open loop with its margins marked.

    Phase margin: double arrow between the phase and -180 degrees at each gain crossover. Gain margin:
    double arrow between the magnitude and 0 dB at each -180 degree crossing, up (gain may rise) or
    down (gain may fall). The dashed curves have gain and delay each off by SPREAD. The numbers are the
    ones of the margin table: both come from `margins`.
    """
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    f = W / (2 * np.pi)
    fig, (a, b) = plt.subplots(2, 1, figsize=(8, 6.6), sharex=True)
    for k, td, style, lab in ((1, td0, "k-", "nominal"), (1 - SPREAD, td0 * (1 + SPREAD), "C3--", "gain −30 %, delay +30 %"),
                              (1 + SPREAD, td0 * (1 + SPREAD), "C0--", "gain +30 %, delay +30 %")):
        L = Lfun(k, td)
        m = margins(L, low_slope)
        a.semilogx(f, 20 * np.log10(np.abs(L)), style, lw=1.6 if k == 1 else 1.1, label=lab)
        b.semilogx(f, np.degrees(m["ph"]), style, lw=1.6 if k == 1 else 1.1)
        if k == 1:
            nom, mag_db = m, 20 * np.log10(np.abs(L))
    arrow = dict(arrowstyle="<->", color="C3", lw=1.6, shrinkA=0, shrinkB=0)
    BOX = dict(fc="white", ec="none", alpha=.85, pad=1.5)
    for i in nom["cross_at"]:                                  # phase margin, at each gain crossover
        fc, ph = f[i], np.degrees(nom["ph"][i])
        for ax in (a, b):
            ax.axvline(fc, color="grey", ls=":", lw=.9)
        a.plot([fc], [0], "ko", ms=4)
        b.annotate("", xy=(fc, ph), xytext=(fc, -180), arrowprops=arrow)
        b.text(fc * 1.12, (ph - 180) / 2, "PM = %.0f° at %.2f Hz" % (ph + 180, fc), color="C3", va="center", fontsize=9, bbox=BOX)
    for idx, kind in ((nom["up_at"], "up"), (nom["down_at"], "down")):
        for i in idx:                                           # gain margin, at each -180 degree crossing
            fx, db = f[i], mag_db[i]
            for ax in (a, b):
                ax.axvline(fx, color="grey", ls=":", lw=.9)
            b.plot([fx], [-180], "ko", ms=4)
            a.annotate("", xy=(fx, db), xytext=(fx, 0), arrowprops=arrow)
            a.text(fx * 1.12, db / 2, "GM %s %.1f dB at %.2f Hz" % ("↑" if kind == "up" else "↓", abs(db), fx),
                   color="C3", va="center", fontsize=9, bbox=BOX)
    a.axhline(0, color="grey", lw=.8)
    b.axhline(-180, color="grey", lw=.8)
    a.set_xlim(0.02, 100)
    a.set_ylim(*ylim_mag)
    b.set_ylim(*ylim_ph)
    b.set_yticks(yticks)
    a.set_ylabel("|L(jω)| [dB]")
    b.set_ylabel("phase [°]")
    b.set_xlabel("frequency [Hz]")
    a.set_title(title)
    a.legend(loc="upper right")
    for ax in (a, b):
        ax.grid(True, which="both", alpha=.3)
    fig.tight_layout()
    save_svg(fig, path)
    plt.close(fig)



# ---- the diagram --------------------------------------------------------------------------------
class BookDiagram:
    """Block diagram in the style of Ogata's figures: plain black rectangles with the symbolic transfer
    function inside, summing junctions drawn as a circle with a cross and the signs inside it, signal
    names in italics. Text takes `_{sub}` subscripts and ("frac", numerator, denominator) items, so
    `K_{p}` is a K with a small lowered p. Only the `_{...}` form counts, so `angle_sp` stays as it is.
    """
    FONT = "DejaVu Serif, Times New Roman, serif"
    SUB = re.compile(r"_\{([^}]*)\}")
    SR = 26                      # radius of a summing junction

    def __init__(self, width, height):
        from matplotlib.font_manager import FontProperties
        from matplotlib.textpath import TextToPath
        self.w, self.h, self.out = width, height, []
        self._measure, self._props = TextToPath().get_text_width_height_descent, {}
        self._fp = lambda size, style: self._props.setdefault(
            (size, style), FontProperties(family="DejaVu Serif", style=style, size=size))
        self.add('<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" viewBox="0 0 %d %d" '
                 'font-family="%s"><defs><marker id="a" viewBox="0 0 10 10" refX="9.5" refY="5" markerWidth="12" '
                 'markerHeight="12" markerUnits="userSpaceOnUse" orient="auto"><path d="M0,0 L10,5 L0,10 z" '
                 'fill="#000"/></marker></defs><rect width="100%%" height="100%%" fill="#fff"/>'
                 % (width, height, width, height, self.FONT))

    def add(self, s):
        self.out.append(s)

    # -- text
    def width(self, s, size, style="italic"):
        w = 0.0
        for k, part in enumerate(self.SUB.split(s)):          # even: plain, odd: subscript
            if part:
                w += self._measure(part, self._fp(size if k % 2 == 0 else round(size * 0.72), style), False)[0]
        return w

    def text(self, x, y, s, size=20, anchor="start", style="italic", fill="#000", weight="normal", family=None):
        """Text with baseline at y. `anchor` is start, middle or end."""
        w = self.width(s, size, style)
        x0 = x - w / 2 if anchor == "middle" else x - w if anchor == "end" else x
        drop, parts = round(size * 0.25, 1), []
        for k, part in enumerate(self.SUB.split(s)):
            if k % 2:
                parts.append('<tspan dy="%g" font-size="%d">%s</tspan>' % (drop, round(size * 0.72), escape(part)))
            else:
                parts.append('<tspan%s>%s</tspan>' % (' dy="%g"' % -drop if k else "", escape(part)))
        self.add('<text x="%g" y="%g" font-size="%d" font-style="%s" font-weight="%s" fill="%s"%s>%s</text>'
                 % (x0, y, size, style, weight, fill, ' font-family="%s"' % family if family else "", "".join(parts)))
        return w

    def expr(self, cx, cy, items, size=22):
        """Items laid out left to right, centred on (cx, cy): strings and ("frac", num, den)."""
        ws = [max(self.width(i[1], size), self.width(i[2], size)) + 10 if isinstance(i, tuple)
              else self.width(i, size) for i in items]
        x = cx - sum(ws) / 2
        for item, w in zip(items, ws):
            if isinstance(item, tuple):
                self.line([(x + 2, cy), (x + w - 2, cy)], width=1.6, arrow=False)
                self.text(x + w / 2, cy - 9, item[1], size, "middle")
                self.text(x + w / 2, cy + size * 1.0, item[2], size, "middle")
            else:
                self.text(x, cy + size * 0.33, item, size)
            x += w

    # -- shapes
    def block(self, cx, cy, w, h, items, size=22):
        self.add('<rect x="%g" y="%g" width="%g" height="%g" fill="#fff" stroke="#000" stroke-width="2"/>'
                 % (cx - w / 2, cy - h / 2, w, h))
        self.expr(cx, cy, items, size)

    def line(self, pts, width=2.2, arrow=True, dash=None):
        self.add('<polyline points="%s" fill="none" stroke="#000" stroke-width="%g"%s%s/>'
                 % (" ".join("%g,%g" % p for p in pts), width, ' stroke-dasharray="%s"' % dash if dash else "",
                    ' marker-end="url(#a)"' if arrow else ""))

    def dot(self, x, y):
        self.add('<circle cx="%g" cy="%g" r="4.5" fill="#000"/>' % (x, y))

    def sum(self, cx, cy, **signs):
        """Circle with a cross. signs: left, top, bottom, right, each "+" or "−", drawn inside the circle."""
        r = self.SR
        d = r * 0.707
        self.add('<circle cx="%g" cy="%g" r="%d" fill="#fff" stroke="#000" stroke-width="2"/>' % (cx, cy, r))
        self.add('<path d="M%g,%g L%g,%g M%g,%g L%g,%g" stroke="#000" stroke-width="1.6"/>'
                 % (cx - d, cy - d, cx + d, cy + d, cx - d, cy + d, cx + d, cy - d))
        at = dict(left=(cx - 14, cy + 5.5), right=(cx + 14, cy + 5.5), top=(cx, cy - 7), bottom=(cx, cy + 18.5))
        for where, sign in signs.items():
            x, y = at[where]
            self.add('<rect x="%g" y="%g" width="12" height="12" fill="#fff"/>' % (x - 6, y - 11))
            self.text(x, y, sign, 17, "middle", "normal", weight="bold")

    def save(self, rel):
        self.add("</svg>")
        dest = ROOT / rel
        dest.write_text("\n".join(self.out))
        return dest



# ---- the page -----------------------------------------------------------------------------------
def fmt_db(v):
    return "no limit" if np.isinf(v) else "%.1f dB" % v


GEN = re.compile(r"(<!-- gen:(\w+) -->)\n(.*?)\n?(<!-- /gen -->)", re.S)
def render(text, blocks):
    missing = [n for n in blocks if "<!-- gen:%s -->" % n not in text]
    if missing:
        raise SystemExit("page has no block for: " + ", ".join(missing))
    return GEN.sub(lambda m: m.group(1) + "\n" + blocks[m.group(2)] + "\n" + m.group(4) if m.group(2) in blocks else m.group(0), text)
