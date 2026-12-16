"""Small drawing helpers shared by the block diagram generators.

White page, dark ink: boxes with a red edge are software blocks, black arrows are signals, brown is a
signal name and unit, blue is a feed-forward path, grey dashed is disabled.
"""
import re
from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parent.parent
RED, CYAN, YEL, WHITE, GREY = "#d6362b", "#0b6fb3", "#946200", "#111111", "#808080"   # WHITE is the ink colour
_MARKER = {WHITE: "w", CYAN: "c", GREY: "g", YEL: "y", RED: "r"}


def read(rel):
    return (ROOT / rel).read_text()


def define(name, text):
    """Value of `#define NAME value` (the first number after the name)."""
    m = re.search(r"#define\s+%s\s+\(?\s*(-?[\d.]+)[fFuU]?\b" % name, text)
    if not m:
        raise SystemExit("not found in source: " + name)
    return float(m.group(1))


def g(v):
    return "%g" % v


def kv(name, value, unit=""):
    """A label as the source has it: `NAME = value unit`."""
    return "%s = %s%s" % (name, g(value), unit)


class Diagram:
    def __init__(self, width, height, title, subtitle):
        self.w, self.h = width, height
        self.out = []
        self.add('<svg xml:space="preserve" xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
                 'viewBox="0 0 %d %d" font-family="DejaVu Sans, Arial, sans-serif"><defs>' % (width, height, width, height))
        for col, mid in _MARKER.items():
            self.add('<marker id="%s" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="13" markerHeight="13" '
                     'markerUnits="userSpaceOnUse" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="%s"/></marker>'
                     % (mid, col))
        self.add('</defs><rect width="100%" height="100%" fill="#fff"/>')
        self.text(40, 45, title, 28, anchor="start", weight="bold")
        self.text(40, 75, subtitle, 18, GREY, anchor="start")

    def add(self, s):
        self.out.append(s)

    def text(self, x, y, s, size=18, fill=WHITE, anchor="middle", weight="normal"):
        self.add('<text x="%g" y="%g" font-size="%d" fill="%s" text-anchor="%s" font-weight="%s">%s</text>'
                 % (x, y, size, fill, anchor, weight, escape(s)))

    def box(self, x, y, w, h, title, lines=(), stroke=RED, dash=False, width=2.5, line_colors=None):
        self.add('<rect x="%g" y="%g" width="%g" height="%g" rx="6" fill="#fff" stroke="%s" stroke-width="%g"%s/>'
                 % (x, y, w, h, stroke, width, ' stroke-dasharray="9 6"' if dash else ""))
        n = len(lines)
        top = y + h / 2 - (22 + 24 * n + 4) / 2          # title and lines centred in the box
        self.text(x + w / 2, top + 18, title, 22, "#000", weight="bold")
        for i, line in enumerate(lines):
            col = (line_colors or {}).get(i, GREY if dash else WHITE)
            col = "#666" if col == GREY else "#000"
            self.text(x + w / 2, top + 44 + i * 24, line, 18, col)

    def node(self, cx, cy):
        self.add('<circle cx="%g" cy="%g" r="20" fill="#fff" stroke="%s" stroke-width="2.2"/>' % (cx, cy, WHITE))
        self.text(cx, cy + 7, "Σ", 22)

    def dot(self, x, y, color=WHITE):
        self.add('<circle cx="%g" cy="%g" r="5" fill="%s"/>' % (x, y, color))

    def line(self, pts, color=WHITE, dash=False, width=2.2, arrow=True):
        self.add('<polyline points="%s" fill="none" stroke="%s" stroke-width="%g"%s%s/>'
                 % (" ".join("%g,%g" % p for p in pts), color, width,
                    ' stroke-dasharray="9 6"' if dash else "",
                    ' marker-end="url(#%s)"' % _MARKER[color] if arrow else ""))

    def save(self, rel):
        self.add("</svg>")
        dest = ROOT / rel
        dest.write_text("\n".join(self.out))
        return dest
