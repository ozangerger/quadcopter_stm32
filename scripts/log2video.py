#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "pillow", "imageio-ffmpeg", "rerun-sdk==0.46.1"]
# ///
"""Turn a flight log into a 16:9 video: your footage, the drone's attitude in 3D, roll and pitch control command
against actual, the sticks and the modes.

    uv run scripts/log2video.py logs/flight_41.csv                          # no footage
    uv run scripts/log2video.py logs/flight_55.csv --video clip.mp4 --motors-at 7.3
    uv run scripts/log2video.py logs/flight_55.csv --video clip.mp4 --motors-at 7.3 --from 10 --to 50
    uv run scripts/log2video.py logs/flight_55.csv --video a.mp4 --motors-at 70.2 --video2 b.mov --motors-at2 68.5
    ... --crop 0.11,0,0.83,0.72 --name flight_55_takeoff        # zoom into the footage, name the file

--motors-at is the time in the footage, in seconds, at which the motors start; it lines the two up.
Without footage, its place shows the flight path as estimated from the tilt (see path_estimate): the
logs hold no position, so that path is a construction and is labelled as one.

--video2 adds a second angle as a small picture in the corner. The first footage's sound is kept. Writes logs/plot/<log name>.mp4. Everything drawn comes from the log: the
arrows on the drone are motor commands, not measured thrust, and the height is the barometer cleaned
up as in log2rerun.py.
"""
import argparse
import math
import pathlib
import subprocess

import imageio_ffmpeg
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from log2rerun import MOTORS, PROP_R, ROOT, quaternions, read_log, replay_height

W, H, SS, FPS = 1920, 1080, 2, 30          # video size, supersampling, frames per second
TITLE = "STM32H743 quadcopter flight software stack"
FOOTAGE = (24, 124, 948, 644)              # 924 x 520, 16:9
INSET = (632, 458, 936, 629)               # the second angle, 304 x 171, inside the footage box
DRAG, DRIFT_WINDOW_S = 0.2, 20.0           # path estimate: air drag (1/s, see path_estimate) and drift removal
BG, PANEL, LINE = "#0f1115", "#1a1d23", "#31353d"
INK, MUTED = "#f2f2ee", "#9a9b95"
BLUE, ORANGE, AQUA, RED = "#3987e5", "#d95926", "#199e70", "#e04848"
FONTS = pathlib.Path("/usr/share/fonts/truetype/dejavu")
_fonts = {}


def font(size, bold=False):
    if (size, bold) not in _fonts:
        path = FONTS / ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf")
        _fonts[size, bold] = (ImageFont.truetype(path, size * SS) if path.exists()
                              else ImageFont.load_default(size * SS))
    return _fonts[size, bold]


class Canvas:
    """ImageDraw in video pixels, drawn SS times larger and scaled down for smooth edges."""

    def __init__(self, image):
        self.image, self.d = image, ImageDraw.Draw(image)

    @staticmethod
    def s(points):
        return [(x * SS, y * SS) for x, y in points]

    def line(self, points, fill, width=2):
        self.d.line(self.s(points), fill=fill, width=int(width * SS), joint="curve")

    def poly(self, points, fill):
        self.d.polygon(self.s(points), fill=fill)

    def rect(self, x0, y0, x1, y1, fill=None, outline=None, radius=10, width=2):
        self.d.rounded_rectangle([x0 * SS, y0 * SS, x1 * SS, y1 * SS], radius * SS, fill=fill,
                                 outline=outline, width=width * SS)

    def circle(self, x, y, r, fill=None, outline=None, width=2):
        self.d.ellipse([(x - r) * SS, (y - r) * SS, (x + r) * SS, (y + r) * SS], fill=fill,
                       outline=outline, width=width * SS)

    def text(self, x, y, s, size=22, fill=INK, anchor="la", bold=False):
        self.d.text((x * SS, y * SS), s, font=font(size, bold), fill=fill, anchor=anchor)


# --- 3D view -----------------------------------------------------------------------------------
# Viewer axes as in log2rerun.py: x forward, y left, z up. The camera sits behind and above.

CAM = np.array([-1.05, 0.0, 0.55])
AHEAD = -CAM / np.linalg.norm(CAM)
RIGHT = np.array([0.0, -1.0, 0.0])
UP = np.cross(RIGHT, AHEAD)


def project(points, box):
    rel = np.atleast_2d(points) - CAM
    depth = rel @ AHEAD
    scale = 1.75 * (box[3] - box[1])
    cx, cy = (box[0] + box[2]) / 2, (box[1] + box[3]) / 2
    return np.column_stack([cx + scale * (rel @ RIGHT) / depth, cy - scale * (rel @ UP) / depth])


def rotate(q, v):
    u = q[:3]
    return v + 2 * np.cross(u, np.cross(u, v) + q[3] * v)


def drone(c, box, q, motors):
    for g in np.linspace(-0.6, 0.6, 9):                      # level reference under the drone
        c.line(project([[g, -0.6, -0.2], [g, 0.6, -0.2]], box), LINE, 1)
        c.line(project([[-0.6, g, -0.2], [0.6, g, -0.2]], box), LINE, 1)
    angle = np.linspace(0, 2 * math.pi, 49)
    ring = np.column_stack([np.cos(angle), np.sin(angle), np.zeros(49)]) * PROP_R
    order = np.argsort([-(rotate(q, m) - CAM) @ AHEAD for m in MOTORS])      # far motors first
    for i in order:
        colour = RED if i in (0, 3) else BLUE                # front red, rear blue
        c.line(project(rotate(q, np.zeros((1, 3))), box).tolist()
               + project(rotate(q, MOTORS[i][None]), box).tolist(), "#c9cac4", 7)
        c.line(project(rotate(q, MOTORS[i] + ring), box), colour, 6)
        length = max(motors[i] - 1000, 0) * 0.22 / 700
        base, tip = project(rotate(q, np.array([MOTORS[i], MOTORS[i] + [0, 0, length]])), box)
        if length:
            c.line([base, tip], INK, 3)
            c.circle(*tip, 5, fill=INK)
    c.line(project(rotate(q, np.array([[0, 0, 0], [0.13, 0, 0]])), box), RED, 5)


# --- estimated path ----------------------------------------------------------------------------

def path_estimate(log):
    """Where the drone may have gone over the ground, (x forward, y left) in m from the heading at
    arming. NOT a measurement: tilt gives a horizontal acceleration, drag limits the speed (0.2 1/s,
    from the accelerometer, which mostly feels drag: 0.07 to 0.30 over flights 33-54),
    and both the average tilt and slow drift are removed, as they would otherwise add up to tens of
    metres. Back-and-forth movements of a few seconds are what it can show; on flight 42 it gives
    about the +-2 m the pilot saw."""
    t = log["ms"] / 1000
    dt = t[1] - t[0]
    motors = np.max([log[f"m{i}"] for i in range(1, 5)], axis=0)
    air = (log["thr_us"] > 1400) & (motors > 1000)
    if not air.any():
        return np.zeros((len(t), 2))
    forward = 9.81 * np.tan(np.radians(-(log["pitch"] - log["pitch"][air].mean())))
    right = 9.81 * np.tan(np.radians(log["roll"] - log["roll"][air].mean()))
    yaw = np.radians(log["yaw"])                                     # positive: nose right
    accel = np.column_stack([forward * np.cos(yaw) - right * np.sin(yaw),
                             -forward * np.sin(yaw) - right * np.cos(yaw)])
    speed, position = np.zeros(2), np.zeros((len(t), 2))
    for i in range(1, len(t)):
        speed = speed + (accel[i] - DRAG * speed) * dt if air[i] else np.zeros(2)
        position[i] = position[i - 1] + speed * dt
    flown = position[air]
    width = min(len(flown), int(DRIFT_WINDOW_S / dt)) | 1
    kernel = np.ones(width) / width
    for k in range(2):
        padded = np.pad(flown[:, k], width // 2, mode="edge")
        flown[:, k] -= np.convolve(padded, kernel, "valid")[:len(flown)]
    index = np.arange(len(t))
    return np.column_stack([np.interp(index, index[air], flown[:, k]) for k in range(2)])


class Trail:
    """The path in a 3D box seen from behind, to the right and above, with 1 m squares on the ground."""

    def __init__(self, path, height, yaw, modes_on):
        behind = np.median(yaw[height > 0.15]) if (height > 0.15).any() else 0.0
        c, s = math.cos(math.radians(behind)), math.sin(math.radians(behind))
        path = path @ np.array([[c, s], [-s, c]])                     # look along the usual heading
        yaw = yaw - behind
        self.points = np.column_stack([path, height])
        self.yaw, self.assisted = np.radians(yaw), modes_on
        self.half = max(2, math.ceil(np.abs(path).max()))             # ground: +-half metres
        top = max(2.0, height.max())
        self.target = np.array([0.0, 0.0, 0.4 * top])
        self.eye = np.array([-1.9 * self.half, -1.6 * self.half, 1.3 * max(self.half, top) + 0.8])
        ahead = self.target - self.eye
        self.ahead = ahead / np.linalg.norm(ahead)
        right = np.cross(self.ahead, [0.0, 0.0, 1.0])
        self.right = right / np.linalg.norm(right)
        self.up = np.cross(self.right, self.ahead)
        w, h = FOOTAGE[2] - FOOTAGE[0], FOOTAGE[3] - FOOTAGE[1]
        corners = np.array([[x, y, z] for x in (-self.half, self.half) for y in (-self.half, self.half)
                            for z in (0, top)])
        flat = self.flat(corners)
        lo, hi = flat.min(axis=0), flat.max(axis=0)
        self.scale = min((w - 60) / (hi[0] - lo[0]), (h - 90) / (hi[1] - lo[1]))
        self.centre = np.array([w / 2, h / 2 + 24]) - self.scale * (lo + hi) / 2

    def flat(self, points):
        rel = np.atleast_2d(points) - self.eye
        depth = rel @ self.ahead
        return np.column_stack([rel @ self.right / depth, -(rel @ self.up) / depth])

    def on_screen(self, points):
        return (self.centre + self.scale * self.flat(points)).tolist()

    def draw(self, image, i, start):
        box = [v * SS for v in FOOTAGE]
        tile = image.crop(box)
        c = Canvas(tile)
        n = self.half
        for g in range(-n, n + 1):
            c.line(self.on_screen([[g, -n, 0], [g, n, 0]]), LINE, 1)
            c.line(self.on_screen([[-n, g, 0], [n, g, 0]]), LINE, 1)
        c.circle(*self.on_screen([[0, 0, 0]])[0], 5, fill=MUTED)        # take-off point
        past = self.points[start:i + 1:5]
        if len(past) > 1:
            c.line(self.on_screen(past * [1, 1, 0]), "#454a54", 3)     # shadow on the ground
            c.line(self.on_screen(past), "#5d6a80", 2)
        recent = np.arange(max(start, i - 1500), i + 1, 5)             # the last 6 s, bright
        for a, b in zip(recent[:-1], recent[1:]):
            c.line(self.on_screen(self.points[[a, b]]), AQUA if self.assisted[b] else BLUE, 5)
        here, yaw = self.points[i], self.yaw[i]
        c.line(self.on_screen([here, here * [1, 1, 0]]), MUTED, 2)
        arm = 0.09 * n
        for k, angle in enumerate((-45, -135, 135, 45)):              # M1..M4, clockwise from front right
            a = math.radians(angle) - yaw
            end = here + arm * np.array([math.cos(a), math.sin(a), 0])
            c.line(self.on_screen([here, end]), "#c9cac4", 4)
            c.circle(*self.on_screen([end])[0], 8, outline=RED if k in (0, 3) else BLUE, width=3)
        c.text(18, 14, "flight path estimated from tilt, not measured", 22, INK, bold=True)
        c.text(18, 46, "no position sensor · 1 m squares · seen from behind, to the right", 20, MUTED)
        image.paste(tile, box[:2])


# --- instruments -------------------------------------------------------------------------------

def gimbal(c, x, y, size, h, v, title, labels):
    """One stick: h and v in -1..1, v up."""
    c.rect(x, y, x + size, y + size, fill=BG, outline=LINE)
    mid_x, mid_y, travel = x + size / 2, y + size / 2, size / 2 - 22
    c.line([(mid_x, y + 12), (mid_x, y + size - 12)], LINE, 2)
    c.line([(x + 12, mid_y), (x + size - 12, mid_y)], LINE, 2)
    px, py = mid_x + travel * h, mid_y - travel * v
    c.line([(mid_x, mid_y), (px, py)], BLUE, 5)
    c.circle(px, py, 17, fill=BLUE, outline=INK, width=3)
    c.text(mid_x, y - 8, title, 20, anchor="mb")
    c.text(mid_x, y + size + 8, labels, 16, MUTED, anchor="ma")


def chip(c, x, y, w, label, colour, on):
    c.rect(x, y, x + w, y + 46, fill=colour if on else None, outline=colour if on else LINE, radius=23)
    c.text(x + w / 2, y + 23, label, 20, INK if on else MUTED, anchor="mm", bold=on)


def trace(c, box, title, t, now, actual, wanted, limit, span=8.0, note=None):
    """The last `span` seconds of an angle against its setpoint."""
    x0, y0, x1, y1 = box
    c.rect(*box, fill=PANEL)
    c.text(x0 + 20, y0 + 10, title, 24, bold=True)
    if note:
        c.text(x0 + 330, y0 + 14, note, 20, MUTED)
    top, bottom = y0 + 46, y1 - 14
    left, right, mid, half = x0 + 76, x1 - 20, (top + bottom) / 2, (bottom - top) / 2
    for value in (-limit, 0, limit):
        y = mid - value / limit * half
        c.line([(left, y), (right, y)], LINE, 2 if value == 0 else 1)
        c.text(left - 10, y, f"{value:+.0f}°" if value else "0°", 18, MUTED, anchor="rm")
    i0, i1 = np.searchsorted(t, [now - span, now], side="right")
    if i1 - i0 < 2:
        return
    step = slice(i0, i1, 2)
    xs = left + (t[step] - (now - span)) / span * (right - left)
    for values, colour, width in ((wanted, ORANGE, 4), (actual, BLUE, 4)):
        ys = mid - np.clip(values[step] / limit, -1, 1) * half
        if len(xs) > 1:
            c.line(list(zip(xs, ys)), colour, width)
    c.text(x1 - 20, y0 + 10, f"{actual[i1 - 1]:+.1f}°", 24, BLUE, anchor="ra", bold=True)


# --- one frame ---------------------------------------------------------------------------------

def stick(us):
    return max(-1.0, min(1.0, (us - 1500) / 500))


def modes(log, i, number):
    """(label, colour, active). alt_hold is the logged state: 1 holding, 2 handing back, 3 height help
    on, 4 help running out. The predictor switch is only known for flight 44 (docs/control.md)."""
    state = int(log["alt_hold"][i]) if "alt_hold" in log else 0
    out = [("ANGLE", BLUE, True),
           ("ALT HOLD", AQUA, state in (1, 2)),
           ("HEIGHT HELP", AQUA, state in (3, 4))]
    if number == 44:
        out.append(("PREDICTOR", ORANGE, log["rc_ch8"][i] > 1700))
    if log["rc_ok"][i] <= 0:
        out.append(("LINK LOST", RED, True))
    return out


def frame(base, log, t, i, height, q, number, limit, yaw_limit, drone_box, footage, trail, first, inset=None):
    image = base.copy()
    c = Canvas(image)
    found = modes(log, i, number)
    for k, (label, colour, on) in enumerate(reversed(found)):
        chip(c, W - 24 - 210 - k * 222, 40, 210, label, colour, on)

    box = [v * SS for v in drone_box]
    tile = image.crop(box)                                          # clips the floor grid
    wide, tall = drone_box[2] - drone_box[0], drone_box[3] - drone_box[1]
    drone(Canvas(tile), (0, 0, wide, tall), q[i], [log[f"m{m}"][i] for m in range(1, 5)])
    image.paste(tile, box[:2])
    c.text(drone_box[0] + 18, drone_box[1] + 14, "attitude and heading from the onboard log", 22, MUTED)
    c.text(drone_box[2] - 18, drone_box[3] - 14, f"height {height[i]:.1f} m", 30, anchor="rd", bold=True)
    c.text(drone_box[0] + 18, drone_box[3] - 14, f"{t[i]:5.1f} s", 30, MUTED, anchor="ld")
    if trail is not None:
        trail.draw(image, i, first)
    elif footage is not None:
        image.paste(footage.resize(((FOOTAGE[2] - FOOTAGE[0]) * SS, (FOOTAGE[3] - FOOTAGE[1]) * SS)),
                    (FOOTAGE[0] * SS, FOOTAGE[1] * SS))
        if inset is not None:
            image.paste(inset.resize(((INSET[2] - INSET[0]) * SS, (INSET[3] - INSET[1]) * SS)),
                        (INSET[0] * SS, INSET[1] * SS))
            c.rect(*INSET, outline=INK, radius=2, width=2)

    trace(c, (24, 668, 1356, 792), "roll", t, t[i], log["roll"], log["sp_roll"], limit)
    trace(c, (24, 800, 1356, 924), "pitch", t, t[i], log["pitch"], log["sp_pitch"], limit)
    trace(c, (24, 932, 1356, 1056), "yaw", t, t[i], log["heading"], log["yaw_stick"] * yaw_limit, yaw_limit,
          note="turned since take-off · orange is the yaw stick, full stick = top of the scale")
    c.text(170, 682, "control cmd", 22, ORANGE, bold=True)
    c.text(330, 682, "actual", 22, BLUE, bold=True)

    gimbal(c, 1400, 750, 224, stick(log["rc_yaw"][i]), stick(log["rc_thr"][i]), "throttle · yaw", "")
    gimbal(c, 1652, 750, 224, stick(log["rc_roll"][i]), stick(log["rc_pitch"][i]), "pitch · roll", "")
    c.text(1638, 1012, "pilot's sticks", 22, MUTED, anchor="ma")
    return image.reduce(SS)


class Footage:
    """Frames of the recorded video from `start` seconds on, at FPS, letterboxed to the box."""

    def __init__(self, path, start, box=FOOTAGE, crop=None):
        w, h = box[2] - box[0], box[3] - box[1]
        self.size, self.last = (w, h), None
        zoom = ""
        if crop:                                                   # fractions of the frame: x0,y0,x1,y1
            x0, y0, x1, y1 = crop
            zoom = f"crop=iw*{x1 - x0}:ih*{y1 - y0}:iw*{x0}:ih*{y0},"
        fit = (f"{zoom}fps={FPS},scale={w}:{h}:force_original_aspect_ratio=decrease,"
               f"pad={w}:{h}:(ow-iw)/2:(oh-ih)/2")
        self.process = subprocess.Popen(
            [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-ss", f"{start:.3f}", "-i", str(path),
             "-vf", fit, "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE)

    def next(self):
        """The next frame; the last one is held when the footage runs out."""
        data = self.process.stdout.read(self.size[0] * self.size[1] * 3)
        if len(data) == self.size[0] * self.size[1] * 3:
            self.last = Image.frombytes("RGB", self.size, data)
        if self.last is None:
            raise SystemExit("the footage has no frame at that time; check --motors-at")
        return self.last

    def close(self):
        self.process.kill()
        self.process.wait()


def render(path, out_dir, start=None, stop=None, video=None, motors_at=None, box=False, video2=None,
           motors_at2=None, crop=None, name=None):
    log = read_log(path)
    t = log["ms"] / 1000
    running = np.max([log[f"m{i}"] for i in range(1, 5)], axis=0) > 1000
    if not running.any():
        print(f"{path.name}: the motors never ran, nothing to show")
        return
    motors_start = t[np.argmax(running)]
    start = max(0.0, motors_start - 1) if start is None else start
    stop = min(t[-1], t[len(t) - 1 - np.argmax(running[::-1])] + 2) if stop is None else stop
    if stop <= start:
        raise SystemExit(f"{path.name}: nothing between {start} and {stop} s")
    height = replay_height(log)
    heading = log["yaw"] - log["yaw"][np.argmax(running)]            # turned since the motors started
    q = quaternions(log["roll"], log["pitch"], heading)
    digits = "".join(ch for ch in path.stem if ch.isdigit())
    number = int(digits) if digits else None
    shown = (t >= start - 8) & (t <= stop)
    biggest = np.abs(np.concatenate([log[k][shown] for k in ("roll", "pitch", "sp_roll", "sp_pitch")])).max()
    limit = max(10.0, 5 * math.ceil(biggest / 5))
    log["heading"] = heading                                         # degrees turned since the motors started
    log["yaw_stick"] = (log["rc_yaw"] - 1500) / 500                  # -1..1
    yaw_limit = max(15.0, 15 * math.ceil(np.abs(heading[shown]).max() / 15))

    drone_box = (972, 124, W - 24, 644)                          # footage or path on the left
    trail = None
    if video is None and not box:
        assisted = log["alt_hold"] > 0 if "alt_hold" in log else np.zeros(len(t), bool)
        trail = Trail(path_estimate(log), height, log["yaw"], assisted)
    first = np.searchsorted(t, start)
    base = Image.new("RGB", (W * SS, H * SS), BG)
    c = Canvas(base)
    c.text(24, 36, TITLE, 46, bold=True)
    c.rect(*drone_box, fill=PANEL)
    c.rect(*FOOTAGE, fill=PANEL, outline=LINE if box else None)
    if box:
        c.text((FOOTAGE[0] + FOOTAGE[2]) / 2, (FOOTAGE[1] + FOOTAGE[3]) / 2, "flight footage", 30, MUTED,
               anchor="mm")

    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / ((name or path.stem) + ".mp4")
    footage, footage2, sound = None, None, []
    if video is not None:
        offset = motors_at + (start - motors_start)              # footage time of the first frame
        if offset < 0:
            raise SystemExit(f"the footage starts {-offset:.1f} s after this cut; use a later --from")
        footage = Footage(video, offset, crop=crop)
        if video2 is not None:
            offset2 = motors_at2 + (start - motors_start)
            if offset2 < 0:
                raise SystemExit(f"the second footage starts {-offset2:.1f} s after this cut; use a later --from")
            footage2 = Footage(video2, offset2, INSET)
        sound = ["-ss", f"{offset:.3f}", "-i", str(video), "-map", "0:v", "-map", "1:a?", "-c:a", "aac"]
    times = np.arange(start, stop, 1 / FPS)
    encoder = subprocess.Popen(
        [imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", *sound, "-c:v", "libx264", "-crf", "22",
         "-preset", "medium", "-pix_fmt", "yuv420p", "-t", f"{len(times) / FPS:.3f}",
         "-movflags", "+faststart", str(out)], stdin=subprocess.PIPE)
    for now in times:
        i = min(np.searchsorted(t, now), len(t) - 1)
        image = frame(base, log, t, i, height, q, number, limit, yaw_limit, drone_box, footage and footage.next(), trail, first,
                      footage2 and footage2.next())
        encoder.stdin.write(image.tobytes())
    encoder.stdin.close()
    failed = encoder.wait()
    for f in (footage, footage2):
        if f:
            f.close()
    if failed:
        raise SystemExit(f"{out}: ffmpeg failed")
    print(f"{out}  ({len(times) / FPS:.0f} s)")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("files", nargs="+", type=pathlib.Path)
    ap.add_argument("-o", "--out", type=pathlib.Path, default=ROOT / "logs" / "plot", help="output folder")
    ap.add_argument("--from", dest="start", type=float, help="seconds since arming")
    ap.add_argument("--to", dest="stop", type=float)
    ap.add_argument("--video", type=pathlib.Path, help="footage of the same flight (one log only)")
    ap.add_argument("--motors-at", type=float, help="time in the footage at which the motors start, s")
    ap.add_argument("--video2", type=pathlib.Path, help="a second angle, shown small in the corner")
    ap.add_argument("--motors-at2", type=float, help="time in the second footage at which the motors start, s")
    ap.add_argument("--crop", help="zoom into the first footage: x0,y0,x1,y1 as fractions of the frame")
    ap.add_argument("--name", help="output file name, without .mp4 (one log only)")
    ap.add_argument("--box", action="store_true", help="draw an empty footage box, to preview the layout")
    args = ap.parse_args()
    if args.video and (args.motors_at is None or len(args.files) != 1):
        ap.error("--video needs --motors-at and exactly one log")
    if args.video2 and (args.video is None or args.motors_at2 is None):
        ap.error("--video2 needs --video and --motors-at2")
    for path in args.files:
        render(path, args.out, args.start, args.stop, args.video, args.motors_at, args.box, args.video2,
               args.motors_at2, [float(v) for v in args.crop.split(",")] if args.crop else None, args.name)


if __name__ == "__main__":
    main()
