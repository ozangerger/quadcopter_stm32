#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "pillow", "imageio-ffmpeg", "opencv-python-headless", "rerun-sdk==0.46.1"]
# ///
"""Measure where the drone flew from two fixed cameras, and compare it with the tilt-based estimate.

    uv run scripts/triangulate.py logs/flight_55.csv \\
        --video1 IMG_2744.MOV --motors-at1 70.19 --video2 dji.mp4 --motors-at2 68.44 \\
        --focal1 400 --focal2 560 --height1 0.657 --height2 0.655 --from 30 --to 70

--motors-at is the time in each video at which the motors start (as for log2video.py). --focal is the
focal length in pixels for a picture 960 px wide (from the lens: iPhone ultra-wide 400, DJI Osmo
Pocket 3 560); --height is the lens height above the floor in m.

How it works. The drone is found in every frame of both videos (it is the thing that moves). Thousands
of synchronised sightings fix the relative position of the two cameras (essential matrix). The scale
and the vertical come from the lens heights, the cameras being level, and the drone's resting place
on the floor at the start (its centre `--rest-height` above the floor). Where the lens heights, the
level assumption and the geometry disagree, the angles printed show by how much.

Limits: positions are good to about 0.1 to 0.2 m, only where both cameras see the drone, and the
drone leaves the picture above about 1.3 m. Writes logs/plot/<log name>_track.npz and a comparison
clip logs/plot/<log name>_track.mp4 (the estimate of log2video.py against this measurement).
"""
import argparse
import pathlib
import subprocess

import cv2
import imageio_ffmpeg
import numpy as np
from PIL import Image

import log2video as lv
from log2rerun import ROOT, read_log, replay_height

W, H = 960, 540                    # frames are analysed at this size
CX, CY = W / 2, H / 2
Z_MAX = 1.2                        # above this the drone is near the top of the picture


def frames(path, start, duration):
    process = subprocess.Popen(
        [imageio_ffmpeg.get_ffmpeg_exe(), "-loglevel", "error", "-ss", f"{start:.3f}", "-t", f"{duration:.3f}",
         "-i", str(path), "-vf", f"fps=30,scale={W}:{H}", "-f", "rawvideo", "-pix_fmt", "gray", "-"],
        stdout=subprocess.PIPE)
    while len(raw := process.stdout.read(W * H)) == W * H:
        yield np.frombuffer(raw, np.uint8).reshape(H, W)
    process.kill()


def detect(path, start, duration):
    """(time since `start`, x, y) of the moving blob in each frame; NaN where nothing was found."""
    sample = [f.astype(np.float32) for k, f in enumerate(frames(path, start, duration)) if k % 45 == 0]
    background = np.median(np.stack(sample), axis=0)
    out, previous = [], None
    for k, frame in enumerate(frames(path, start, duration)):
        moving = (np.abs(frame.astype(np.float32) - background) > 38).astype(np.uint8)
        moving = cv2.dilate(cv2.morphologyEx(moving, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8)),
                            np.ones((9, 9), np.uint8))
        n, _, stats, centres = cv2.connectedComponentsWithStats(moving)
        best = None
        for i in range(1, n):
            area = stats[i, cv2.CC_STAT_AREA]
            if not 60 <= area <= 40000:
                continue
            score = area if previous is None else area - 4 * np.hypot(*(centres[i] - previous))
            if best is None or score > best[0]:
                best = (score, *centres[i])
        if best:
            previous = np.array(best[1:])
            out.append((k / 30, *previous))
        else:
            out.append((k / 30, np.nan, np.nan))
    return np.array(out)


def solve(t, p1, p2, f1, f2, h1, h2, rest_height, rest_window):
    """World positions (x, y, z in m, z up, origin at the take-off point) for each time in t."""
    n1, n2 = (p1 - [CX, CY]) / f1, (p2 - [CX, CY]) / f2
    essential, inliers = cv2.findEssentialMat(n1, n2, focal=1.0, pp=(0, 0), method=cv2.RANSAC, prob=0.999,
                                              threshold=3.0 / (0.5 * (f1 + f2)))
    inliers = inliers.ravel().astype(bool)
    _, rot, shift, _ = cv2.recoverPose(essential, n1[inliers], n2[inliers])
    points = cv2.triangulatePoints(np.hstack([np.eye(3), np.zeros((3, 1))]), np.hstack([rot, shift]),
                                   n1[inliers].T, n2[inliers].T)
    points = (points[:3] / points[3]).T
    t = t[inliers]
    second = (-rot.T @ shift).ravel()                                 # camera 2, camera 1 at the origin
    # Gravity, in camera-1 axes: both cameras level and at the same height. Three conditions on one
    # direction; the smallest singular vector satisfies them best, and the residuals say how well.
    rows = np.array([[1, 0, 0.0], rot[0], second / np.linalg.norm(second)])
    g = np.linalg.svd(rows)[2][-1]
    g = g if g[1] > 0 else -g                                         # camera y points down
    residual = np.degrees(np.arcsin(np.abs(rows @ g)))
    rest = np.median(points[(t > rest_window[0]) & (t < rest_window[1])], axis=0)
    scale = (h1 - rest_height) / (g @ rest)
    up = -g
    east = np.cross(up, [0, 0, 1.0])
    east /= np.linalg.norm(east)
    north = np.cross(up, east)
    metric = points * scale
    world = np.column_stack([metric @ east, metric @ north, h1 + metric @ up])
    origin = np.median(world[(t > rest_window[0]) & (t < rest_window[1])], axis=0)
    world[:, :2] -= origin[:2]
    return t, world, dict(residual=residual, baseline=scale * np.linalg.norm(second), inliers=inliers.sum())


def align(estimate, t_log, t, world):
    """Rotate and shift the estimate into the cameras' frame: the one angle and offset it is allowed."""
    use = world[:, 2] < Z_MAX
    measured = world[use, :2]
    mine = np.column_stack([np.interp(t[use], t_log, estimate[:, k]) for k in range(2)])
    best = None
    for degrees in np.arange(0, 360, 1.0):
        a = np.radians(degrees)
        rotation = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
        moved = mine @ rotation.T
        shift = measured.mean(0) - moved.mean(0)
        error = np.sqrt(np.mean(np.sum((moved + shift - measured) ** 2, axis=1)))
        if best is None or error < best[0]:
            best = (error, rotation, shift, moved + shift)
    error, rotation, shift, moved = best
    correlation = [np.corrcoef(moved[:, k], measured[:, k])[0, 1] for k in (0, 1)]
    spread = np.sqrt(np.mean(np.sum((measured - measured.mean(0)) ** 2, axis=1)))
    return rotation, shift, dict(error=error, spread=spread, correlation=correlation, samples=int(use.sum()))


VID1 = (24, 124, 954, 647)                 # the main angle, 930 x 523, 16:9
VID2 = (966, 124, 1896, 647)               # the second angle
OVER = (36, 385, 286, 635)                 # small overlay on the main angle: path seen from above
GREEN = lv.AQUA
LOG_COLOUR, CMD_COLOUR = lv.BLUE, lv.ORANGE


def nice(value, step):
    return max(step, np.ceil(value / step) * step)


def panel(c, box, title, t, now, series, lo, hi, unit="", span=10.0, n=5):
    """One plot of the last `span` s. series: (values, colour, label); NaN breaks the line."""
    x0, y0, x1, y1 = box
    c.rect(*box, fill=lv.PANEL)
    c.text(x0 + 14, y0 + 10, title, 22, bold=True)
    lx = x0 + 14
    for values, colour, label, *_ in series:                    # legend, one line under the title
        c.line([(lx, y0 + 49), (lx + 22, y0 + 49)], colour, 4)
        c.text(lx + 30, y0 + 49, label, 17, lv.MUTED, anchor="lm")
        lx += 30 + len(label) * 10 + 26
    left, right, top, bottom = x0 + 62, x1 - 16, y0 + 66, y1 - 26
    ticks = np.linspace(lo, hi, n)
    for v in ticks:
        y = bottom - (v - lo) / (hi - lo) * (bottom - top)
        c.line([(left, y), (right, y)], lv.LINE, 2 if abs(v) < 1e-9 else 1)
        c.text(left - 8, y, f"{v:g}", 16, lv.MUTED, anchor="rm")
    for s in range(int(np.ceil((now - span) / 2) * 2), int(now) + 1, 2):
        x = left + (s - (now - span)) / span * (right - left)
        if x < left + 12:
            continue
        c.line([(x, bottom), (x, bottom + 5)], lv.MUTED, 1)
        c.text(x, bottom + 6, f"{s}", 15, lv.MUTED, anchor="ma")
    i0, i1 = np.searchsorted(t, [now - span, now], side="right")
    readout = []
    for values, colour, label, *shown in series:
        xs = left + (t[i0:i1] - (now - span)) / span * (right - left)
        ys = bottom - (np.clip(values[i0:i1], lo, hi) - lo) / (hi - lo) * (bottom - top)
        run = []
        for x, y, v in zip(xs, ys, values[i0:i1]):
            if np.isfinite(v):
                run.append((x, y))
                continue
            if len(run) > 1:
                c.line(run, colour, 3)
            elif run:
                c.circle(*run[0], 2.5, fill=colour)
            run = []
        if len(run) > 1:
            c.line(run, colour, 3)
        elif run:
            c.circle(*run[0], 2.5, fill=colour)
        v = values[i1 - 1] if i1 > i0 else np.nan
        if np.isfinite(v):
            c.circle(right, bottom - (np.clip(v, lo, hi) - lo) / (hi - lo) * (bottom - top), 5, fill=colour)
        v = shown[0](v) if shown and np.isfinite(v) else v
        readout.append((colour, f"{v:+.1f}" if np.isfinite(v) else "--"))
    rx = x1 - 14
    for colour, text in reversed(readout):                       # live values, right-aligned
        c.text(rx, y0 + 12, text, 20, lv.INK, anchor="ra", bold=True)
        c.circle(rx - len(text) * 12 - 12, y0 + 24, 5, fill=colour)
        rx -= len(text) * 12 + 36
    c.text(x1 - 14, y0 + 49, unit, 16, lv.MUTED, anchor="rm")


def render(path, log, out, args, t, world, estimate_xy, window):
    lt = log["ms"] / 1000
    grid = np.arange(window[0], window[1], 1 / lv.FPS)
    measured = np.full((len(grid), 3), np.nan)                   # x, y, height from the cameras
    good = world[:, 2] < Z_MAX
    index = np.searchsorted(t, grid)
    for k, i in enumerate(index):
        for j in (i - 1, i):
            if 0 <= j < len(t) and good[j] and abs(t[j] - grid[k]) < 0.08:
                measured[k] = world[j]
    on = lambda v: np.interp(grid, lt, v)
    estimate = np.column_stack([on(estimate_xy[:, 0]), on(estimate_xy[:, 1])])
    height = on(replay_height(log))
    roll, sp_roll, pitch, sp_pitch = on(log["roll"]), on(log["sp_roll"]), on(log["pitch"]), on(log["sp_pitch"])
    first_on = np.searchsorted(lt, args.motors_start)
    yaw = on(log["yaw"] - log["yaw"][first_on])                  # heading relative to take-off, deg
    stick = on((log["rc_yaw"] - 1500) / 5.0)                     # yaw stick, % of full deflection
    yaw_lim = nice(max(np.abs(yaw).max(), 10), 15)
    extent = nice(max(np.nanmax(np.abs(measured[:, :2])), np.abs(estimate).max()) + 0.1, 0.5)
    pos_lim = nice(max(np.nanmax(np.abs(measured[:, :2])), np.abs(estimate).max()), 0.5)
    ang_lim = nice(max(np.abs(roll).max(), np.abs(sp_roll).max(), np.abs(pitch).max(), np.abs(sp_pitch).max()), 5)
    alt_hi = nice(max(height.max(), 1.0), 0.5)

    base = Image.new("RGB", (lv.W * lv.SS, lv.H * lv.SS), lv.BG)
    c = lv.Canvas(base)
    c.text(24, 26, f"Flight {args.log.stem[-2:]}: onboard log and two cameras", 40, bold=True)
    c.text(24, 80, lv.TITLE, 22, lv.MUTED)
    c.rect(*VID1, fill=lv.PANEL)
    c.rect(*VID2, fill=lv.PANEL)
    ox0, oy0, ox1, oy1 = OVER
    ocx, ocy = (ox0 + ox1) / 2, (oy0 + oy1) / 2 + 6
    scale = (ox1 - ox0 - 24) / (2 * extent)
    to_screen = lambda p: (ocx + scale * p[0], ocy - scale * p[1])

    def shade(image, box, amount=0.6):
        r = [v * lv.SS for v in box]
        tile = image.crop(r)
        image.paste(Image.blend(tile, Image.new("RGB", tile.size, lv.BG), amount), r[:2])

    footage = lv.Footage(args.video1, args.motors_at1 + (window[0] - args.motors_start), VID1, args.crop)
    inset = lv.Footage(args.video2, args.motors_at2 + (window[0] - args.motors_start), VID2, args.crop2)
    sound = ["-ss", f"{args.motors_at1 + (window[0] - args.motors_start):.3f}", "-i", str(args.video1),
             "-map", "0:v", "-map", "1:a?", "-c:a", "aac"]
    encoder = subprocess.Popen(
        [imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
         "-s", f"{lv.W}x{lv.H}", "-r", str(lv.FPS), "-i", "-", *sound, "-c:v", "libx264", "-crf", "22",
         "-pix_fmt", "yuv420p", "-t", f"{len(grid) / lv.FPS:.3f}", "-movflags", "+faststart", str(out)],
        stdin=subprocess.PIPE)
    trail = 6 * lv.FPS
    cols = [(24 + i * 629, 24 + i * 629 + 613) for i in range(3)]
    rows = [(659, 853), (863, 1057)]
    boxes = [(cols[i][0], rows[r][0], cols[i][1], rows[r][1]) for r in range(2) for i in range(3)]
    for k, now in enumerate(grid):
        image = base.copy()
        c = lv.Canvas(image)
        for frame_, box in ((footage.next(), VID1), (inset.next(), VID2)):
            image.paste(frame_.resize(((box[2] - box[0]) * lv.SS, (box[3] - box[1]) * lv.SS)),
                        (box[0] * lv.SS, box[1] * lv.SS))
        shade(image, OVER)                                       # the overlay on the main angle
        shade(image, (OVER[0], OVER[3] - 34, OVER[2], OVER[3]), 0.3)
        for g in np.arange(-extent, extent + 0.01, 0.5):
            c.line([to_screen((g, -extent)), to_screen((g, extent))], lv.LINE, 1)
            c.line([to_screen((-extent, g)), to_screen((extent, g))], lv.LINE, 1)
        lo = max(0, k - trail)
        if k - lo > 1:
            c.line([to_screen(p) for p in estimate[lo:k + 1:2]], LOG_COLOUR, 4)
        for j in np.where(np.isfinite(measured[lo:k + 1, 0]))[0][::2]:
            c.circle(*to_screen(measured[lo + j]), 2.5, fill=GREEN)
        c.circle(*to_screen(estimate[k]), 8, outline=LOG_COLOUR, width=3)
        if np.isfinite(measured[k, 0]):
            c.circle(*to_screen(measured[k]), 5, fill=GREEN)
        c.text(ox0 + 10, oy0 + 6, "from above · 0.5 m squares", 14, lv.MUTED)
        c.text(ox0 + 10, oy1 - 8, f"height {height[k]:.1f} m", 20, lv.INK, anchor="ld", bold=True)
        c.text(ox1 - 10, oy1 - 8, f"{now:.1f} s", 18, lv.MUTED, anchor="rd")
        c.text(VID1[2] - 10, VID1[3] - 8, "iPhone ultra-wide", 16, lv.INK, anchor="rd")
        c.text(VID2[2] - 10, VID2[3] - 8, "DJI Osmo Pocket 3", 16, lv.INK, anchor="rd")
        panel(c, boxes[0], "x position", grid, now, [(estimate[:, 0], LOG_COLOUR, "onboard log"),
              (measured[:, 0], GREEN, "cameras")], -pos_lim, pos_lim, "m", n=3)
        panel(c, boxes[1], "y position", grid, now, [(estimate[:, 1], LOG_COLOUR, "onboard log"),
              (measured[:, 1], GREEN, "cameras")], -pos_lim, pos_lim, "m", n=3)
        panel(c, boxes[2], "altitude", grid, now, [(height, LOG_COLOUR, "onboard log"),
              (measured[:, 2], GREEN, "cameras")], 0, alt_hi, "m", n=int(round(alt_hi / 0.5)) + 1)
        panel(c, boxes[3], "yaw, relative to take-off", grid, now,
              [(stick / 100 * yaw_lim, CMD_COLOUR, "control cmd (stick, %)", lambda v: v / yaw_lim * 100),
               (yaw, LOG_COLOUR, "actual heading (deg)")], -yaw_lim, yaw_lim, "deg")
        panel(c, boxes[4], "roll", grid, now, [(sp_roll, CMD_COLOUR, "control cmd"),
              (roll, LOG_COLOUR, "actual")], -ang_lim, ang_lim, "deg")
        panel(c, boxes[5], "pitch", grid, now, [(sp_pitch, CMD_COLOUR, "control cmd"),
              (pitch, LOG_COLOUR, "actual")], -ang_lim, ang_lim, "deg")
        encoder.stdin.write(image.reduce(lv.SS).tobytes())
    encoder.stdin.close()
    encoder.wait()
    footage.close()
    inset.close()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", type=pathlib.Path)
    ap.add_argument("--video1", type=pathlib.Path, required=True)
    ap.add_argument("--motors-at1", type=float, required=True)
    ap.add_argument("--video2", type=pathlib.Path, required=True)
    ap.add_argument("--motors-at2", type=float, required=True)
    ap.add_argument("--focal1", type=float, default=400)
    ap.add_argument("--focal2", type=float, default=560)
    ap.add_argument("--height1", type=float, default=0.657)
    ap.add_argument("--height2", type=float, default=0.655)
    ap.add_argument("--rest-height", type=float, default=0.07)
    ap.add_argument("--crop", default="0.109,0,0.829,0.72", help="zoom into video 1, as log2video.py")
    ap.add_argument("--crop2", default=None, help="zoom into video 2, the same way")
    ap.add_argument("--from", dest="start", type=float, help="clip start, s since arming")
    ap.add_argument("--to", dest="stop", type=float)
    ap.add_argument("-o", "--out", type=pathlib.Path, default=ROOT / "logs" / "plot")
    args = ap.parse_args()
    args.crop = [float(v) for v in args.crop.split(",")]
    args.crop2 = [float(v) for v in args.crop2.split(",")] if args.crop2 else None

    log = read_log(args.log)
    lt = log["ms"] / 1000
    running = np.max([log[f"m{i}"] for i in range(1, 5)], axis=0) > 1000
    args.motors_start, motors_stop = lt[running][0], lt[running][-1]
    first, last = args.motors_start + 0.4, motors_stop
    zero1, zero2 = args.motors_at1 - args.motors_start, args.motors_at2 - args.motors_start
    print("finding the drone in both videos ...")
    d1 = detect(args.video1, zero1 + first, last - first)
    d2 = detect(args.video2, zero2 + first, last - first)
    t = first + d1[:, 0]
    both = np.isfinite(d1[:, 1]) & np.isfinite(d2[:, 1])
    print(f"drone found in {np.isfinite(d1[:, 1]).mean():.0%} and {np.isfinite(d2[:, 1]).mean():.0%} of the frames,"
          f" in both for {both.mean():.0%}")
    rest = (first, first + 2.5)
    t, world, info = solve(t[both], d1[both, 1:], d2[both, 1:], args.focal1, args.focal2, args.height1,
                           args.height2, args.rest_height, rest)
    print(f"cameras {info['baseline']:.2f} m apart; level and equal-height conditions off by "
          f"{np.round(info['residual'], 1)} deg (small means the geometry is consistent)")
    lv.DRAG = 0.2
    estimate = lv.path_estimate(log)
    rotation, shift, fit = align(estimate, lt, t, world)
    estimate_xy = estimate @ rotation.T + shift
    print(f"estimate against measurement over {fit['samples']} samples: error {fit['error']:.2f} m rms "
          f"(the path moves {fit['spread']:.2f} m rms), correlation {fit['correlation'][0]:.2f} / "
          f"{fit['correlation'][1]:.2f}")
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez(args.out / f"{args.log.stem}_track.npz", t=t, world=world, **{k: np.array(v) for k, v in fit.items()})
    window = (args.start if args.start is not None else first, args.stop if args.stop is not None else last)
    out = args.out / f"{args.log.stem}_track.mp4"
    render(args.log, log, out, args, t, world, estimate_xy, window)
    print(out)


if __name__ == "__main__":
    main()
