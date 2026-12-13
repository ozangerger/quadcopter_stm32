#!/usr/bin/env python3
"""Fetch the SD card logs from the board over USB and convert them.

    scripts/sdpull.py                  # with the board plugged in and disarmed

New logs are saved as logs/sd/LOGnnnn_<session>.BIN, and each arming in them becomes
logs/flight_NN.csv (scripts/sdlog2csv.py). Logs already there are not fetched again.
Needs pyserial. Close any serial terminal on the port first.
"""
import argparse
import glob
import pathlib
import struct
import sys
import time
import zlib

import importlib.util

HERE = pathlib.Path(__file__).resolve().parent
_spec = importlib.util.spec_from_file_location("sdlog2csv", HERE / "sdlog2csv.py")
sdlog2csv = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(sdlog2csv)


class TransferError(Exception):
    pass


def read_exact(f, n):
    b = f.read(n)
    if len(b) != n:
        raise TransferError("the transfer stopped (armed, a key pressed, or a card error?)")
    return b


def read_line(f, prefix):
    """The next line starting with `prefix`; other console output is skipped."""
    for _ in range(2000):
        line = f.readline()
        if not line:
            break
        at = line.find(prefix.encode())
        if at >= 0:
            return line[at:].decode(errors="replace").strip()
    raise TransferError(f"no {prefix!r} from the board (old firmware, or armed?)")


def receive_list(f):
    """[(number, bytes on card, session hex)] from the reply to @L."""
    files = []
    while True:
        line = read_line(f, "SDF")
        if line == "SDF end":
            return sorted(files)
        _, n, size, session = line.split(",")
        files.append((int(n), int(size), session))


def receive_file(f, number, progress=None):
    """The bytes of one log from the reply to @G<number>, checked."""
    line = read_line(f, "SDG")
    if line != f"SDG,{number}":
        raise TransferError(line)
    data = bytearray()
    while True:
        kind = read_exact(f, 1)
        if kind == b"\x01":
            (n,) = struct.unpack("<H", read_exact(f, 2))
            data += read_exact(f, n)
            if progress:
                progress(len(data))
        elif kind == b"\x02":
            crc, total = struct.unpack("<II", read_exact(f, 8))
            if total != len(data) or crc != zlib.crc32(data):
                raise TransferError("data damaged on the way, run again")
            return bytes(data)
        else:
            raise TransferError("unexpected data from the board, run again")


def default_port():
    ports = glob.glob("/dev/cu.usbmodem*") or glob.glob("/dev/ttyACM*")
    if not ports:
        sys.exit("no board on USB")
    return sorted(ports)[0]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-p", "--port", help="serial port (default: found)")
    ap.add_argument("-o", "--out", type=pathlib.Path, default=HERE.parent / "logs", help="output folder")
    ap.add_argument("--min-seconds", type=float, default=0.0, help="no CSV for shorter armings (bench arming)")
    args = ap.parse_args()
    import serial

    raw = args.out / "sd"
    raw.mkdir(parents=True, exist_ok=True)
    s = serial.Serial(args.port or default_port(), 115200, timeout=3)
    s.dtr = True
    time.sleep(0.8)                       # the board prints its status when the port opens
    s.write(b"\r")                        # ends a transfer or half a command left over
    time.sleep(0.2)
    try:
        s.reset_input_buffer()
        s.write(b"@L\r")
        files = receive_list(s)
        new = [(n, size, ses) for n, size, ses in files if not (raw / f"LOG{n:04d}_{ses}.BIN").exists()]
        print(f"{len(files)} logs on the card, {len(new)} new")
        for n, size, ses in new:
            name = f"LOG{n:04d}_{ses}.BIN"
            s.reset_input_buffer()
            start = time.time()
            s.write(f"@G{n}\r".encode())
            data = receive_file(s, n, lambda got: print(f"\r{name}: {got / 1e6:.1f} MB", end="", flush=True))
            print(f"\r{name}: {len(data) / 1e6:.1f} MB in {time.time() - start:.1f} s")
            (raw / name).write_bytes(data)
            for seg in sdlog2csv.segments(raw / name):
                secs = seg["rows"][-1][0] / 1000 if seg["rows"] else 0.0
                if not seg["rows"] or secs < args.min_seconds:
                    print(f"  no CSV for an arming of {secs:.1f} s")
                    continue
                out = args.out / f"flight_{sdlog2csv.next_number(args.out):02d}.csv"
                sdlog2csv.write_csv(seg, name, out)
                print(f"  {out}  {secs:.1f} s, ended by {seg['why'] or 'power loss'}, {seg['lost']} records lost")
    except TransferError as e:
        sys.exit(f"\nfailed: {e}")
    finally:
        s.write(b"b")                     # back to the normal stream
        s.close()


if __name__ == "__main__":
    main()
