#!/usr/bin/env bash
# PC test of the SD logger and scripts/sdlog2csv.py. Needs gcc, python3, mkfs.fat and fsck.fat
# (Linux: dosfstools) and third_party/fatfs (scripts/fetch_deps.sh).
set -euo pipefail
export PATH="$PATH:/usr/sbin:/sbin"
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
cd "$work"

# -iquote for src: its time.h must not hide the system <time.h>. No -I, for the same reason.
gcc -std=gnu11 -g -Wall -Wextra -Wno-unused-parameter -fsanitize=address,undefined \
    -iquote "$root/src" -iquote "$root/src/storage" -iquote "$root/third_party/fatfs/source" \
    -o test "$root/tests/sdlog/test_sdlog.c" "$root/src/storage/sdlog.c" "$root/src/storage/diskio.c" \
    "$root/src/storage/sdxfer.c" "$root/src/flightlog.c" "$root/third_party/fatfs/source/ff.c"

truncate -s 1G card.img
mkfs.fat -F 32 card.img >/dev/null
./test card.img
fsck.fat -n card.img

for k in 1 2 3 4; do python3 "$root/scripts/sdlog2csv.py" -o out LOG000$k.BIN; done

ROOT="$root" python3 - <<'EOF'
import glob
def rows(p):
    lines = [l.strip().split(",") for l in open(p) if l.startswith("F,") and l.strip() != "F end"]
    return lines[0], lines[1:]
files = sorted(glob.glob("out/flight_*.csv"))
assert len(files) == 5, files                      # flight 2 holds two armings
# Flight 1 against the console dump of the same samples: every column of `l` must agree.
h1, sd = rows(files[0]); h2, ram = rows("ram.csv")
assert h1[:len(h2)] == h2, (h1, h2)
assert len(sd) == 3100 and len(ram) == 3100, (len(sd), len(ram))
for a, b in zip(sd, ram):
    assert [float(x) for x in a[2:len(h2)]] == [float(x) for x in b[2:]], (a, b)
assert [float(x) for x in sd[0][len(h2):]] == [10, 20, -30, 100, -200, -1000,
    1501, 1502, 1003, 1504, 2000, 1000, 1700, 1508, 1509, 1510, 1, -123.4], sd[0][len(h2):]
info = lambda p: open(p).readline()
assert "SwA" in info(files[0]) and "lost: 0." in info(files[0])
notes = [l.rstrip() for l in open(files[0]) if l.startswith("#")]
assert len(notes) == 11 and "temp 25.50 -> 3.25 C, registers 06-09 53 20 f7 00, i2c ok 1000 err 2" in notes[2], notes
assert notes[3] == "#   -4 raw 000000 000000 rdy f7 101000.0 Pa", notes[3]
assert notes[10] == "#   +3 raw 070000 000000 rdy f7 101800.0 Pa", notes[10]
assert "tilted too far" in info(files[1]) and "lost: 0." not in info(files[1]), info(files[1])
assert len(rows(files[1])[1]) > 500 and len(rows(files[2])[1]) == 250, len(rows(files[2])[1])
assert "card write failed" in info(files[3]) and 450 <= len(rows(files[3])[1]) <= 500, len(rows(files[3])[1])
assert "power lost" in info(files[4]) and 700 <= len(rows(files[4])[1]) <= 750, len(rows(files[4])[1])
# Every sample of both IMUs, four to a record.
imu = [l.rstrip().split(",") for l in open("out/imu/flight_01.csv") if not l.startswith("#")]
head, imu = imu[0], imu[1:]
assert len(imu) == 4 * 3100 and head[:7] == ["ms", "t1_us", "t2_us", "ok1", "ok2", "new1", "new2"], (len(imu), head)
r = dict(zip(head, map(float, imu[0])))
assert (r["g1x"], r["g1y"], r["a1x"], r["a1z"]) == (9.9, -20.2, 1.0, -1.0), r
assert (r["g2x"], r["g2y"], r["a2y"], r["a2z"], r["temp2_c"]) == (-11.0, 18.0, 1.0, -2.0, 34.75), r
assert all(int(b[0]) - int(a[0]) == 1 for a, b in zip(imu, imu[1:]))          # no sample missing or twice
assert all((int(x[2]) - int(x[1])) % 65536 == 40 for x in imu)
assert 100 <= sum(x[6] == "0" for x in imu) <= 130, sum(x[6] == "0" for x in imu)
# What came over USB against the files on the card.
import importlib.util, io, os, sys
spec = importlib.util.spec_from_file_location("sdpull", os.environ["ROOT"] + "/scripts/sdpull.py")
sdpull = importlib.util.module_from_spec(spec); spec.loader.exec_module(sdpull)
usb = io.BytesIO(open("usb.bin", "rb").read())
listed = sdpull.receive_list(usb)
assert [f[0] for f in listed] == [1, 2, 3, 4], listed
assert listed[0][1] == os.path.getsize("LOG0001.BIN") and listed[3][1] == 64 << 20, listed
got = sdpull.receive_file(usb, 1)
assert got == open("LOG0001.BIN", "rb").read()
got = sdpull.receive_file(usb, 4)                  # the logged part only
assert 0 < len(got) < 200_000 and len(got) % 512 == 0 and open("LOG0004.BIN", "rb").read(len(got)) == got, len(got)
open("pulled4.BIN", "wb").write(got)
import importlib.util as u
s2 = u.spec_from_file_location("c", os.environ["ROOT"] + "/scripts/sdlog2csv.py"); c = u.module_from_spec(s2); s2.loader.exec_module(c)
assert [x["rows"] for x in c.segments("pulled4.BIN")] == [x["rows"] for x in c.segments("LOG0004.BIN")]
try:
    sdpull.receive_file(usb, 9); raise SystemExit("expected an error")
except sdpull.TransferError as e:
    assert "no such file" in str(e)
print("PASS")
EOF
