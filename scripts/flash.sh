#!/usr/bin/env bash
# Flash build/fw.bin over USB DFU.
# If our firmware is running, asks it to reboot into the ROM bootloader first;
# otherwise hold BOOT while plugging in USB before running this.
set -uo pipefail
BIN="${1:-$(dirname "$0")/../build/fw.bin}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
# Serial port: Linux uses /dev/ttyACM0, macOS /dev/cu.usbmodem*.
if [ -z "${PORT:-}" ]; then
  PORT=/dev/ttyACM0
  for p in /dev/cu.usbmodem*; do [ -e "$p" ] && PORT="$p" && break; done
fi
# pyserial: use the repo venv (.venv-tools) if present, else system python3.
PY="$ROOT/.venv-tools/bin/python"
[ -x "$PY" ] || PY=python3

# True when the STM32 ROM bootloader is on USB (works on Linux and macOS).
in_dfu() { dfu-util -l 2>/dev/null | grep -q "0483:df11"; }

if ! in_dfu; then
  if [ -e "$PORT" ]; then
    echo "Asking firmware on $PORT to enter the bootloader..."
    "$PY" -I -c "import serial,time; s=serial.Serial('$PORT',115200); s.dtr=True; time.sleep(0.3); s.write(b'DFU!'); time.sleep(0.3)" || true
  fi
  for _ in $(seq 50); do in_dfu && break; sleep 0.1; done
fi
in_dfu || { echo "No DFU device: hold BOOT and plug in USB."; exit 1; }

out=$(dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D "$BIN" 2>&1)
echo "$out"
# The ROM resets into the new firmware before answering the final status
# request, so dfu-util reports an error even when the download succeeded.
grep -q "File downloaded successfully" <<<"$out" && { echo "Flash OK"; exit 0; }
exit 1
