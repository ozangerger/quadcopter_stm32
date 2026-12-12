#!/usr/bin/env bash
# Flash build/fw.bin over USB DFU.
# If our firmware is running, asks it to reboot into the ROM bootloader first;
# otherwise hold BOOT while plugging in USB before running this.
set -uo pipefail
BIN="${1:-$(dirname "$0")/../build/fw.bin}"
PORT="${PORT:-/dev/ttyACM0}"

if ! lsusb -d 0483:df11 >/dev/null 2>&1; then
  if [ -e "$PORT" ]; then
    echo "Asking firmware on $PORT to enter the bootloader..."
    python3 -I -c "import serial,time; s=serial.Serial('$PORT',115200); s.dtr=True; time.sleep(0.3); s.write(b'DFU!'); time.sleep(0.3)" || true
  fi
  for _ in $(seq 50); do lsusb -d 0483:df11 >/dev/null 2>&1 && break; sleep 0.1; done
fi
lsusb -d 0483:df11 >/dev/null 2>&1 || { echo "No DFU device: hold BOOT and plug in USB."; exit 1; }

out=$(dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D "$BIN" 2>&1)
echo "$out"
# The ROM resets into the new firmware before answering the final status
# request, so dfu-util reports an error even when the download succeeded.
grep -q "File downloaded successfully" <<<"$out" && { echo "Flash OK"; exit 0; }
exit 1
