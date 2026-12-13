#!/usr/bin/env bash
# Fetch third-party sources into third_party/ at pinned versions.
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p third_party

fetch() {  # name url tag
  local dir="third_party/$1"
  if [ -d "$dir" ]; then echo "$1: already present"; return; fi
  git clone --depth 1 --branch "$3" "$2" "$dir"
}

fetch cmsis_core      https://github.com/STMicroelectronics/cmsis-core.git      v5.9.0_20250520
fetch cmsis_device_h7 https://github.com/STMicroelectronics/cmsis-device-h7.git v1.10.8
fetch tinyusb         https://github.com/hathach/tinyusb.git                    0.21.0

# FatFs (elm-chan.org, BSD-style licence) ships as a zip: pinned by checksum. Its own ffconf.h is
# removed so that src/storage/ffconf.h is the one used.
if [ -d third_party/fatfs ]; then
  echo "fatfs: already present"
else
  zip=third_party/ff15.zip
  curl -sSfL -o "$zip" http://elm-chan.org/fsw/ff/arc/ff15.zip
  sum=$( { command -v sha256sum >/dev/null && sha256sum "$zip" || shasum -a 256 "$zip"; } | cut -d' ' -f1)
  [ "$sum" = "e0d76654d877e6c74be5ea3c395808794d495169514e98cbf6046168b8f4f070" ] || { echo "fatfs: checksum mismatch ($sum)"; rm "$zip"; exit 1; }
  mkdir third_party/fatfs
  unzip -q "$zip" -d third_party/fatfs
  rm "$zip" third_party/fatfs/source/ffconf.h
fi
