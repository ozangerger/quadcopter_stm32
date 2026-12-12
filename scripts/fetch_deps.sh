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
