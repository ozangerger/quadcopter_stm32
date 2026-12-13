#!/usr/bin/env bash
# PC test of the two-IMU health checks and fallback, and of the level calibration over both.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
# -iquote for src: its time.h must not hide the system <time.h>.
gcc -std=gnu11 -g -Wall -Wextra -fsanitize=address,undefined \
    -iquote "$root/src" -I "$root/tests/imufusion/stub" -o "$work/test" \
    "$root/tests/imufusion/test_imu_fusion.c" "$root/src/estimation/imu_fusion.c" \
    "$root/src/cal_manager.c" "$root/src/estimation/gyro_cal.c" -lm
"$work/test"
