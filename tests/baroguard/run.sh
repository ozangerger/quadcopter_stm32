#!/usr/bin/env bash
# PC test of the barometer step guard.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
gcc -std=gnu11 -g -Wall -Wextra -fsanitize=address,undefined -iquote "$root/src" \
    -o "$work/test" "$root/tests/baroguard/test_baro_guard.c" "$root/src/estimation/baro_guard.c" -lm
"$work/test"
