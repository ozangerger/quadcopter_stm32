#!/usr/bin/env bash
# Link-loss descent (src/failsafe.c) around a vertical model. No hardware needed.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$here/../.."
out="$(mktemp -d)"; trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -O2 -I "$root/src" "$here/test_failsafe.c" "$root/src/failsafe.c" -lm -o "$out/test"
"$out/test"
