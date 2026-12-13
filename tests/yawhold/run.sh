#!/usr/bin/env bash
# Heading hold of src/controller.c against a simple yaw model. No hardware needed.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$here/../.."
out="$(mktemp -d)"; trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -O2 -I "$root/src" "$here/test_yawhold.c" "$root/src/controller.c" -lm -o "$out/test"
"$out/test"
