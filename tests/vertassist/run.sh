#!/usr/bin/env bash
# Height help (src/estimation/vert_assist.c) around a vertical model. No hardware needed.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; root="$here/../.."
out="$(mktemp -d)"; trap 'rm -rf "$out"' EXIT
cc -std=c11 -Wall -Wextra -O2 -I "$root/src" "$here/test_vert_assist.c" "$root/src/estimation/vert_assist.c" -lm -o "$out/test"
"$out/test"
