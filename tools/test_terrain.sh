#!/usr/bin/env bash
# Run the portable terrain tests, without the board or Arm toolchain.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/terrain-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    -I"$root/app_program/subsystem4" \
    "$root/testing/subsystem4/test_terrain.c" \
    "$root/app_program/subsystem4/terrain.c" \
    "$root/testing/subsystem4/terrain_io_fake.c" \
    -lm -o "$work/test_terrain"
"$work/test_terrain"
