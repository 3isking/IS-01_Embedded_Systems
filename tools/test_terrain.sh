#!/usr/bin/env bash
# Run the portable terrain tests, without the board or Arm toolchain.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/terrain-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
# Exercise unset calibration, a known 10-degree reference, and a small
# 1.25-degree reference (also covers height byte-range overflow).
for reference in 0 1000 125; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
        -DTERRAIN_CALIBRATION_TILT_CDEG="$reference" -DTERRAIN_USE_PRESET_BASELINE=0 \
        -DTERRAIN_SECOND_CALIBRATION_TILT_CDEG=0 \
        -I"$root/app_program/subsystem4" \
        "$root/testing/subsystem4/test_terrain.c" \
        "$root/app_program/subsystem4/terrain.c" \
        -lm -o "$work/test_terrain"
    "$work/test_terrain"
done

# Exercise the actual production calibration, without overriding its defaults.
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    -I"$root/app_program/subsystem4" \
    "$root/testing/subsystem4/test_terrain_calibration.c" \
    "$root/app_program/subsystem4/terrain.c" \
    -lm -o "$work/test_terrain_calibration"
"$work/test_terrain_calibration"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    -I"$root/app_program/subsystem4" \
    "$root/testing/subsystem4/test_ramp_report.c" \
    "$root/app_program/subsystem4/terrain.c" \
    -lm -o "$work/test_ramp_report"
"$work/test_ramp_report"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    -I"$root/include" -I"$root/config" \
    "$root/testing/subsystem4/test_lsm303d.c" -lm -o "$work/test_lsm303d"
"$work/test_lsm303d"
