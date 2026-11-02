#!/usr/bin/env bash
# Host-only tests for stop/start policy, ultrasonic capture and line classification.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/robot-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DROBOT_STRAIGHT_TEST=0 -DROBOT_ULTRASONIC_STOP_ENABLE=1 \
    "$root/testing/integration/test_robot_control.c" \
    "$root/app_program/robot_control.c" -o "$work/test_robot"
"$work/test_robot"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_barcode_sensor.c" -o "$work/test_barcode_sensor"
"$work/test_barcode_sensor"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_code39.c" -o "$work/test_code39"
"$work/test_code39"
# Keep the old 5 ms acquisition timing covered as well as the configured rate.
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DCODE39_TEST_SAMPLE_US=5000 \
    "$root/testing/integration/test_code39.c" -o "$work/test_code39_5ms"
"$work/test_code39_5ms"
for ultrasonic_stop in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
        -DROBOT_STRAIGHT_TEST=0 -DROBOT_ULTRASONIC_STOP_ENABLE="$ultrasonic_stop" \
        "$root/testing/integration/test_sensor_stop.c" \
        "$root/app_program/robot_control.c" -o "$work/test_sensor_stop"
    "$work/test_sensor_stop"
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem5/test_echo_capture.c" -o "$work/test_echo"
"$work/test_echo"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DROBOT_STRAIGHT_TEST=1 \
    "$root/testing/integration/test_straight_control.c" \
    "$root/app_program/robot_control.c" -o "$work/test_straight"
"$work/test_straight"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_decode.c" -o "$work/test_encoder"
"$work/test_encoder"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_integration.c" -o "$work/test_encoder_integration"
"$work/test_encoder_integration"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_motion_test.c" \
    "$root/app_program/subsystem2/motion_test.c" -o "$work/test_motion"
"$work/test_motion"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_motor_control.c" \
    "$root/app_program/subsystem2/encoder_motor_control.c" -o "$work/test_encoder_motor"
"$work/test_encoder_motor"

# tm_sprintf has no length limit: prove the worst-case status JSON fits.
python3 - "$root" <<'PY'
import re, sys
root = sys.argv[1]
src = open(f"{root}/app_program/subsystem1/telemetry.c").read()
hdr = open(f"{root}/app_program/subsystem1/telemetry_net.h").read()
block = re.search(r'return tm_sprintf\(\(UB\*\)buf, \(const UB\*\)\n((?:\s*".*"\n)+)', src).group(1)
fmt = ''.join(re.findall(r'"((?:[^"\\]|\\.)*)"', block)).replace('\\"', '"')
worst = len(re.sub(r'%d', '-2147483648', re.sub(r'%u', '4294967295', fmt))) + 1
limit = int(re.search(r'#define TELEM_JSON_MAX (\d+)', hdr).group(1))
assert worst <= limit, f"status JSON worst case {worst} > TELEM_JSON_MAX {limit}"
print(f"Telemetry JSON bound OK ({worst} <= {limit} bytes).")
PY
bash "$root/tools/test_terrain.sh"
