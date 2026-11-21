#!/usr/bin/env bash
# Host-only tests for stop/start policy, ultrasonic capture and line classification.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/robot-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
bash "$root/tools/test_barcode.sh"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DROBOT_JUNCTION_STOP_ONLY=1 -DROBOT_STRAIGHT_TEST=0 -DROBOT_ULTRASONIC_STOP_ENABLE=1 \
    "$root/testing/integration/test_robot_control.c" \
    "$root/app_program/robot_control.c" -o "$work/test_robot"
"$work/test_robot"
# Cover the configured normal build and the U-turn fallback's second wiggle arc.
for flags in '' '-DROBOT_JUNCTION_DEFAULT_ACTION=ROUTE_AROUND'; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" ${flags:+"$flags"} \
        -DROBOT_BARCODE_ROUTE_ENABLE=1 -DROBOT_ENCODER_FEEDBACK_ENABLE=1 \
        -DROBOT_STRAIGHT_TEST=0 -DROBOT_ULTRASONIC_STOP_ENABLE=1 \
        "$root/testing/integration/test_junction_route.c" \
        "$root/app_program/robot_control.c" -o "$work/test_junction_route"
    "$work/test_junction_route"
done
for direction in 1 2 3; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
        -DROBOT_JUNCTION_STOP_ONLY=0 -DAPP_IR_JUNCTION="$direction" "$root/testing/integration/test_ir_junction.c" \
        "$root/app_program/robot_control.c" -o "$work/test_ir_junction"
    "$work/test_ir_junction"
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" -I"$root/testing/host" \
    -DROBOT_JUNCTION_STOP_ONLY=0 -DAPP_JUNCTION_TEST=1 "$root/testing/integration/test_manual_junction.c" \
    "$root/app_program/robot_control.c" -o "$work/test_manual_junction"
"$work/test_manual_junction"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
    -DAPP_JUNCTION_TEST=1 "$root/testing/integration/test_mqtt_budget.c" \
    "$root/app_program/runtime_stats.c" -o "$work/test_junction_mqtt"
"$work/test_junction_mqtt"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_junction.py"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_line_classify.c" \
    "$root/app_program/robot_control.c" -o "$work/test_line_classify"
"$work/test_line_classify"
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
    for smp in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
            -I"$root/testing/host" -DTK_SUPPORT_SMP="$smp" \
            -DROBOT_STRAIGHT_TEST=0 -DROBOT_ULTRASONIC_STOP_ENABLE="$ultrasonic_stop" \
            "$root/testing/integration/test_sensor_stop.c" \
            "$root/app_program/robot_control.c" -o "$work/test_sensor_stop"
        "$work/test_sensor_stop"
    done
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem5/test_echo_capture.c" -o "$work/test_echo"
"$work/test_echo"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem5/test_obstacle_decision.c" -o "$work/test_obstacle_decision"
"$work/test_obstacle_decision"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DROBOT_STRAIGHT_TEST=0 \
    "$root/testing/subsystem2/test_obstacle_bypass.c" -o "$work/test_obstacle_bypass"
"$work/test_obstacle_bypass"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    -DROBOT_STRAIGHT_TEST=1 \
    "$root/testing/integration/test_straight_control.c" \
    "$root/app_program/robot_control.c" -o "$work/test_straight"
"$work/test_straight"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_decode.c" -o "$work/test_encoder"
"$work/test_encoder"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -DENCODER_GLITCH_LIMIT=0 \
    "$root/testing/subsystem2/test_encoder_integration.c" -o "$work/test_encoder_integration"
"$work/test_encoder_integration"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_glitch_filter.c" -o "$work/test_encoder_glitch_filter"
"$work/test_encoder_glitch_filter"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_power_test_policy.c" -o "$work/test_encoder_power_policy"
"$work/test_encoder_power_policy"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_snapshot_retry.c" -o "$work/test_encoder_snapshot_retry"
"$work/test_encoder_snapshot_retry"

for auto_recovery in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
        -DROBOT_AUTO_RECOVERY_ENABLE="$auto_recovery" \
        "$root/testing/subsystem2/test_fault_restart.c" -o "$work/test_fault_restart"
    "$work/test_fault_restart"
done

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_motion_test.c" \
    "$root/app_program/subsystem2/motion_test.c" -o "$work/test_motion"
"$work/test_motion"

"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/subsystem2/test_encoder_motor_control.c" \
    "$root/app_program/subsystem2/encoder_motor_control.c" -o "$work/test_encoder_motor"
"$work/test_encoder_motor"

# Real motor task: encoder bypass must preserve unrelated stops and TEST inhibit.
for feedback in 0 1; do
    for app_test in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
            -DAPP_TEST="$app_test" -DROBOT_ENCODER_FEEDBACK_ENABLE="$feedback" \
            "$root/testing/subsystem2/test_motor_encoder_bypass.c" \
            "$root/app_program/subsystem2/encoder_motor_control.c" \
            "$root/app_program/robot_control.c" "$root/app_program/runtime_stats.c" \
            -o "$work/test_motor_encoder_bypass"
        "$work/test_motor_encoder_bypass"
    done
done

# Lightweight telemetry: real producers/consumers with nonblocking kernel stubs.
for test in telemetry_pipeline diagnostics mqtt_budget; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
        "$root/testing/integration/test_${test}.c" \
        "$root/app_program/runtime_stats.c" -o "$work/test_${test}"
    "$work/test_${test}"
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -Wno-pointer-to-int-cast \
    -DTM_CONSOLE_USB_CDC=1 -DTM_CONSOLE_UART=0 \
    -I"$root/testing/host" -I"$root/config" \
    "$root/testing/integration/test_console_record.c" -o "$work/test_console_record"
"$work/test_console_record"
for test in usb_ring usb_irq; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
        -DTM_CONSOLE_USB_CDC=1 -I"$root/testing/host" \
        "$root/testing/integration/test_${test}.c" -o "$work/test_${test}"
    "$work/test_${test}"
done
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror \
    "$root/testing/integration/test_barcode_thresholds.c" -o "$work/test_barcode_thresholds"
"$work/test_barcode_thresholds"

# tm_sprintf has no length limit: prove the worst-case status JSON fits.
python3 - "$root" <<'PY'
import json, re, sys
root = sys.argv[1]
src = open(f"{root}/app_program/subsystem1/telemetry.c").read()
hdr = open(f"{root}/app_program/subsystem1/telemetry_net.h").read()
block = re.search(r'static int prepare_status_json.*?return tm_sprintf\(\(UB\*\)buf,\s*\(const UB\*\)\s*((?:"(?:[^"\\]|\\.)*"\s*)+),', src, re.S).group(1)
# Include the final format literal ending in a comma, not only quote-newline lines.
fmt = ''.join(re.findall(r'"((?:[^"\\]|\\.)*)"', block)).replace('\\"', '"')
rendered = re.sub(r'%d', '-2147483648', re.sub(r'%u', '4294967295', fmt))
json.loads(rendered)  # a truncated format-block match must not count as a proof
worst = len(rendered) + 1
limit = int(re.search(r'#define TELEM_JSON_MAX (\d+)', hdr).group(1))
assert worst <= limit, f"status JSON worst case {worst} > TELEM_JSON_MAX {limit}"
print(f"Telemetry JSON bound OK ({worst} <= {limit} bytes).")
event = re.search(r'static int prepare_event_json.*?return tm_sprintf.*?\(const UB\*\)"((?:[^"\\]|\\.)*)",', src, re.S).group(1)
event = event.replace('\\"', '"')
event_worst = len(re.sub(r'%s', 'xxxxxxxx', re.sub(r'%d', '-2147483648', re.sub(r'%u', '4294967295', event)))) + 1
event_limit = int(re.search(r'#define TELEM_EVENT_JSON_MAX (\d+)', hdr).group(1))
assert event_worst <= event_limit, f"event JSON {event_worst} > {event_limit}"
print(f"Event JSON bound OK ({event_worst} <= {event_limit} bytes).")
PY
bash "$root/tools/test_terrain.sh"
