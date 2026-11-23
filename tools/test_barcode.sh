#!/usr/bin/env bash
# On-robot decoding -> prepared MQTT (decoder, raw timings, raw ADC) -> dashboard display.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/barcode-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_barcode_small_card.c" -o "$work/test_barcode_small_card"
"$work/test_barcode_small_card"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_barcode_decode.c" -lm -o "$work/test_barcode_decode"
"$work/test_barcode_decode"
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/barcode_replay.c" -o "$work/barcode_replay"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/tools/replay_barcode_capture.py" \
    "$root/testing/integration/fixtures/b_card_capture.json" "$work/barcode_replay" --check-b
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" -I"$root/app_program" \
    "$root/testing/integration/test_diagnostics.c" -o "$work/test_diagnostics"
"$work/test_diagnostics"
for test in barcode_capture barcode_adc telemetry_pipeline mqtt_budget; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
        "$root/testing/integration/test_${test}.c" \
        "$root/app_program/runtime_stats.c" -o "$work/test_${test}"
    "$work/test_${test}"
done
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_barcode.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_barcode_adc.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_decoder.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_routes.py"
