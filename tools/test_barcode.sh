#!/usr/bin/env bash
# Raw acquisition -> prepared MQTT timings -> dashboard A-Z hypotheses.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/barcode-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
for test in barcode_capture barcode_adc telemetry_pipeline mqtt_budget; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/testing/host" \
        "$root/testing/integration/test_${test}.c" \
        "$root/app_program/runtime_stats.c" -o "$work/test_${test}"
    "$work/test_${test}"
done
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_barcode.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_barcode_adc.py"
PYTHONDONTWRITEBYTECODE=1 python3 "$root/testing/integration/test_dashboard_routes.py"
