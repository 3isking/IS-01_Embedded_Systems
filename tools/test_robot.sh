#!/usr/bin/env bash
# Host-only tests for integrated stop/start policy and line classification.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
work="$(mktemp -d "${TMPDIR:-/tmp}/robot-tests.XXXXXX")"
trap 'rm -rf "$work"' EXIT
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -I"$root/app_program" \
    "$root/testing/integration/test_robot_control.c" \
    "$root/app_program/robot_control.c" -o "$work/test_robot"
"$work/test_robot"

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
