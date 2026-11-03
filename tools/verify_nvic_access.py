#!/usr/bin/env python3
"""Check the built ARM code, not just host MMIO mocks, for NVIC access width.

Usage: python3 tools/verify_nvic_access.py build_make/<firmware>.elf
The three routines below must use word-only MMIO; byte/halfword accesses to
ARMv6-M NVIC priorities are unsupported even though fields are eight bits wide.
"""
import argparse
import os
import re
import subprocess

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("elf")
parser.add_argument("--objdump", default=os.environ.get("OBJDUMP", "arm-none-eabi-objdump"))
args = parser.parse_args()
disassembly = subprocess.check_output([args.objdump, "-d", args.elf], text=True)
functions = dict(re.findall(
    r"^[0-9a-f]+ <([^>]+)>:\n(.*?)(?=^[0-9a-f]+ <|\Z)",
    disassembly, re.M | re.S))
for name in ("EnableInt_nvic", "irq_set_enabled", "app_gpio_irq_priority"):
    if name not in functions:
        raise SystemExit(f"FAIL: {name} not found in {args.elf}")
    narrow = re.search(r"\t(?:ldrb|strb|ldrh|strh)\b[^\n]*", functions[name])
    if narrow:
        raise SystemExit(f"FAIL: narrow MMIO access in {name}: {narrow.group(0).strip()}")
    if not re.search(r"\tldr\b", functions[name]):
        raise SystemExit(f"FAIL: expected word read missing in {name}")
    print(f"NVIC word-access check passed: {name}")
