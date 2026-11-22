"""The dashboard previews the firmware's route map and prints test cards."""
import re
from pathlib import Path

from barcode import CODE39_PATTERNS

ROUTE_CONFIG = Path(__file__).resolve().parents[2] / "config" / "barcode_routes.def"
ACTION = r"(LEFT|RIGHT|AROUND|FORWARD)"
DEFAULT = re.compile(r"ROBOT_JUNCTION_DEFAULT\(\s*" + ACTION + r"\s*\)")
ENTRY = re.compile(r"ROBOT_BARCODE_ROUTE\(\s*'([A-Z])'\s*,\s*" + ACTION + r"\s*\)")


def card_modules(character):
    """Black/white modules for a forward *character*, including white margins."""
    if character not in CODE39_PATTERNS or character == "*":
        raise ValueError("Expected one Code 39 data character")
    symbols = ["".join(str(1 - i % 2) * (3 if wide else 1)
                       for i, wide in enumerate(CODE39_PATTERNS[c]))
               for c in "*" + character + "*"]
    return "0" * 12 + "0".join(symbols) + "0" * 12


def route_config(path=ROUTE_CONFIG):
    default, cards = None, {}
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        line = line.split("//", 1)[0].strip()
        if not line:
            continue
        fallback = DEFAULT.fullmatch(line)
        if fallback:
            if default is not None:
                raise ValueError(f"Line {number}: duplicate default action")
            default = fallback.group(1)
            continue
        entry = ENTRY.fullmatch(line)
        if not entry:
            raise ValueError(f"Line {number}: expected a default action or an uppercase A-Z barcode route")
        char, action = entry.groups()
        if char in cards:
            raise ValueError(f"Line {number}: duplicate character {char!r}")
        cards[char] = {"action": action, "modules": card_modules(char)}
    if default is None:
        raise ValueError("Missing ROBOT_JUNCTION_DEFAULT(ACTION)")
    return {"default": default, "cards": cards}
