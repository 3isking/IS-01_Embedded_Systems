"""Raw GP28 threshold timings (robot/IS01/barcode/raw), for display only.

The robot decodes barcodes itself (app_program/subsystem3/barcode_decode.h)
and publishes what it read on robot/IS01/barcode/decoder (barcode_decoder.py).
This module only reassembles the black/white run durations the firmware's
fixed thresholds produce, so they can be compared with the robot's bars. No
letters are guessed here and nothing is sent to the robot.
"""
from collections import deque

# Code 39 element patterns (9 elements, bar first, 1 = wide). Used to print
# route cards (route_cards.py) and by the demo's pretend robot.
_ALPHABET = "QGNTDJ7%40LSBIPF296-+X*/$V ZKRAHOE185MC3U.YW"
_PATTERNS = (
    0x007, 0x00d, 0x013, 0x016, 0x019, 0x01c, 0x025, 0x02a, 0x031, 0x034,
    0x043, 0x046, 0x049, 0x04c, 0x052, 0x058, 0x061, 0x064, 0x070, 0x085,
    0x08a, 0x091, 0x094, 0x0a2, 0x0a8, 0x0c1, 0x0c4, 0x0d0, 0x103, 0x106,
    0x109, 0x10c, 0x112, 0x118, 0x121, 0x124, 0x130, 0x142, 0x148, 0x160,
    0x181, 0x184, 0x190, 0x1c0,
)
CODE39_PATTERNS = {ch: [(p >> (8 - i)) & 1 for i in range(9)]
                   for ch, p in zip(_ALPHABET, _PATTERNS)}
PATTERNS = {ch: bits for ch, bits in CODE39_PATTERNS.items() if ch.isupper() or ch == "*"}


def _uint(value):
    return type(value) is int and 0 <= value <= 0xffffffff


class RunTracker:
    """Reassemble a bounded ring of runs; never join across missing batches."""

    def __init__(self):
        self.runs = deque(maxlen=384)
        self.stream = self.expected = self.dropped = None
        self.last_packet = None
        self.notice = "Waiting for raw timing telemetry."

    def feed(self, packet):
        try:
            if not isinstance(packet, dict) or packet.get("v") != 1:
                raise ValueError("unsupported raw timing schema")
            widths = packet["us"]
            if (not isinstance(widths, list) or not 1 <= len(widths) <= 12 or
                    any(not _uint(us) or us == 0 for us in widths) or
                    any(not _uint(packet[k]) for k in ("stream", "seq", "dropped", "t_us", "black")) or
                    packet["black"] >= (1 << len(widths))):
                raise ValueError("invalid raw timing batch")
            incoming = [(bool(packet["black"] & (1 << i)), us) for i, us in enumerate(widths)]
            if any(a[0] == b[0] for a, b in zip(incoming, incoming[1:])):
                raise ValueError("non-alternating raw timing batch")
        except (KeyError, TypeError, ValueError) as error:
            self.runs.clear()
            self.expected = self.last_packet = None
            self.notice = str(error)
            return self.snapshot()

        if packet == self.last_packet:
            return self.snapshot()  # duplicate delivery must not duplicate runs
        discontinuity = (self.expected is not None and
                         (packet["seq"] != self.expected or packet["stream"] != self.stream or
                          packet["dropped"] != self.dropped or
                          (self.runs and self.runs[-1][0] == incoming[0][0])))
        if discontinuity:
            self.runs.clear()
        self.notice = ("Capture/transport gap: timing history reset." if discontinuity else
                       "Fixed-threshold timings, for comparison with the robot's own bars.")
        self.stream, self.dropped = packet["stream"], packet["dropped"]
        self.expected = (packet["seq"] + len(widths)) & 0xffffffff
        self.last_packet = dict(packet, us=list(widths))
        self.runs.extend(incoming)
        return self.snapshot()

    def snapshot(self):
        return {"runs": list(self.runs), "stream": self.stream, "next": self.expected,
                "dropped": self.dropped, "notice": self.notice}
