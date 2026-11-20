"""Dashboard-side Code 39 timing fits. No dependencies and no robot commands.

Fit all A-Z templates in both directions directly to durations, rather than
thresholding each run first. Error is RMS / fitted narrow width, NOT probability.
Reversed letters can be identical to other letters: retain both candidates.
"""
import math
from collections import deque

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
MAX_ERROR = 0.35


def _solve(matrix, vector):
    rows = [list(map(float, row)) + [float(v)] for row, v in zip(matrix, vector)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda i: abs(rows[i][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        if abs(rows[col][col]) < 1e-9:
            return None
        scale = rows[col][col]
        rows[col] = [v / scale for v in rows[col]]
        for i in range(3):
            if i != col:
                scale = rows[i][col]
                rows[i] = [a - scale * b for a, b in zip(rows[i], rows[col])]
    return [row[3] for row in rows]


def rank_runs(runs, framed=False):
    """runs are (black, microseconds), in acquisition order. Rank possible A-Z."""
    count = 29 if framed else 9   # * + gap + letter + gap + *
    if len(runs) != count or any(b != (i % 2 == 0) for i, (b, _) in enumerate(runs)):
        return []
    if any(not math.isfinite(us) or us <= 0 for _, us in runs):
        return []
    candidates = []
    for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
        bits = PATTERNS[ch]
        if framed:
            bits = PATTERNS["*"] + [0] + bits + [0] + PATTERNS["*"]
        for direction in ("forward", "backward"):
            template = bits if direction == "forward" else bits[::-1]
            # measured = narrow OR wide + signed optical edge bias.
            design = [[1 - bit, bit, 1 if black else -1]
                      for bit, (black, _) in zip(template, runs)]
            matrix = [[sum(row[i] * row[j] for row in design) for j in range(3)]
                      for i in range(3)]
            vector = [sum(row[i] * us for row, (_, us) in zip(design, runs))
                      for i in range(3)]
            fit = _solve(matrix, vector)
            if fit is None:
                continue
            narrow, wide, bias = fit
            if narrow <= 0 or not 1.7 <= wide / narrow <= 4 or abs(bias) > narrow / 2:
                continue
            error = math.sqrt(sum((us - sum(a * b for a, b in zip(row, fit))) ** 2
                                  for row, (_, us) in zip(design, runs)) / count) / narrow
            if error > MAX_ERROR:
                continue
            candidates.append({"char": ch, "direction": direction, "error": round(error, 4),
                               "narrow_us": round(narrow), "wide_us": round(wide),
                               "bias_us": round(bias)})
    return sorted(candidates, key=lambda c: (c["error"], c["char"], c["direction"]))[:5]


def _uint(value):
    return type(value) is int and 0 <= value <= 0xffffffff


class BarcodeTracker:
    """Reassemble a bounded ring; never decode across missing/invalid batches."""

    def __init__(self):
        self.runs = deque(maxlen=384)
        self.stream = self.expected = self.dropped = None
        self.last_packet = None
        self.candidates = []
        self.framed = None
        self.notice = "Waiting for nine completed alternating runs."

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
            self.candidates, self.framed = [], None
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
            self.candidates, self.framed = [], None
        self.notice = ("Capture/transport gap: timing history reset." if discontinuity else
                       "Guesses only. Equal fits in opposite directions are ambiguous.")
        self.stream, self.dropped = packet["stream"], packet["dropped"]
        self.expected = (packet["seq"] + len(widths)) & 0xffffffff
        self.last_packet = dict(packet, us=list(widths))
        for i, run in enumerate(incoming):
            self.runs.append(run)
            if not run[0]:
                continue
            history = list(self.runs)
            if len(history) >= 9:
                self.candidates = rank_runs(history[-9:])
            if len(history) >= 29:
                framed = rank_runs(history[-29:], framed=True)
                if framed:
                    self.framed = {"seq": (packet["seq"] + i) & 0xffffffff,
                                   "candidates": framed}
        return self.snapshot()

    def snapshot(self):
        return {"runs": list(self.runs), "stream": self.stream, "next": self.expected,
                "dropped": self.dropped, "candidates": self.candidates,
                "framed": self.framed, "notice": self.notice}
