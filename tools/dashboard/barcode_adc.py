"""Raw GP28 ADC trace (robot/IS01/barcode/adc), for display only.

The robot decodes barcodes itself (app_program/subsystem3/barcode_decode.h)
and publishes its bars and frames on robot/IS01/barcode/decoder (see
barcode_decoder.py). Nothing here finds bars, fits letters or talks to the
robot: this module reassembles the raw samples into a trace to look at,
normalised with the robot's own GP28 calibration (0 white, 1 black, the same
scale as the decoder's bar peaks), and keeps each sample's wheel position so
the robot's bars, reported in wheel positions, can be drawn on the trace.

Version 2 packets carry the wheel-encoder position (left + right counts) of
every sample; version 1 packets do not, and then the robot's bars cannot be
placed on the trace.
"""
import math
from collections import deque

MAX_SAMPLES = 4096          # about 16 s at 250 Hz
MAX_GAP_US = 100_000        # a larger jump between batches starts a new trace
PLOT_BUCKETS = 400
FIRMWARE_LEVELS = (0.55, 0.50)  # ROBOT_BARCODE_BLACK/WHITE_LEVEL: the raw timing stream
# Position = left + right encoder counts. motor_config.h: 63 mm wheels, 2900
# counts per revolution.
UM_PER_POS = math.pi * 63_000 / (2 * 2900)     # ~34 um of travel per unit
_HEX = set("0123456789abcdefABCDEF")


def _uint(value, top=0xffffffff):
    return type(value) is int and 0 <= value <= top


def _hex_list(text, width, count):
    if not isinstance(text, str) or len(text) != width * count or not set(text) <= _HEX:
        raise ValueError("invalid raw ADC batch")
    return [int(text[i:i + width], 16) for i in range(0, len(text), width)]


def parse(packet):
    """Validate one robot/IS01/barcode/adc packet. Returns (raw values, tick
    steps, position steps or None). Version 1 has no positions."""
    if not isinstance(packet, dict) or packet.get("v") not in (1, 2):
        raise ValueError("unsupported raw ADC schema")
    if (any(not _uint(packet.get(k)) for k in ("stream", "seq", "dropped", "t_us")) or
            not _uint(packet.get("tick_us")) or not packet["tick_us"] or
            any(not _uint(packet.get(k), 0xffff) for k in ("w", "b"))):
        raise ValueError("invalid raw ADC batch")
    raw = packet.get("raw")
    if not isinstance(raw, str) or len(raw) % 3 or not 1 <= len(raw) // 3 <= 64:
        raise ValueError("invalid raw ADC batch")
    count = len(raw) // 3
    values = _hex_list(raw, 3, count)
    steps = _hex_list(packet.get("dt"), 2, count)
    moves = None
    if packet["v"] == 2:
        p0 = packet.get("p0")
        if type(p0) is not int or not -2 ** 31 <= p0 < 2 ** 31 or packet.get("pv") not in (0, 1):
            raise ValueError("invalid raw ADC batch")
        moves = [m - 256 if m > 127 else m for m in _hex_list(packet.get("dp"), 2, count)]
    if steps[0] or (moves and moves[0]):
        raise ValueError("invalid raw ADC batch")
    return values, steps, moves


def _percentile(sorted_values, q):
    return sorted_values[min(len(sorted_values) - 1, int(q * len(sorted_values)))]


def normalise(raws, white_cal, black_cal):
    """0 = white, 1 = black on the robot's calibration. Without a usable one,
    the commonest level is drawn as white (display only). Returns (levels,
    calibrated)."""
    contrast = black_cal - white_cal
    if abs(contrast) >= 200:
        return [(r - white_cal) / contrast for r in raws], True
    if not raws:
        return [], False
    ordered = sorted(raws)
    lo, mid, hi = _percentile(ordered, .01), _percentile(ordered, .5), _percentile(ordered, .99)
    span = max(hi - lo, 1)
    if hi - mid >= mid - lo:
        return [(r - lo) / span for r in raws], False
    return [(hi - r) / span for r in raws], False


class AdcTracker:
    """Reassemble the raw ADC trace; never join samples across a gap."""

    def __init__(self):
        self.last_packet = None
        self._reset("Waiting for raw ADC telemetry.")

    def _reset(self, notice):
        self.t, self.raw = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)
        self.pos = deque(maxlen=MAX_SAMPLES)      # encoder position, None if unknown
        self.stream = self.expected = self.dropped = self.last_us = None
        self.white_cal = self.black_cal = 0
        self.notice = notice

    def feed(self, packet):
        try:
            values, steps, moves = parse(packet)
        except (TypeError, ValueError) as error:
            self.last_packet = None
            self._reset(str(error))
            return self.snapshot()
        if packet == self.last_packet:
            return self.snapshot()    # duplicate delivery must not duplicate samples
        gap = None if self.last_us is None else (packet["t_us"] - self.last_us) & 0xffffffff
        if self.expected is not None and (
                packet["seq"] != self.expected or packet["stream"] != self.stream or
                packet["dropped"] != self.dropped or gap > MAX_GAP_US):
            self._reset("Capture/transport gap: ADC history reset.")
        else:
            self.notice = "Raw samples as the robot measured them."
        self.last_packet = packet
        self.stream, self.dropped = packet["stream"], packet["dropped"]
        self.expected = (packet["seq"] + len(values)) & 0xffffffff
        self.white_cal, self.black_cal = packet["w"], packet["b"]
        at = self.t[-1] + gap if self.t else 0
        offset = 0
        position = packet.get("p0")
        known = moves is not None and packet.get("pv") == 1
        for i, (value, step) in enumerate(zip(values, steps)):
            offset += step * packet["tick_us"]
            self.t.append(at + offset)
            self.raw.append(value)
            if known:
                position += moves[i]
            self.pos.append(position if known else None)
        self.last_us = (packet["t_us"] + offset) & 0xffffffff
        return self.snapshot()

    def locator(self):
        """A function giving the trace time (ms from the first sample) at which
        the sensor was last at a wheel position, or None if it was not there
        during the trace. None when positions are unknown. Positions are the
        firmware's int32 left + right sums, as in the decoder's bars; they
        would only wrap after ~73 km. Buckets of 64 samples keep it cheap."""
        pos, t = list(self.pos), list(self.t)
        if len(pos) < 2 or None in pos:
            return None
        buckets = []
        for s in range(0, len(pos) - 1, 64):
            e = min(s + 64, len(pos) - 1)     # segments (i - 1, i) for s < i <= e
            seg = pos[s:e + 1]
            buckets.append((s, e, min(seg), max(seg)))

        def locate(p):
            for s, e, lo, hi in reversed(buckets):
                if lo <= p <= hi:
                    for i in range(e, s, -1):
                        a, b = pos[i - 1], pos[i]
                        if min(a, b) <= p <= max(a, b):
                            f = 0.0 if a == b else (p - a) / (b - a)
                            return (t[i - 1] + f * (t[i] - t[i - 1]) - t[0]) / 1000
            return None
        return locate

    def snapshot(self, robot_bars=()):
        """Trace for the page. robot_bars: (start, end, peak, seq) from the
        robot's decoder, in wheel positions; drawn where the trace saw them."""
        t, raw = list(self.t), list(self.raw)
        rel, calibrated = normalise(raw, self.white_cal, self.black_cal)
        start = t[0] if t else 0
        span = (t[-1] - start) if t else 0
        plot = []
        if rel:
            # Min and max per bucket so a narrow peak never disappears.
            size = max(1, math.ceil(len(rel) / PLOT_BUCKETS))
            for k in range(0, len(rel), size):
                chunk = range(k, min(k + size, len(rel)))
                lo, hi = min(chunk, key=rel.__getitem__), max(chunk, key=rel.__getitem__)
                for i in sorted({lo, hi}):
                    plot.append([round((t[i] - start) / 1000, 1), round(rel[i], 3)])
        bars, locate = [], self.locator()
        for bar_start, bar_end, peak, seq in (robot_bars if locate else ()):
            a, b = locate(bar_start), locate(bar_end)
            if a is not None and b is not None and b > a:
                bars.append([round(a, 1), round(b, 1), peak, seq,
                             round((bar_end - bar_start) * UM_PER_POS)])
        positions = [p for p in self.pos if p is not None]
        return {"stream": self.stream, "next": self.expected, "dropped": self.dropped,
                "samples": len(t), "span_ms": round(span / 1000),
                "rate_hz": round((len(t) - 1) / span * 1e6) if span else None,
                "plot": plot, "calibrated": calibrated,
                "thresholds": list(FIRMWARE_LEVELS) if calibrated else [],
                "positions": len(positions) == len(t) and bool(t),
                "moved_mm": (round((max(positions) - min(positions)) * UM_PER_POS / 1000)
                             if len(positions) == len(t) and positions else None),
                "bars": bars, "notice": self.notice}


# ----------------------------------------- synthetic scans (demo robot, tests)

def scan_edges(bits, narrow, wide, quiet):
    """Bar (start, end) pairs of a Code 39 element pattern after `quiet`
    units of white; bits alternate bar/space from a bar. Returns (edges, end)."""
    edges, x = [], quiet
    for i, bit in enumerate(bits):
        width = wide if bit else narrow
        if i % 2 == 0:
            edges.append((x, x + width))
        x += width
    return edges, x + quiet


def stop_go_scan(bits, rng, narrow=38, wide=96, sigma=26, quiet=1200, speed=2.7,
                 pauses=True):
    """A sensor crossing a Code 39 pattern in encoder units (left + right
    counts, ~34 um each) the way the robot does at low duty: 4 ms samples,
    moving in spurts at varying speed with pauses of 40-120 ms between them.
    Narrow bars blur to ~0.53 of black. Returns (levels, integer positions,
    bar edges)."""
    edges, end = scan_edges(bits, narrow, wide, quiet)
    phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))
    levels, positions, p, still, moving, v = [], [], 0.0, 0, 0, speed
    while p < end:
        levels.append(sum(phi((b - p) / sigma) - phi((a - p) / sigma) for a, b in edges))
        positions.append(round(p))
        if still:
            still -= 1
            continue
        p += v
        moving -= 1
        if moving <= 0:
            moving, v = rng.randint(20, 75), speed * rng.uniform(0.6, 1.5)
            if pauses:
                still = rng.randint(10, 30)
    return levels, positions, edges


def packets_from_levels(levels, rng, stream=0, seq=0, t_us=0, white=210, black=3300,
                        noise=0.0, batch=40, tick_us=50, step=80, jitter=0,
                        positions=None, pos_ok=True):
    """Firmware-format ADC packets for normalised levels (demo and tests).
    With positions: version 2 packets, as the current firmware sends."""
    out = []
    for offset in range(0, len(levels), batch):
        chunk = levels[offset:offset + batch]
        raw = [min(4095, max(0, round(white + (black - white) * (v + rng.gauss(0, noise)))))
               for v in chunk]
        steps = [0] + [step + rng.randint(-jitter, jitter) for _ in chunk[1:]]
        packet = {"v": 1, "stream": stream, "seq": (seq + offset) & 0xffffffff,
                  "dropped": 0, "t_us": t_us & 0xffffffff, "tick_us": tick_us,
                  "w": white, "b": black,
                  "raw": "".join(f"{v:03x}" for v in raw),
                  "dt": "".join(f"{s:02x}" for s in steps)}
        if positions is not None:
            here = positions[offset:offset + batch]
            moves = [0] + [b - a for a, b in zip(here, here[1:])]
            assert all(-128 <= m <= 127 for m in moves)
            packet.update(v=2, p0=here[0], pv=1 if pos_ok else 0,
                          dp="".join(f"{m & 0xff:02x}" for m in moves))
        out.append(packet)
        t_us += sum(steps) * tick_us + step * tick_us
    return out
