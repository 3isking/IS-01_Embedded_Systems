"""Bar detection from raw GP28 ADC samples, on the laptop. No robot commands.

The firmware's fixed black/white thresholds miss narrow bars: the IR spot is
wider than a narrow bar, so the sensor only ever sees one as a partial dip in
reflectance (in captures, about 55% of full black). Here every bar is a local
darkness peak, however weak:

1. normalise (0 = white, 1 = black); the robot's calibration gives polarity,
   the trace itself gives the white and full-black references;
2. find alternating peaks and valleys that differ by at least `swing`
   (hysteresis on the change, not on an absolute level), set from the noise;
3. each bar is measured between its edges: where the trace crosses halfway
   between the bar's own peak and the valley on each side. A faint bar keeps
   its full width (an area-based width shrank it to a hairline);
4. each space = from one bar's falling edge to the next bar's rising edge.

Every window is then fitted two ways, and the candidates merged by error:
- rank_runs (barcode.py): A-Z templates fitted to the edge widths, with a
  signed edge bias, as for the firmware's threshold timings;
- rank_bars: for scans where narrow bars only peak at ~10-40% of a wide bar,
  wide/narrow comes from peak height (the template's wide bars must all be at
  least PEAK_RATIO times taller than its narrow ones) and the templates are
  fitted to centre-to-centre distances. Guesses only.

Version 2 packets also carry the wheel-encoder position of every sample. At
low duty the robot moves stop-go: a pause of ~80 ms over a bar or a space
stretches it in time and broke the fits on a real E. The trace is therefore
also resampled onto a uniform distance grid (a pause collapses to one point)
and decoded there. Both decodes run: with the wheels lifted or the paper moved
by hand the encoders say nothing about the paper, and time is all there is.
"""
import math
import time
from collections import deque

from barcode import PATTERNS, rank_runs

MAX_SAMPLES = 4096          # about 16 s at 250 Hz
MAX_GAP_US = 100_000        # a larger jump between batches starts a new trace
SWING_MIN, SWING_MAX = 0.04, 0.15   # peak/valley hysteresis, normalised units
SMOOTH_PASSES = 3           # [1 2 1]/4 passes: 7-tap binomial at 4 ms per sample
MIN_CONTRAST = 0.25         # full black must be >= 25% of calibrated contrast:
                            # paper texture alone is not a barcode
PEAK_MIN = 0.05             # a bar must reach 5% of full black (was 0.2): on the
                            # robot, narrow bars peak at only ~8-15% while white-
                            # margin noise bumps stay at 2-3% ...
VALLEY_MAX = 0.75           # ... and a space must lighten to 75% or less
PEAK_RATIO = 1.3            # wide bars' peaks >= 1.3x every narrow peak in the
                            # letter (robot: ~0.63 vs <= ~0.35 of full black)
MAX_ERROR = 0.5             # centre-gap fit, RMS / narrow (width fits: 0.35).
                            # Peaks already fix the bar pattern; one encoder
                            # glitch between two bars costs ~0.33 on its own
PLOT_BUCKETS = 400
FIRMWARE_LEVELS = (0.55, 0.50)  # ROBOT_BARCODE_BLACK/WHITE_LEVEL, for comparison only
# Position = left + right encoder counts. motor_config.h: 63 mm wheels, 2900
# counts per revolution. Only for showing millimetres: the fits are scale-free.
UM_PER_POS = math.pi * 63_000 / (2 * 2900)     # ~34 um of travel per unit
GRID_POS = 3                # distance grid, ~0.1 mm per cell
MAX_CELLS = 8192            # coarser grid if the robot covered more ground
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


def _resample(positions, values):
    """Average samples onto a uniform distance grid; fill cells the robot
    crossed between samples by linear interpolation. Returns (um, values)."""
    lo, hi = min(positions), max(positions)
    step = max(GRID_POS, (hi - lo) / MAX_CELLS)
    n = int(round((hi - lo) / step)) + 1
    sums, counts = [0.0] * n, [0] * n
    for p, v in zip(positions, values):
        k = int(round((p - lo) / step))
        sums[k] += v
        counts[k] += 1
    out = [sums[k] / counts[k] if counts[k] else None for k in range(n)]
    filled = [k for k in range(n) if counts[k]]
    for a, b in zip(filled, filled[1:]):
        for k in range(a + 1, b):
            out[k] = out[a] + (out[b] - out[a]) * (k - a) / (b - a)
    return [(lo + k * step) * UM_PER_POS for k in range(n)], out


def _percentile(sorted_values, q):
    return sorted_values[min(len(sorted_values) - 1, int(q * len(sorted_values)))]


def _normalise(raws, white_cal, black_cal):
    """0 = white, 1 = black. Calibration gives polarity and scale; without a
    usable one, the commonest level is taken as white."""
    contrast = black_cal - white_cal
    if abs(contrast) >= 200:
        return [(r - white_cal) / contrast for r in raws]
    ordered = sorted(raws)
    lo, mid, hi = _percentile(ordered, .01), _percentile(ordered, .5), _percentile(ordered, .99)
    span = max(hi - lo, 1)
    if hi - mid >= mid - lo:
        return [(r - lo) / span for r in raws]
    return [(hi - r) / span for r in raws]


def _zigzag(y, swing):
    """Alternating [index, is_peak] extrema; plus the unconfirmed last one."""
    marks, lo, hi, cand, rising = [], 0, 0, 0, None
    for i in range(1, len(y)):
        v = y[i]
        if rising is None:
            lo = i if v < y[lo] else lo
            hi = i if v > y[hi] else hi
            if v - y[lo] >= swing:
                marks.append([lo, False])
                rising, cand = True, i
            elif y[hi] - v >= swing:
                marks.append([hi, True])
                rising, cand = False, i
        elif rising:
            if v > y[cand]:
                cand = i
            elif y[cand] - v >= swing:
                marks.append([cand, True])
                rising, cand = False, i
        else:
            if v < y[cand]:
                cand = i
            elif v - y[cand] >= swing:
                marks.append([cand, False])
                rising, cand = True, i
    return marks, cand, rising


def _merge_weak(marks, rel):
    """Drop peaks too faint to be bars and dips too shallow to be spaces,
    with the neighbour that makes the sequence alternate again."""
    changed = True
    while changed:
        changed = False
        for j in range(1, len(marks) - 1):
            i, peak = marks[j]
            left, right = rel[marks[j - 1][0]], rel[marks[j + 1][0]]
            if peak and rel[i] < PEAK_MIN:
                drop = j - 1 if left > right else j + 1      # the shallower valley
            elif not peak and rel[i] > VALLEY_MAX:
                drop = j - 1 if left < right else j + 1      # the fainter peak
            else:
                continue
            del marks[max(j, drop)], marks[min(j, drop)]
            changed = True
            break
    return marks


def rank_bars(bars, framed=False):
    """Rank A-Z from 5 bars (15 for *LETTER*), in acquisition order. Peak
    heights say which bars are wide; centre distances fit narrow and wide.
    Error is RMS / fitted narrow width, NOT probability."""
    count = 15 if framed else 5
    if len(bars) != count:
        return []
    peaks = [b["peak"] for b in bars]
    gaps = [b["centre"] - a["centre"] for a, b in zip(bars, bars[1:])]
    if any(not math.isfinite(g) or g <= 0 for g in gaps):
        return []
    candidates = []
    for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
        bits = PATTERNS[ch]
        if framed:
            bits = PATTERNS["*"] + [0] + bits + [0] + PATTERNS["*"]
        for direction in ("forward", "backward"):
            t = bits if direction == "forward" else bits[::-1]
            wide = t[0::2]
            tall = min(p for p, w in zip(peaks, wide) if w)
            short = max(p for p, w in zip(peaks, wide) if not w)
            if tall < PEAK_RATIO * short:
                continue
            # centre gap = half of each bar + the space between: a*narrow + b*wide
            rows = [((2 - t[i] - t[i + 2]) / 2 + 1 - t[i + 1], (t[i] + t[i + 2]) / 2 + t[i + 1])
                    for i in range(0, 2 * count - 2, 2)]
            saa = sum(a * a for a, _ in rows)
            sab = sum(a * b for a, b in rows)
            sbb = sum(b * b for _, b in rows)
            sag = sum(a * g for (a, _), g in zip(rows, gaps))
            sbg = sum(b * g for (_, b), g in zip(rows, gaps))
            det = saa * sbb - sab * sab
            if abs(det) < 1e-9:
                continue
            narrow, wide_w = (sag * sbb - sbg * sab) / det, (saa * sbg - sab * sag) / det
            if narrow <= 0 or not 1.7 <= wide_w / narrow <= 4:
                continue
            error = math.sqrt(sum((g - a * narrow - b * wide_w) ** 2
                                  for (a, b), g in zip(rows, gaps)) / len(gaps)) / narrow
            if error > MAX_ERROR:
                continue
            candidates.append({"char": ch, "direction": direction, "error": round(error, 4),
                               "narrow_us": round(narrow), "wide_us": round(wide_w),
                               "bias_us": 0})
    return sorted(candidates, key=lambda c: (c["error"], c["char"], c["direction"]))[:5]


def _rank(runs, bars, framed=False):
    """Edge-width fits and peak/centre fits of one window, best first; each
    letter and direction once, with its lower error."""
    best = {}
    for c in rank_runs(runs, framed) + rank_bars(bars, framed):
        key = (c["char"], c["direction"])
        if key not in best or c["error"] < best[key]["error"]:
            best[key] = c
    return sorted(best.values(), key=lambda c: (c["error"], c["char"], c["direction"]))[:5]


def detect(times, raws, white_cal, black_cal, swing=None):
    """times in microseconds (increasing), raw 12-bit values. Returns bars,
    alternating (black, us) runs starting and ending with a bar, and plot data."""
    out = {"bars": [], "runs": [], "white": None, "black": None, "scale": None,
           "swing": None, "rel": []}
    n = len(times)
    if n < 8:
        return out
    level = _normalise(raws, white_cal, black_cal)
    y = level
    for _ in range(SMOOTH_PASSES):   # binomial smoothing, ~5 ms: bars are >= ~50 ms
        y = [y[0]] + [(y[i - 1] + 2 * y[i] + y[i + 1]) / 4 for i in range(1, n - 1)] + [y[-1]]
    if swing is None:
        # Per-sample noise from second differences (robust to slopes), then
        # five standard deviations of that noise after smoothing.
        d2 = sorted(abs(level[i - 1] - 2 * level[i] + level[i + 1]) for i in range(1, n - 1))
        sigma = 1.4826 * d2[len(d2) // 2] / math.sqrt(6)
        gain = math.sqrt(math.comb(4 * SMOOTH_PASSES, 2 * SMOOTH_PASSES) / 16 ** SMOOTH_PASSES)
        swing = min(max(5 * gain * sigma, SWING_MIN), SWING_MAX)
    marks, cand, rising = _zigzag(y, swing)

    white = _percentile(sorted(y), .2)               # most of a scan is white
    peaks = sorted((y[i] for i, peak in marks if peak), reverse=True)[:3]
    black = peaks[len(peaks) // 2] if peaks else None  # wide bars reach full black
    usable = black is not None and black - white >= max(2 * swing, MIN_CONTRAST)
    # Without a barcode's full black, still return the trace for the plot, on
    # the calibration's scale (1 = calibrated black), so plain paper shows as
    # a flat line instead of an empty chart.
    scale = black - white if usable else 1.0
    rel = [(v - white) / scale for v in y]
    out.update(white=white, black=black, scale=scale, swing=swing / scale, rel=rel)
    if not usable:
        return out

    # The last bar is complete once the signal is back near white.
    if rising is False and rel[-1] <= swing / scale:
        marks.append([cand, False])
    marks = _merge_weak(marks, rel)
    # A flat valley (e.g. a space as wide as the spot) is split at its middle.
    tol = 0.25 * swing / scale
    for j, (i, peak) in enumerate(marks):
        if peak:
            continue
        a = marks[j - 1][0] if j else 0
        b = marks[j + 1][0] if j + 1 < len(marks) else n - 1
        floor = rel[i] + tol
        flat = [k for k in range(a, b + 1) if rel[k] <= floor]
        marks[j][0] = (flat[0] + flat[-1]) // 2

    # Each bar spans its two edges: where the trace crosses halfway between the
    # bar's own peak and the valley on that side. A faint bar keeps its width.
    for j in range(1, len(marks) - 1):
        i, peak = marks[j]
        if not peak or marks[j - 1][1] or marks[j + 1][1]:
            continue
        a, b = marks[j - 1][0], marks[j + 1][0]
        start = _edge(times, rel, i, a, (rel[i] + rel[a]) / 2)
        end = _edge(times, rel, i, b, (rel[i] + rel[b]) / 2)
        out["bars"].append({"centre": (start + end) / 2, "width": end - start, "peak": rel[i],
                            "start": start, "end": end})

    runs, bars = [], out["bars"]
    for k, bar in enumerate(bars):
        if k:
            runs.append((False, max(1, round(bar["start"] - bars[k - 1]["end"]))))
        runs.append((True, max(1, round(bar["width"]))))
    out["runs"] = runs
    return out


def _edge(times, rel, peak, valley, level):
    """Where the trace drops through `level` walking from a peak to a valley,
    interpolated between samples. The valley is always below `level`."""
    step = 1 if valley > peak else -1
    k = peak
    while k != valley and rel[k + step] >= level:
        k += step
    if k == valley:
        return times[valley]
    hi, lo = rel[k], rel[k + step]
    return times[k] + (hi - level) / (hi - lo) * (times[k + step] - times[k])


class AdcTracker:
    """Reassemble the raw ADC trace; never join samples across a gap."""

    def __init__(self):
        self.last_packet = None
        # The last letter read survives resets: the robot reboots and drops
        # batches, and a reading must not vanish before anyone looks at it.
        # framed: the newest on either axis; framed_axes: the newest on each.
        self.framed, self.framed_axes, self.epoch = None, {}, 0
        self._reset("Waiting for raw ADC telemetry.")

    def _reset(self, notice):
        self.t, self.raw = deque(maxlen=MAX_SAMPLES), deque(maxlen=MAX_SAMPLES)
        self.pos = deque(maxlen=MAX_SAMPLES)      # encoder position, None if unknown
        self.stream = self.expected = self.dropped = self.last_us = None
        self.white_cal = self.black_cal = 0
        self.result = detect([], [], 0, 0)        # time axis: plot, and decoding
        self.decoded = {"time": self._decoder(), "distance": None}
        self.epoch += 1
        self.notice = notice

    @staticmethod
    def _decoder():
        # checked: centre of the newest bar already framed-checked
        return {"result": detect([], [], 0, 0), "candidates": [], "checked": None}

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
            self.notice = "Guesses only. Equal fits in opposite directions are ambiguous."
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
        self._analyse()
        return self.snapshot()

    def _analyse(self):
        times, raws = list(self.t), list(self.raw)
        self.result = detect(times, raws, self.white_cal, self.black_cal)
        self._decode("time", self.result)
        positions = list(self.pos)
        if positions and None not in positions:
            if self.decoded["distance"] is None:
                self.decoded["distance"] = self._decoder()
            grid, values = _resample(positions, raws)
            self._decode("distance", detect(grid, values, self.white_cal, self.black_cal))
        else:
            self.decoded["distance"] = None

    def _decode(self, axis, result):
        """Nine-run candidates and framed *LETTER* checks on one axis."""
        state = self.decoded[axis]
        state["result"] = result
        runs, bars = result["runs"], result["bars"]
        state["candidates"] = _rank(runs[-9:], bars[-5:]) if len(bars) >= 5 else []
        # Each 15-bar *LETTER* window is tried once, when its last bar completes.
        for end in range(len(bars) - 1, 13, -1):
            if state["checked"] is not None and bars[end]["centre"] <= state["checked"]:
                break
            ranks = _rank(runs[2 * (end - 14):2 * end + 1], bars[end - 14:end + 1], framed=True)
            if ranks:
                # Dashboard clock when the frame's last bar was sampled (later
                # than the scan itself if it arrived from a backlog). On the
                # distance axis the time is not tracked: taken as now.
                lag = (self.t[-1] - bars[end]["centre"]) / 1e6 if axis == "time" else 0.0
                self.framed = self.framed_axes[axis] = {
                    "seen": time.monotonic() - lag, "epoch": self.epoch,
                    "axis": axis, "candidates": ranks}
                break
        if bars:
            newest = bars[-1]["centre"]
            state["checked"] = newest if state["checked"] is None else max(state["checked"], newest)

    def snapshot(self):
        t, rel, bars = list(self.t), self.result["rel"], self.result["bars"]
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
        # Where the firmware's calibrated thresholds sit on this plot's scale.
        thresholds, r = [], self.result
        if r["rel"] and abs(self.black_cal - self.white_cal) >= 200:
            thresholds = [round((v - r["white"]) / r["scale"], 3) for v in FIRMWARE_LEVELS]
        def framed_view(entry):
            return entry and {"axis": entry["axis"], "candidates": entry["candidates"],
                              "ago_s": round(max(0.0, time.monotonic() - entry["seen"]), 1),
                              "before_gap": entry["epoch"] != self.epoch}
        # Runs and nine-run candidates from distance when the encoders give it.
        axis = "distance" if self.decoded["distance"] else "time"
        main = self.decoded[axis]
        positions = [p for p in self.pos if p is not None]
        return {"stream": self.stream, "next": self.expected, "dropped": self.dropped,
                "samples": len(t), "span_ms": round(span / 1000),
                "rate_hz": round((len(t) - 1) / span * 1e6) if span else None,
                "swing": self.result["swing"] and round(self.result["swing"], 3),
                "plot": plot, "thresholds": thresholds,
                "bars": [[round((b["centre"] - b["width"] / 2 - start) / 1000, 1),
                          round((b["centre"] + b["width"] / 2 - start) / 1000, 1),
                          round(b["peak"], 2)] for b in bars],
                "axis": axis, "unit": "um" if axis == "distance" else "us",
                "moved_mm": (round((max(positions) - min(positions)) * UM_PER_POS / 1000)
                             if len(positions) == len(t) and positions else None),
                "runs": [list(r) for r in main["result"]["runs"]],
                "candidates": main["candidates"], "framed": framed_view(self.framed),
                "framed_axes": {a: framed_view(e) for a, e in self.framed_axes.items()},
                "notice": self.notice}


# ------------------------------------------------- synthetic scans (demo, tests)

def narrow_peak(narrow_us, sigma_us):
    """Darkness a lone narrow bar reaches under a Gaussian spot (1 = black)."""
    return math.erf(narrow_us / (2 * math.sqrt(2) * sigma_us))


def blurred_scan(bits, narrow_us, wide_us, sigma_us, quiet_us, period_us=4000):
    """Normalised levels a Gaussian sensor spot (standard deviation sigma, in
    scan time) sees crossing a Code 39 pattern (bits alternate bar/space from
    a bar) between two white margins. Matches the robot's capture: narrow bars
    peak near 0.5-0.55 while the gaps between them still lighten below 0.5."""
    edges, x = [], quiet_us
    for i, bit in enumerate(bits):
        width = wide_us if bit else narrow_us
        if i % 2 == 0:
            edges.append((x, x + width))
        x += width
    phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))
    total, levels = x + quiet_us, []
    for k in range(int(total // period_us) + 1):
        t = k * period_us
        levels.append(sum(phi((b - t) / sigma_us) - phi((a - t) / sigma_us) for a, b in edges))
    return levels


def stop_go_scan(bits, rng, narrow=38, wide=96, sigma=26, quiet=1200, speed=2.7,
                 pauses=True):
    """A sensor crossing a Code 39 pattern in encoder units (left + right
    counts, ~34 um each) the way the robot does at low duty: 4 ms samples,
    moving in spurts at varying speed with pauses of 40-120 ms between them.
    Defaults match the real E scan: narrow ~1.3 mm, wide ~2.5 narrow, ~23 mm/s,
    narrow bars blurred to ~0.53 of black. Returns (levels, integer positions)."""
    edges, x = [], quiet
    for i, bit in enumerate(bits):
        width = wide if bit else narrow
        if i % 2 == 0:
            edges.append((x, x + width))
        x += width
    end = x + quiet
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
    return levels, positions


def packets_from_levels(levels, rng, stream=0, seq=0, t_us=0, white=210, black=3300,
                        noise=0.0, batch=40, tick_us=50, step=80, jitter=0,
                        positions=None, pos_ok=True):
    """Firmware-format ADC packets for normalised levels (for demo and tests).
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
