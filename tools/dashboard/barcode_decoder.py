"""The robot's own barcode decoding (robot/IS01/barcode/decoder), for display.

The Pico decodes GP28 itself (app_program/subsystem3/barcode_decode.h) and
acts on what it reads with or without this dashboard. Each message carries the
bars it found since the last one, and a frame when it read a *LETTER* card:

    {"v":1,"stream":S,"seq":N,"lost":L,"swing":W,
     "bars":[[start,end,peak],...],
     "frame":{"seq":F,"char":"R","dir":1,"fit":"edges","err":120,
              "narrow16":600,"wide16":1500,"start":P0,"end":P1}}

Bar positions are wheel positions (left + right encoder counts, the same
units as the raw ADC stream), peaks 0 (white) .. 1000 (calibrated black).
err is the fit's RMS error per mille of the narrow width; narrow16/wide16 are
in 1/16 position unit. This module only checks and keeps them.
"""
import time
from collections import deque

from barcode_adc import UM_PER_POS

MAX_BARS = 64       # newest robot bars kept for drawing on the ADC trace
MAX_FRAMES = 12     # newest frames shown


def _int(value, lo, hi):
    return type(value) is int and lo <= value <= hi


def parse(packet):
    """Validate one decoder message. Returns (bars, frame or None)."""
    i32, u32 = (-2 ** 31, 2 ** 31 - 1), (0, 2 ** 32 - 1)
    if not isinstance(packet, dict) or packet.get("v") != 1:
        raise ValueError("unsupported decoder schema")
    if (any(not _int(packet.get(k), *u32) for k in ("stream", "seq", "lost")) or
            not _int(packet.get("swing"), -32768, 32767)):
        raise ValueError("invalid decoder message")
    bars = packet.get("bars")
    if not isinstance(bars, list) or len(bars) > 8 or any(
            not isinstance(b, list) or len(b) != 3 or not _int(b[0], *i32) or
            not _int(b[1], *i32) or not _int(b[2], -32768, 32767) for b in bars):
        raise ValueError("invalid decoder bars")
    frame = packet.get("frame")
    if frame is not None:
        if (not isinstance(frame, dict) or not _int(frame.get("seq"), *u32) or
                not isinstance(frame.get("char"), str) or len(frame["char"]) != 1 or
                not " " <= frame["char"] <= "~" or frame.get("dir") not in (-1, 1) or
                frame.get("fit") not in ("edges", "peaks", "pulse") or
                not _int(frame.get("err"), 0, 65535) or
                any(not _int(frame.get(k), *i32) for k in ("narrow16", "wide16", "start", "end"))):
            raise ValueError("invalid decoder frame")
    guess = packet.get("guess")
    if guess is not None and (not isinstance(guess, dict) or frame is not None or
            any(not isinstance(guess.get(k), str) or len(guess[k]) != 1 or not 'A' <= guess[k] <= 'Z'
                for k in ('char', 'runner')) or guess.get('dir') not in (-1, 1) or
            any(not _int(guess.get(k), 0, 65535) for k in ('cost', 'delta'))):
        raise ValueError("invalid robot guess")
    if not bars and frame is None and guess is None:
        raise ValueError("empty decoder message")
    return bars, frame


class DecoderView:
    """What the robot decoded: its newest bars and frames, as received."""

    def __init__(self):
        self.bars = deque(maxlen=MAX_BARS)     # (start, end, peak, seq)
        self.frames = deque(maxlen=MAX_FRAMES)
        self.stream = self.next = self.lost = self.swing = None
        self.last_packet = None
        self.guess = None
        self.notice = "Waiting for the robot's decoder (robot/IS01/barcode/decoder)."

    def feed(self, packet, now=None):
        now = time.time() if now is None else now
        try:
            bars, frame = parse(packet)
        except (TypeError, ValueError) as error:
            self.notice = f"Ignored a message: {error}."
            return self.snapshot(now)
        if packet == self.last_packet:
            return self.snapshot(now)          # duplicate delivery
        self.last_packet = packet
        gap = self.next is not None and (packet["seq"] != self.next or packet["stream"] != self.stream)
        # seq is global across decoder stream breaks. A backward sequence
        # means old wheel positions cannot be overlaid on this boot's trace.
        if self.next is not None and (packet["seq"] - self.next) & 0x80000000:
            self.bars.clear()
        self.notice = ("Some bars were not received (robot reboot or a lost message)." if gap else
                       "Decoded on the robot. The dashboard only displays it.")
        self.stream, self.lost, self.swing = packet["stream"], packet["lost"], packet["swing"]
        self.next = (packet["seq"] + len(bars)) & 0xffffffff
        self.guess = packet.get("guess")  # display the Pico's result verbatim; never infer from bars
        for k, (start, end, peak) in enumerate(bars):
            self.bars.append((start, end, peak, (packet["seq"] + k) & 0xffffffff))
        if frame is not None:
            last = self.frames[-1] if self.frames else None
            if not last or last["raw"] != frame:
                self.frames.append({"raw": frame, "rx": now})
        return self.snapshot(now)

    def snapshot(self, now=None):
        now = time.time() if now is None else now
        frames = []
        for entry in reversed(self.frames):
            f = entry["raw"]
            frames.append({"char": f["char"], "direction": "forward" if f["dir"] > 0 else "backward",
                           "fit": f["fit"], "error": f["err"] / 1000,
                           "narrow_mm": round(f["narrow16"] * UM_PER_POS / 16000, 2),
                           "wide_mm": round(f["wide16"] * UM_PER_POS / 16000, 2),
                           "length_mm": round((f["end"] - f["start"]) * UM_PER_POS / 1000, 1),
                           "rx": entry["rx"], "ago_s": round(max(0.0, now - entry["rx"]), 1)})
        return {"frames": frames, "guess": self.guess,
                "bars": [[round((e - s) * UM_PER_POS), p, q] for s, e, p, q in self.bars][-24:],
                "swing": self.swing, "lost": self.lost, "stream": self.stream,
                "notice": self.notice}
