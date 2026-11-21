"""Host-only tests: python3 testing/integration/test_dashboard_barcode_adc.py."""
import json
import math
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
from barcode import PATTERNS, rank_runs
from barcode_adc import (UM_PER_POS, AdcTracker, blurred_scan, narrow_peak, packets_from_levels,
                         parse, stop_go_scan)
from dashboard import DemoBarcode, Hub, message

NARROW, WIDE = 100_000, 260_000
WEAK = 71_000        # Gaussian spot: lone narrow bars reach only ~52% of black


def frame(ch, backward=False):
    bits = PATTERNS["*"] + [0] + PATTERNS[ch] + [0] + PATTERNS["*"]
    return bits[::-1] if backward else bits


def uneven_scan(bits, gains, sigma, quiet=1_500_000, period=4000):
    """blurred_scan with each bar's own darkness (gain, 1 = full black)."""
    edges, x = [], quiet
    for i, bit in enumerate(bits):
        width = WIDE if bit else NARROW
        if i % 2 == 0:
            edges.append((x, x + width))
        x += width
    phi = lambda z: 0.5 * (1 + math.erf(z / math.sqrt(2)))
    return [sum(g * (phi((b - t) / sigma) - phi((a - t) / sigma)) for g, (a, b) in zip(gains, edges))
            for t in range(0, int(x + quiet), period)]


def scan(tracker, levels, rng, **kw):
    result = None
    for packet in packets_from_levels(levels, rng, **kw):
        result = tracker.feed(packet)
    return result


def threshold_runs(levels, black_level=0.55, white_level=0.50, period=4000):
    """What the firmware's calibrated hysteresis makes of the same samples."""
    black, runs, edge = False, [], None
    for k, v in enumerate(levels):
        now = True if v >= black_level else False if v <= white_level else black
        if now != black:
            if edge is not None:
                runs.append((black, (k - edge) * period))
            edge, black = k, now
    return runs


class AdcTests(unittest.TestCase):
    def test_weak_narrow_bars_found_where_thresholds_fail(self):
        self.assertLess(narrow_peak(NARROW, WEAK), 0.53)
        threshold_hits = 0
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            for backward in (False, True):
                with self.subTest(ch=ch, backward=backward):
                    rng = random.Random(f"{ch}{backward}")
                    levels = blurred_scan(frame(ch, backward), NARROW, WIDE, WEAK, 1_500_000)
                    result = scan(AdcTracker(), levels, rng, noise=0.015, jitter=3)
                    self.assertEqual(len(result["bars"]), 15)
                    best = result["framed"]["candidates"][0]
                    self.assertEqual((best["char"], best["direction"]),
                                     (ch, "backward" if backward else "forward"))
                    noisy = [v + rng.gauss(0, 0.015) for v in levels]
                    runs = threshold_runs(noisy)
                    threshold_hits += any(rank_runs(runs[i:i + 29], framed=True)
                                          for i in range(0, max(0, len(runs) - 28), 2))
        # Noise occasionally lifts every weak peak over 0.55: rare, not reliable.
        self.assertLessEqual(threshold_hits, 5)

    def test_robot_sensor_weak_narrow_peaks_read_by_height(self):
        # On the robot a narrow bar peaks at only ~10-40% of a wide one, so its
        # area-based width is a hairline and width fits read nothing. Cubing
        # the linear blur gives the same ~14% narrow peaks.
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            for backward in (False, True):
                with self.subTest(ch=ch, backward=backward):
                    levels = [v ** 3 for v in
                              blurred_scan(frame(ch, backward), NARROW, WIDE, WEAK, 1_500_000)]
                    result = scan(AdcTracker(), levels, random.Random(f"cube{ch}{backward}"),
                                  noise=0.015, jitter=3)
                    peaks = [peak for _, _, peak in result["bars"]]
                    self.assertEqual(len(peaks), 15)
                    self.assertLess(min(peaks), 0.25)
                    best = result["framed"]["candidates"][0]
                    self.assertEqual((best["char"], best["direction"]),
                                     (ch, "backward" if backward else "forward"))

    def test_edges_measure_faint_bars_at_full_width(self):
        # The robot's screenshot: a sharper spot (narrow bars peak ~0.85, as
        # high as wide ones) and each bar's darkness anywhere from 0.3 to 1.0.
        # Area-based widths shrank faint bars and read only ~28/52.
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            for backward in (False, True):
                with self.subTest(ch=ch, backward=backward):
                    rng = random.Random(f"uneven{ch}{backward}")
                    bits = frame(ch, backward)
                    gains = [rng.uniform(0.3, 1.0) for _ in bits[0::2]]
                    result = scan(AdcTracker(), uneven_scan(bits, gains, 35_000), rng,
                                  noise=0.015, jitter=3)
                    expected = [WIDE if bit else NARROW for bit in bits]
                    widths = [us for _, us in result["runs"]]
                    self.assertEqual(len(widths), 29)
                    for got, want in zip(widths, expected):
                        self.assertLess(abs(got - want), 0.35 * NARROW, (widths, expected))
                    best = result["framed"]["candidates"][0]
                    self.assertEqual((best["char"], best["direction"]),
                                     (ch, "backward" if backward else "forward"))

    def test_blank_paper_is_not_a_barcode(self):
        for noise in (0.0, 0.01, 0.03, 0.06):
            levels = [0.06 * math.sin(k / 37) + 0.04 * math.sin(k / 11) for k in range(4000)]
            result = scan(AdcTracker(), levels, random.Random(7), noise=noise)
            self.assertEqual(result["bars"], [], noise)
            self.assertIsNone(result["framed"])
            # Still drawn (the robot's first trace was blank: 600 samples, no
            # plot), on the calibration's scale: low, with both thresholds.
            self.assertGreater(len(result["plot"]), 100)
            self.assertLess(max(v for _, v in result["plot"]), 0.5)
            self.assertEqual(len(result["thresholds"]), 2)
            self.assertGreater(min(result["thresholds"]), 0.4)

    def test_letter_survives_gaps_and_reboots(self):
        levels = blurred_scan(frame("E"), NARROW, WIDE, WEAK, 1_000_000)
        packets = packets_from_levels(levels, random.Random(4), noise=0.01)
        tracker = AdcTracker()
        for p in packets:
            result = tracker.feed(p)
        self.assertEqual(result["framed"]["candidates"][0]["char"], "E")
        self.assertFalse(result["framed"]["before_gap"])
        # Batches dropped, then a reboot (new stream, sequence from 0).
        later = packets_from_levels([0.0] * 200, random.Random(5), seq=99_999)
        for p in later:
            result = tracker.feed(dict(p, dropped=500))
        self.assertIn("gap", tracker.feed(dict(later[0], stream=7, seq=0))["notice"])
        result = tracker.snapshot()
        self.assertEqual(result["samples"], len(later[0]["raw"]) // 3)
        self.assertEqual(result["framed"]["candidates"][0]["char"], "E")
        self.assertTrue(result["framed"]["before_gap"])
        self.assertGreaterEqual(result["framed"]["ago_s"], 0)

    def test_inverted_polarity_and_missing_calibration(self):
        levels = blurred_scan(frame("K"), NARROW, WIDE, WEAK, 1_500_000)
        for white, black in ((3300, 210), (210, 210)):
            with self.subTest(white=white, black=black):
                # Missing calibration (w == b): the commonest level is taken as white.
                packets = packets_from_levels(levels, random.Random(5), noise=0.01,
                                              white=white, black=black if black != white else 3300)
                tracker = AdcTracker()
                for p in packets:
                    result = tracker.feed(dict(p, b=black))
                self.assertEqual(result["framed"]["candidates"][0]["char"], "K")

    def test_gaps_wrap_duplicates_and_invalid_packets(self):
        levels = blurred_scan(frame("A"), NARROW, WIDE, WEAK, 1_000_000)
        packets = packets_from_levels(levels, random.Random(1), t_us=0xffffffff - 2_000_000)
        tracker = AdcTracker()
        for p in packets:           # the robot's microsecond timer wraps mid-scan
            result = tracker.feed(p)
        self.assertEqual(result["samples"], len(levels))
        self.assertNotIn("gap", result["notice"])
        self.assertEqual(result["framed"]["candidates"][0]["char"], "A")
        self.assertEqual(tracker.feed(packets[-1]), result)   # duplicate delivery

        for change in ({"seq": 999}, {"stream": 1}, {"dropped": 50},
                       {"t_us": (packets[3]["t_us"] + 500_000) & 0xffffffff}):
            tracker = AdcTracker()
            for p in packets[:3]:
                tracker.feed(p)
            result = tracker.feed(dict(packets[3], **change))
            self.assertIn("gap", result["notice"], change)
            self.assertEqual(result["samples"], len(packets[3]["raw"]) // 3)

        good = packets[0]
        n = len(good["raw"]) // 3
        v2 = packets_from_levels(levels[:n], random.Random(1), positions=list(range(n)))[0]
        bad = [{}, None, [], {"v": 3}, dict(good, raw="0x1"), dict(good, raw="12"),
               dict(good, dt=good["dt"][:-2]), dict(good, dt="01" + good["dt"][2:]),
               dict(good, seq=-1), dict(good, t_us=True), dict(good, tick_us=0),
               dict(good, raw="+12" * n), dict(good, raw="fff" * 65, dt="00" * 65),
               dict(good, w=70000), dict(good, v=2),
               dict(v2, dp=v2["dp"][:-2]), dict(v2, dp="01" + v2["dp"][2:]), dict(v2, pv=2),
               dict(v2, p0=2 ** 31), dict(v2, p0=1.5), dict(v2, dp="zz" * n)]
        for packet in bad:
            tracker = AdcTracker()
            tracker.feed(good)
            result = tracker.feed(packet)
            self.assertEqual((result["samples"], result["runs"], result["framed"]), (0, [], None))
            with self.assertRaises((ValueError, TypeError)):
                parse(packet)

    def test_firmware_packet_format(self):
        # Exactly what telemetry.c's format_barcode_adc_json emits (version 2),
        # and the version-1 packets of the previous firmware.
        text = ('{"v":2,"stream":4294967295,"seq":4294967295,"dropped":4294967295,'
                '"t_us":4294967295,"tick_us":50,"w":65535,"b":65535,"p0":-2147483648,"pv":1,'
                '"raw":"abcfffabc","dt":"00ffff","dp":"007f80"}')
        self.assertEqual(parse(json.loads(text)), ([0xabc, 0xfff, 0xabc], [0, 255, 255], [0, 127, -128]))
        text = ('{"v":1,"stream":0,"seq":0,"dropped":0,"t_us":0,"tick_us":50,"w":210,"b":3300,'
                '"raw":"abcfff","dt":"00ff"}')
        self.assertEqual(parse(json.loads(text)), ([0xabc, 0xfff], [0, 255], None))

    def test_stop_go_motion_read_on_distance(self):
        # The real E: the robot paused ~80 ms on a bar and over a space, which
        # stretched them in time; every fit failed. Encoder positions fix it.
        ok = {"distance": 0, "time": 0}
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            for backward in (False, True):
                with self.subTest(ch=ch, backward=backward):
                    rng = random.Random(f"go{ch}{backward}")
                    levels, positions = stop_go_scan(frame(ch, backward), rng)
                    tracker = AdcTracker()
                    for p in packets_from_levels(levels, rng, noise=0.015, jitter=3,
                                                 positions=positions):
                        result = tracker.feed(p)
                    want = (ch, "backward" if backward else "forward")
                    for axis, found in result["framed_axes"].items():
                        best = found["candidates"][0]
                        self.assertEqual((best["char"], best["direction"]), want, axis)
                        ok[axis] += 1
                    self.assertIn("distance", result["framed_axes"])
                    self.assertEqual((result["axis"], result["unit"]), ("distance", "um"))
        self.assertEqual(ok["distance"], 52)
        self.assertLess(ok["time"], 20)      # pauses defeat most time-axis fits

    def test_untrustworthy_or_missing_positions_use_time(self):
        levels = blurred_scan(frame("Q"), NARROW, WIDE, WEAK, 1_000_000)
        positions = [3 * k for k in range(len(levels))]       # steady motion
        for kw in ({"positions": positions, "pos_ok": False}, {}):
            with self.subTest(kw=kw):
                tracker = AdcTracker()
                for p in packets_from_levels(levels, random.Random(6), noise=0.01, **kw):
                    result = tracker.feed(p)
                self.assertEqual((result["axis"], result["moved_mm"]), ("time", None))
                self.assertEqual(list(result["framed_axes"]), ["time"])
                self.assertEqual(result["framed"]["candidates"][0]["char"], "Q")
        # Steady motion: both axes read it; mixed validity never reaches distance.
        tracker = AdcTracker()
        packets = packets_from_levels(levels, random.Random(6), noise=0.01, positions=positions)
        for i, p in enumerate(packets):
            result = tracker.feed(dict(p, pv=0) if i == 3 else p)
        self.assertEqual(result["axis"], "time")
        tracker = AdcTracker()
        for p in packets:
            result = tracker.feed(p)
        self.assertEqual(sorted(result["framed_axes"]), ["distance", "time"])
        self.assertEqual(result["moved_mm"], round(positions[-1] * UM_PER_POS / 1000))
        self.assertAlmostEqual(UM_PER_POS, 34.12, places=2)   # 63 mm wheels, 2900 counts/rev

    def test_hub_sends_analysis_and_replays_it(self):
        hub = Hub()
        live = hub.attach()
        live.get_nowait()  # broker
        levels = blurred_scan(frame("Z", True), NARROW, WIDE, WEAK, 1_000_000)
        for p in packets_from_levels(levels, random.Random(2), noise=0.01):
            hub.publish(message("robot/IS01/barcode/adc", json.dumps(p).encode()))
        self.assertEqual(len(hub.recent), 0)
        last = None
        while not live.empty():
            last = live.get_nowait()
        self.assertEqual(last["payload"], "")
        self.assertEqual(last["adc"]["framed"]["candidates"][0]["char"], "Z")
        self.assertLess(len(json.dumps(last)), 60_000)
        late = hub.attach()
        late.get_nowait()
        replay = late.get_nowait()
        self.assertTrue(replay["replay"])
        self.assertEqual(replay["adc"]["framed"]["candidates"][0]["char"], "Z")
        hub.publish(message("robot/IS01/barcode/adc", b"not json"))
        self.assertEqual(hub.last_barcodes["robot/IS01/barcode/adc"]["adc"]["samples"], 0)

    def test_demo_shows_thresholds_missing_bars(self):
        hub, demo, letters = Hub(), DemoBarcode(), []
        for _ in range(160):        # 32 s of demo data, about five letters
            for topic, packet in demo.tick():
                hub.publish(message("robot/IS01" + topic, json.dumps(packet).encode()))
            adc = hub.last_barcodes["robot/IS01/barcode/adc"]["adc"]
            if adc["framed"]:
                best = adc["framed"]["candidates"][0]
                if not letters or letters[-1] != (best["char"], best["direction"]):
                    letters.append((best["char"], best["direction"]))
        self.assertGreaterEqual(len(letters), 4)
        self.assertEqual(letters[:4], [("A", "forward"), ("B", "backward"),
                                       ("C", "forward"), ("D", "backward")])
        raw = hub.last_barcodes["robot/IS01/barcode/raw"]["barcode"]
        self.assertIsNone(raw["framed"])


if __name__ == "__main__":
    unittest.main()
