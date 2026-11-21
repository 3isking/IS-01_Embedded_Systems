"""Host-only tests: python3 testing/integration/test_dashboard_barcode_adc.py.

The raw GP28 ADC stream is reassembled into a trace for display, and the
robot's own bars (in wheel positions) are placed on it. No bar finding or
letter fitting happens on the dashboard."""
import json
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
import barcode_adc
from barcode import PATTERNS
from barcode_adc import UM_PER_POS, AdcTracker, packets_from_levels, parse, stop_go_scan


def frame(ch, backward=False):
    bits = PATTERNS["*"] + [0] + PATTERNS[ch] + [0] + PATTERNS["*"]
    return bits[::-1] if backward else bits


def feed(tracker, packets):
    result = None
    for p in packets:
        result = tracker.feed(p)
    return result


class AdcTraceTests(unittest.TestCase):
    def test_no_decoding_on_the_dashboard(self):
        for name in ("detect", "rank_bars", "_rank", "_zigzag", "_decode", "_resample"):
            self.assertFalse(hasattr(barcode_adc, name), name)
        result = AdcTracker().snapshot()
        for key in ("candidates", "framed", "framed_axes", "runs"):
            self.assertNotIn(key, result)

    def test_trace_on_the_robot_calibration(self):
        levels = [0.0] * 100 + [0.53] * 20 + [0.0] * 100 + [1.0] * 40 + [0.0] * 100
        for white, black in ((210, 3300), (3300, 210)):       # either polarity
            with self.subTest(white=white, black=black):
                result = feed(AdcTracker(), packets_from_levels(levels, random.Random(1),
                                                                white=white, black=black))
                self.assertTrue(result["calibrated"])
                self.assertEqual(result["thresholds"], [0.55, 0.50])
                values = [v for _, v in result["plot"]]
                self.assertAlmostEqual(min(values), 0.0, places=2)
                self.assertAlmostEqual(max(values), 1.0, places=2)
                self.assertTrue(any(abs(v - 0.53) < 0.01 for v in values))  # narrow peak kept
                self.assertEqual(result["samples"], len(levels))
                self.assertEqual(result["span_ms"], round((len(levels) - 1) * 4))
                self.assertEqual(result["rate_hz"], 250)
        # No usable calibration: scaled to the trace, the commonest level white.
        result = feed(AdcTracker(), [dict(p, b=p["w"]) for p in
                                     packets_from_levels(levels, random.Random(1))])
        self.assertFalse(result["calibrated"])
        self.assertEqual(result["thresholds"], [])
        self.assertEqual(min(v for _, v in result["plot"]), 0.0)

    def test_robot_bars_placed_by_wheel_position(self):
        # Stop-go motion, as at low duty: the robot reports bars in wheel
        # positions; each must land where the trace actually saw that bar.
        for ch, backward in (("E", False), ("R", True)):
            with self.subTest(ch=ch, backward=backward):
                rng = random.Random(ch)
                levels, positions, edges = stop_go_scan(frame(ch, backward), rng)
                offset = 5000
                positions = [offset + p for p in positions]
                tracker = AdcTracker()
                feed(tracker, packets_from_levels(levels, rng, noise=0.01, positions=positions))
                robot = [(offset + round(a), offset + round(b), 600, k) for k, (a, b) in enumerate(edges)]
                robot.append((-90_000, -89_000, 500, 99))     # never under the sensor this trace
                result = tracker.snapshot(robot)
                self.assertTrue(result["positions"])
                self.assertEqual(result["moved_mm"], round((positions[-1] - positions[0]) * UM_PER_POS / 1000))
                self.assertEqual([b[3] for b in result["bars"]], list(range(15)))
                times = [t for t, _ in result["plot"]]
                for (start, end, peak, seq, um), (a, b) in zip(result["bars"], edges):
                    self.assertEqual(peak, 600)
                    self.assertEqual(um, round((round(b) - round(a)) * UM_PER_POS))
                    inside = [v for t, v in result["plot"] if start <= t <= end]
                    self.assertTrue(inside and max(inside) > 0.4, (seq, start, end))
                    self.assertTrue(times[0] <= start < end <= times[-1])

    def test_bars_need_trusted_positions(self):
        levels, positions, edges = stop_go_scan(frame("Q"), random.Random(6))
        robot = [(round(a), round(b), 600, k) for k, (a, b) in enumerate(edges)]
        for kw in ({"positions": positions, "pos_ok": False}, {}):
            with self.subTest(kw=kw):
                tracker = AdcTracker()
                result = feed(tracker, packets_from_levels(levels, random.Random(6), **kw))
                result = tracker.snapshot(robot)
                self.assertEqual((result["positions"], result["moved_mm"], result["bars"]),
                                 (False, None, []))

    def test_gaps_wrap_duplicates_and_invalid_packets(self):
        levels = [0.0] * 50 + [0.6] * 30 + [0.0] * 150
        packets = packets_from_levels(levels, random.Random(1), t_us=0xffffffff - 300_000)
        tracker = AdcTracker()
        result = feed(tracker, packets)     # the robot's microsecond timer wraps mid-trace
        self.assertEqual(result["samples"], len(levels))
        self.assertNotIn("gap", result["notice"])
        self.assertEqual(tracker.feed(packets[-1]), result)   # duplicate delivery

        for change in ({"seq": 999}, {"stream": 1}, {"dropped": 50},
                       {"t_us": (packets[3]["t_us"] + 500_000) & 0xffffffff}):
            tracker = AdcTracker()
            feed(tracker, packets[:3])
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
            self.assertEqual((result["samples"], result["plot"], result["bars"]), (0, [], []))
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
        self.assertAlmostEqual(UM_PER_POS, 34.12, places=2)   # 63 mm wheels, 2900 counts/rev

    def test_full_trace_stays_small(self):
        levels, positions, edges = stop_go_scan(frame("W") + [0] + frame("M"), random.Random(3), pauses=True,
                                                speed=1.0)
        tracker = AdcTracker()
        feed(tracker, packets_from_levels(levels[:4096], random.Random(3), positions=positions[:4096]))
        robot = [(round(a), round(b), 600, k) for k, (a, b) in enumerate(edges)]
        result = tracker.snapshot(robot * 4)
        self.assertEqual(result["samples"], 4096)
        self.assertLessEqual(len(result["plot"]), 2 * barcode_adc.PLOT_BUCKETS)
        self.assertLess(len(json.dumps(result)), 30_000)


if __name__ == "__main__":
    unittest.main()
