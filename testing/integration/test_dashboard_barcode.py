"""Host-only tests: python3 testing/integration/test_dashboard_barcode.py.

The raw threshold timings (robot/IS01/barcode/raw) are displayed, never
decoded: the robot decodes barcodes itself (test_barcode_decode.c)."""
import json
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
import barcode
from barcode import PATTERNS, RunTracker
from dashboard import Hub, message


def timings(ch, backward=False):
    bits = PATTERNS["*"] + [0] + PATTERNS[ch] + [0] + PATTERNS["*"]
    if backward:
        bits = bits[::-1]
    rng = random.Random(42)
    return [(i % 2 == 0, round((60000 if bit else 24000) + rng.uniform(-800, 800)))
            for i, bit in enumerate(bits)]


def packets(runs, stream=0, start=0, dropped=0):
    for offset in range(0, len(runs), 12):
        batch = runs[offset:offset + 12]
        yield {"v": 1, "stream": stream, "seq": (start + offset) & 0xffffffff,
               "dropped": dropped, "t_us": 123456, "us": [us for _, us in batch],
               "black": sum(1 << i for i, (black, _) in enumerate(batch) if black)}


class RawTimingTests(unittest.TestCase):
    def test_code39_table_for_route_cards(self):
        self.assertEqual(PATTERNS["A"], [1, 0, 0, 0, 0, 1, 0, 0, 1])
        self.assertEqual(PATTERNS["*"], [0, 1, 0, 0, 1, 0, 1, 0, 0])
        self.assertEqual(len(PATTERNS), 27)
        self.assertTrue(all(sum(bits) == 3 for bits in barcode.CODE39_PATTERNS.values()))

    def test_no_decoding_on_the_dashboard(self):
        for name in ("rank_runs", "BarcodeTracker", "MAX_ERROR", "_solve"):
            self.assertFalse(hasattr(barcode, name), name)
        result = RunTracker().snapshot()
        self.assertNotIn("candidates", result)
        self.assertNotIn("framed", result)

    def test_chunk_reassembly(self):
        for backward in (False, True):
            tracker = RunTracker()
            runs = timings("R", backward)
            for packet in packets(runs):
                result = tracker.feed(packet)
            self.assertEqual(result["runs"], runs)
            self.assertEqual(result["next"], 29)
            self.assertNotIn("gap", result["notice"])
            self.assertEqual(tracker.feed(packet), result)  # duplicate delivery

    def test_gaps_reboots_and_invalid_batches(self):
        for change in ({"seq": 15}, {"stream": 1}, {"dropped": 1}):
            tracker = RunTracker()
            first, second, _ = list(packets(timings("A")))
            tracker.feed(first)
            second.update(change)
            result = tracker.feed(second)
            self.assertEqual(len(result["runs"]), 12)
            self.assertIn("gap", result["notice"])
        valid = next(packets(timings("A")))
        invalids = [{}, {"v": 99}, [], None,
                    dict(valid, us=[0]), dict(valid, us=[True]),
                    dict(valid, black=999999), dict(valid, us=[1] * 13),
                    dict(valid, black=0), dict(valid, seq=-1)]
        for bad in invalids:
            tracker = RunTracker()
            tracker.feed(valid)
            self.assertEqual(tracker.feed(bad)["runs"], [])

    def test_ring_bounded_and_sequence_wrap(self):
        tracker = RunTracker()
        runs = [(i % 2 == 0, 24000) for i in range(500)]
        for packet in packets(runs, start=0xfffffff0):
            result = tracker.feed(packet)
        self.assertEqual(len(result["runs"]), 384)
        self.assertEqual(result["next"], 484)
        self.assertNotIn("gap", result["notice"])

    def test_hub_live_and_late_browser(self):
        hub = Hub()
        live = hub.attach()
        live.get_nowait()  # broker
        for packet in packets(timings("Z", True)):
            hub.publish(message("robot/IS01/barcode/raw", json.dumps(packet).encode()))
        self.assertEqual(len(hub.recent), 0)  # don't replay stale incremental snapshots
        late = hub.attach()
        late.get_nowait()
        result = late.get_nowait()
        self.assertTrue(result["replay"])
        self.assertEqual(len(result["barcode"]["runs"]), 29)
        self.assertTrue(late.empty())
        self.assertIn("barcode", live.get_nowait())
        hub.publish(message("robot/IS01/barcode/raw", b"not json"))
        self.assertEqual(hub.last_barcodes["robot/IS01/barcode/raw"]["barcode"]["runs"], [])


if __name__ == "__main__":
    unittest.main()
