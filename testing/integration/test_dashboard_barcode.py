"""Host-only tests: python3 testing/integration/test_dashboard_barcode.py."""
import json
from pathlib import Path
import random
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
from barcode import BarcodeTracker, PATTERNS, rank_runs
from dashboard import Hub, message


def timings(ch, backward=False, framed=False, bias=0, jitter=False):
    bits = PATTERNS[ch]
    if framed:
        bits = PATTERNS["*"] + [0] + bits + [0] + PATTERNS["*"]
    if backward:
        bits = bits[::-1]
    rng = random.Random(42)
    return [(i % 2 == 0, round((60000 if bit else 24000) +
                             (bias if i % 2 == 0 else -bias) +
                             (rng.uniform(-800, 800) if jitter else 0)))
            for i, bit in enumerate(bits)]


def packets(runs, stream=0, start=0, dropped=0):
    for offset in range(0, len(runs), 12):
        batch = runs[offset:offset + 12]
        yield {"v": 1, "stream": stream, "seq": (start + offset) & 0xffffffff,
               "dropped": dropped, "t_us": 123456, "us": [us for _, us in batch],
               "black": sum(1 << i for i, (black, _) in enumerate(batch) if black)}


class BarcodeTests(unittest.TestCase):
    def test_canonical_a_and_marker(self):
        self.assertEqual(PATTERNS["A"], [1, 0, 0, 0, 0, 1, 0, 0, 1])
        self.assertEqual(PATTERNS["*"], [0, 1, 0, 0, 1, 0, 1, 0, 0])

    def test_all_capitals_both_directions(self):
        for ch in "ABCDEFGHIJKLMNOPQRSTUVWXYZ":
            for backward in (False, True):
                for framed in (False, True):
                    with self.subTest(ch=ch, backward=backward, framed=framed):
                        ranks = rank_runs(timings(ch, backward, framed, 4000, True), framed)
                        expected = "backward" if backward else "forward"
                        self.assertTrue(any(c["char"] == ch and c["direction"] == expected
                                            and c["error"] < .05 for c in ranks), ranks)
                        if framed:
                            self.assertEqual((ranks[0]["char"], ranks[0]["direction"]), (ch, expected))

    def test_direction_ambiguity_is_preserved(self):
        ranks = rank_runs(timings("Q"))
        exact = {(c["char"], c["direction"]) for c in ranks if c["error"] == 0}
        self.assertIn(("Q", "forward"), exact)
        self.assertIn(("W", "backward"), exact)

    def test_not_forced_to_a_letter(self):
        self.assertEqual(rank_runs([(i % 2 == 0, 24000) for i in range(9)]), [])
        self.assertEqual(rank_runs([(True, 24000)] * 9), [])
        self.assertEqual(rank_runs([(True, 0)] * 9), [])

    def test_chunk_reassembly_and_frame(self):
        for backward in (False, True):
            tracker = BarcodeTracker()
            for packet in packets(timings("R", backward, True, -3000, True)):
                result = tracker.feed(packet)
            self.assertEqual(len(result["runs"]), 29)
            self.assertEqual(result["framed"]["candidates"][0]["char"], "R")
            self.assertEqual(result["framed"]["candidates"][0]["direction"],
                             "backward" if backward else "forward")
            self.assertEqual(tracker.feed(packet), result)  # duplicate delivery

    def test_gaps_reboots_and_invalid_batches(self):
        for change in ({"seq": 15}, {"stream": 1}, {"dropped": 1}):
            tracker = BarcodeTracker()
            first, second, _ = list(packets(timings("A", framed=True)))
            tracker.feed(first)
            second.update(change)
            result = tracker.feed(second)
            self.assertEqual(len(result["runs"]), 12)
            self.assertIsNone(result["framed"])
            self.assertIn("gap", result["notice"])
        invalids = [{}, {"v": 99}, [], None]
        valid = next(packets(timings("A")))
        invalids += [dict(valid, us=[0]), dict(valid, us=[True]),
                     dict(valid, black=999999), dict(valid, us=[1] * 13),
                     dict(valid, black=0), dict(valid, seq=-1)]
        for bad in invalids:
            tracker = BarcodeTracker()
            tracker.feed(valid)
            result = tracker.feed(bad)
            self.assertEqual(result["runs"], [])
            self.assertEqual(result["candidates"], [])

    def test_ring_bounded_and_sequence_wrap(self):
        tracker = BarcodeTracker()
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
        for packet in packets(timings("Z", True, True)):
            hub.publish(message("robot/IS01/barcode/raw", json.dumps(packet).encode()))
        self.assertEqual(len(hub.recent), 0)  # don't replay stale incremental snapshots
        late = hub.attach()
        late.get_nowait()
        result = late.get_nowait()
        self.assertTrue(result["replay"])
        self.assertEqual(result["barcode"]["framed"]["candidates"][0]["char"], "Z")
        self.assertTrue(late.empty())
        self.assertIn("barcode", live.get_nowait())
        hub.publish(message("robot/IS01/barcode/raw", b"not json"))
        self.assertEqual(hub.last_barcodes["robot/IS01/barcode/raw"]["barcode"]["runs"], [])


if __name__ == "__main__":
    unittest.main()
