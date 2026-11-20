import itertools
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
from route_cards import card_modules, route_cards


class RouteCardTests(unittest.TestCase):
    def test_printable_frame(self):
        bits = card_modules("L")
        runs = [(bit, len(list(run))) for bit, run in itertools.groupby(bits)]
        self.assertEqual(len(bits), 71)
        self.assertEqual(len(runs), 31)
        self.assertEqual(runs[0], ("0", 12))
        self.assertEqual(runs[-1], ("0", 12))
        self.assertEqual(runs[1:10], runs[21:30])  # matching start/stop symbols
        for start in (1, 11, 21):
            self.assertEqual(sum(width == 3 for _, width in runs[start:start + 9]), 3)

    def test_config_edit_and_validation(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "barcode_routes.def"
            entry = "ROBOT_BARCODE_ROUTE('9', RIGHT)"
            path.write_text("// test\n" + entry + " // comment\nROBOT_BARCODE_ROUTE(' ', AROUND)\n")
            cards = route_cards(path)
            self.assertEqual(cards["9"], {"action": "RIGHT", "modules": card_modules("9")})
            self.assertEqual(cards[" "]["action"], "AROUND")
            path.write_text(entry + "\n" + entry)
            with self.assertRaisesRegex(ValueError, "duplicate"):
                route_cards(path)
            path.write_text("ROBOT_BARCODE_ROUTE('*', LEFT)\n")
            with self.assertRaisesRegex(ValueError, "data character"):
                route_cards(path)
            path.write_text("ROBOT_BARCODE_ROUTE('F', SPIN)\n")
            with self.assertRaisesRegex(ValueError, "expected"):
                route_cards(path)


if __name__ == "__main__":
    unittest.main()
