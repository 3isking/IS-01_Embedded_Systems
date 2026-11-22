import itertools
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "dashboard"))
from route_cards import card_modules, route_config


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
            entry = "ROBOT_BARCODE_ROUTE('A', RIGHT)"
            default = "ROBOT_JUNCTION_DEFAULT(LEFT)\n"
            path.write_text(default + entry + " // comment\nROBOT_BARCODE_ROUTE('D', FORWARD)\n")
            config = route_config(path)
            self.assertEqual(config['default'], 'LEFT')
            self.assertEqual(config['cards']['A'], {'action': 'RIGHT', 'modules': card_modules('A')})
            self.assertEqual(config['cards']['D']['action'], 'FORWARD')
            for invalid, reason in [(entry, 'Missing'), (default * 2, 'duplicate default'),
                                    (entry + '\n' + entry, 'duplicate character'),
                                    ("ROBOT_BARCODE_ROUTE('9', LEFT)", 'uppercase'),
                                    ("ROBOT_BARCODE_ROUTE('F', SPIN)", 'expected')]:
                path.write_text(invalid)
                with self.assertRaisesRegex(ValueError, reason):
                    route_config(path)


if __name__ == "__main__":
    unittest.main()
