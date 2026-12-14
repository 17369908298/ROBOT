from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

SCRIPT = Path(__file__).resolve().parents[1] / "tools" / "check_timeseries_csv.py"


class TimeseriesCsvTest(unittest.TestCase):
    def run_checker(self, csv, *args):
        with TemporaryDirectory() as temporary:
            path = Path(temporary) / "synthetic.csv"
            path.write_text(csv, encoding="utf-8-sig")
            return subprocess.run(
                [sys.executable, str(SCRIPT), str(path), *args],
                capture_output=True, text=True, check=False,
            )

    def test_continuous_export(self):
        result = self.run_checker("value,timestamp_us,sequence\n0,10,7\n1,20,8\n", "--max-gap-us", "10")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("records=2 issues=0", result.stdout)

    def test_gaps_duplicates_and_reversals(self):
        result = self.run_checker(
            "sequence,timestamp_us\n0,0\n2,25\n2,25\n1,20\n", "--max-gap-us", "10",
        )
        self.assertEqual(result.returncode, 1)
        for message in ("1 missing", "time_gap", "duplicate_sequence", "sequence_reversal"):
            self.assertIn(message, result.stdout)
        self.assertEqual(result.stdout.count("nonincreasing_time"), 2)
        self.assertIn("records=4 issues=6", result.stdout)

    def test_invalid_records_break_comparison(self):
        result = self.run_checker(
            "sequence,timestamp_us\n0,0\n6,bad\n7,10\n8,20,extra\n10,30\n11,40\n",
        )
        self.assertEqual(result.returncode, 1)
        self.assertEqual(result.stdout.count("invalid_record"), 2)
        self.assertIn("records=6 issues=2", result.stdout)

    def test_rejects_ambiguous_header_empty_input_and_broken_csv(self):
        for data in ("sequence,sequence,timestamp_us\n0,0,0\n",
                     "sequence,timestamp_us\n", 'sequence,timestamp_us\n0,"0\n'):
            with self.subTest(data=data):
                result = self.run_checker(data)
                self.assertEqual(result.returncode, 2)
                self.assertTrue(result.stderr)


if __name__ == "__main__":
    unittest.main()
