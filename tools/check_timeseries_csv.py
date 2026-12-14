"""Check sequence and timestamp integrity in an exported CSV file."""

import argparse
from collections import Counter
import csv
from pathlib import Path
import re
import sys

REQUIRED = ("sequence", "timestamp_us")
UNSIGNED_DECIMAL = re.compile(r"[0-9]+")


def read_integer(value):
    if not UNSIGNED_DECIMAL.fullmatch(value):
        raise ValueError("expected a nonnegative decimal integer")
    return int(value)


def check_file(path, max_gap_us, report):
    issues = Counter()
    records = 0

    def flag(kind, line, detail):
        issues[kind] += 1
        report(f"line {line}: {kind}: {detail}")

    with path.open(encoding="utf-8-sig", newline="") as source:
        rows = csv.reader(source, strict=True)
        header = next(rows, [])
        if len(set(header)) != len(header) or any(name not in header for name in REQUIRED):
            raise ValueError("header must contain unique names including sequence and timestamp_us")
        sequence_column, time_column = (header.index(name) for name in REQUIRED)
        previous = None
        for row in rows:
            records += 1
            line = rows.line_num
            if len(row) != len(header):
                flag("invalid_record", line, f"expected {len(header)} fields, found {len(row)}")
                previous = None
                continue
            try:
                sequence = read_integer(row[sequence_column])
                timestamp = read_integer(row[time_column])
            except ValueError:
                flag("invalid_record", line, "sequence and timestamp_us must be nonnegative decimal integers")
                previous = None
                continue

            if previous is not None:
                sequence_delta = sequence - previous[0]
                time_delta = timestamp - previous[1]
                if sequence_delta == 0:
                    flag("duplicate_sequence", line, str(sequence))
                elif sequence_delta < 0:
                    flag("sequence_reversal", line, f"{previous[0]} to {sequence}")
                elif sequence_delta > 1:
                    flag("sequence_gap", line, f"{sequence_delta - 1} missing")

                if time_delta <= 0:
                    flag("nonincreasing_time", line, f"{previous[1]} to {timestamp} us")
                elif max_gap_us is not None and time_delta > max_gap_us:
                    flag("time_gap", line, f"{time_delta} us exceeds {max_gap_us} us")
            previous = sequence, timestamp

    if records == 0:
        raise ValueError("no data records")
    return records, issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("--max-gap-us", type=int, help="flag intervals greater than this value")
    args = parser.parse_args()
    if args.max_gap_us is not None and args.max_gap_us <= 0:
        parser.error("--max-gap-us must be positive")

    try:
        records, issues = check_file(args.csv, args.max_gap_us, print)
    except (OSError, UnicodeError, csv.Error, ValueError) as error:
        print(f"{args.csv}: {error}", file=sys.stderr)
        return 2

    print(f"records={records} issues={sum(issues.values())}")
    return 1 if issues else 0


if __name__ == "__main__":
    raise SystemExit(main())
