import csv
import importlib.util
from pathlib import Path
import random
import struct
import subprocess
import sys
import tempfile
import unittest
import zlib

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('capture', ROOT / 'tools/decode_yaw.py')
capture = importlib.util.module_from_spec(spec)
spec.loader.exec_module(capture)


def packet(seq=1, schema=6, flags=0, mode_stage=300):
    columns = capture.SCHEMAS.get(schema, capture.COLUMNS)
    v = [0.0] * (len(columns) - 1)
    v[0] = seq * (0.001 if schema == 6 else 0.005)
    if 'mode_stage' in columns:
        v[columns.index('mode_stage')] = float(mode_stage)
    elif 'mode' in columns:
        v[columns.index('mode')] = 4.0
    if 'flags' in columns:
        v[columns.index('flags')] = float(flags)
    v[columns.index('frame_sequence')] = float(seq)
    v[-1] = float(schema)
    if 'imu_time_s' in columns:
        v[columns.index('imu_time_s')] = v[0] - 0.001
    payload = struct.pack('<' + str(len(v)) + 'f', *v)
    return payload + struct.pack('<f', zlib.crc32(payload) & 0xffffff) + capture.TAIL


class DecodeTests(unittest.TestCase):
    def test_schema6_usb_frame_size_avoids_64b_zlp(self):
        self.assertEqual(capture.FRAME_BYTES, 68)
        self.assertNotEqual(capture.FRAME_BYTES % 64, 0)
        for batch in range(1, 16):
            self.assertNotEqual((batch * capture.FRAME_BYTES) % 64, 0)

    def test_split_noise_corruption_resynchronization(self):
        bad = bytearray(packet(4, 6))
        bad[12] ^= 1
        stream = b'noise' + packet(1, 6) + packet(2, 6) + bad + packet(3, 5) + packet(5, 6) + packet(6, 6)[:22]
        decoder = capture.Decoder(6)
        rows = []
        rng = random.Random(100)
        while stream:
            n = rng.randrange(1, 94)
            rows += decoder.feed(stream[:n])
            stream = stream[n:]
        seq_i = capture.COLUMNS_V6.index('frame_sequence')
        self.assertEqual([int(r[seq_i]) for r in rows], [1, 2, 5])
        self.assertGreaterEqual(decoder.rejected_candidates, 2)

    def test_trailing_payload_tail(self):
        v = [0.0] * 15
        v[4] = float('inf')
        v[14] = 6.0
        body = struct.pack('<15f', *v)
        stream = body + struct.pack('<f', zlib.crc32(body) & 0xffffff) + capture.TAIL + packet(1, 6)
        self.assertEqual(len(capture.Decoder(6).feed(stream)), 1)

    def test_replay_cli_schema6(self):
        with tempfile.TemporaryDirectory() as tmp:
            raw = Path(tmp) / 'source.bin'
            raw.write_bytes(packet(1, 6) + packet(2, 6, flags=128) + packet(4, 6, flags=32768))
            out = Path(tmp) / 'test.csv'
            run = subprocess.run([sys.executable, str(ROOT / 'tools/decode_yaw.py'), '--decode', str(raw),
                                  '--out', str(out)], capture_output=True, text=True)
            self.assertEqual(run.returncode, 0, run.stderr)
            with out.open(newline='') as file:
                rows = list(csv.DictReader(file))
            self.assertEqual(len(rows), 3)
            self.assertEqual(len(rows[0]), 16)
            self.assertEqual(float(rows[2]['frame_sequence']), 4.0)
            repeated = subprocess.run([sys.executable, str(ROOT / 'tools/decode_yaw.py'), '--decode', str(raw),
                                       '--out', str(out)], capture_output=True)
            self.assertNotEqual(repeated.returncode, 0)

    def test_serial_capture_removed(self):
        self.assertFalse((ROOT / 'tools/capture_yaw.py').exists())
        result = subprocess.run([sys.executable, str(ROOT / 'tools/decode_yaw.py'), '--port', 'COM16',
                                 '--out', 'unused.csv'], capture_output=True)
        self.assertNotEqual(result.returncode, 0)

    def test_statistics_wrap_and_flags(self):
        stats = capture.Statistics(capture.COLUMNS_V6)
        for seq, flg in [(0xfffffe, 0), (0xffffff, 128), (0, 32768), (2, 0)]:
            row = list(struct.unpack('<16f', packet(seq, 6, flags=flg)[:64]))
            stats.add(row)
        self.assertEqual(stats.missing_sequence_frames, 1)
        self.assertEqual(stats.saturated_frames, 1)
        self.assertEqual(stats.usb_overflow_frames, 1)

    def test_legacy_schema3_4_5_explicit(self):
        rows3 = capture.Decoder(3).feed(packet(7, 3) + packet(8, 3))
        self.assertEqual(len(rows3), 2)
        self.assertEqual(len(rows3[0]), 24)
        rows4 = capture.Decoder(4).feed(packet(7, 4))
        self.assertEqual(len(rows4), 1)
        self.assertEqual(len(rows4[0]), 10)
        rows5 = capture.Decoder(5).feed(packet(7, 5))
        self.assertEqual(len(rows5), 1)
        self.assertEqual(len(rows5[0]), 10)
        self.assertEqual(capture.Decoder(6).feed(packet(7, 5)), [])

    def test_imu_receive_stamp(self):
        stats = capture.Statistics(capture.COLUMNS_V6)
        rows = capture.Decoder(6).feed(packet(10, 6) + packet(11, 6))
        stats.add(rows[0])
        stats.add(rows[1])
        repeated = list(rows[1])
        repeated[0] += 0.001
        stats.add(repeated)
        self.assertEqual(stats.imu_repeated_frames, 1)
        self.assertAlmostEqual(stats.max_feedback_age_ms, 2.0, places=4)


if __name__ == '__main__':
    unittest.main()
