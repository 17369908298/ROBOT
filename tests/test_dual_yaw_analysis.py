import argparse
import csv
import io
import json
import math
from pathlib import Path
import struct
import tempfile
import unittest
import zlib

from tools import dual_yaw_analysis as analysis


def wire_frame(tick, sequence, small_impulse=0):
    fields = [0.0] * 46
    fields[:2] = [22012.0, 1.0]
    fields[25] = 127.0
    for index, value in ((2, tick), (4, sequence), (31, small_impulse), (37, 4)):
        fields[index:index + 2] = [value & 65535, value >> 16]
    payload = struct.pack("<46f", *fields)
    return payload + struct.pack("<f", zlib.crc32(payload) & 0xFFFFFF) + analysis.TAIL


def synthetic_run(path, experiment_id, phase, eccentric, friction):
    # Independent continuous trajectory and differential equations generate the actuator commands.
    # The estimator separately recovers impulse regressors by discrete integration.
    dt = 0.001
    jb, js, h, phi = 0.12, 0.032, 0.018, 0.4
    bq, tau_c = 0.045, 0.085
    base_accumulator = 0
    small_accumulator = 25

    def state(t):
        phase_a = 2.17 * t + phase
        phase_b = 4.1 * t + 0.4
        phase_c = 3.02 * t - phase
        phase_d = 6.25 * t - 0.29
        theta = 0.36 * math.sin(phase_a) + 0.08 * math.sin(phase_b)
        psi = 0.55 * math.sin(phase_c) + 0.10 * math.sin(phase_d)
        wb = 0.36 * 2.17 * math.cos(phase_a) + 0.08 * 4.1 * math.cos(phase_b)
        ws = 0.55 * 3.02 * math.cos(phase_c) + 0.10 * 6.25 * math.cos(phase_d)
        ab = -0.36 * 2.17 ** 2 * math.sin(phase_a) - 0.08 * 4.1 ** 2 * math.sin(phase_b)
        ass = -0.55 * 3.02 ** 2 * math.sin(phase_c) - 0.10 * 6.25 ** 2 * math.sin(phase_d)
        return psi - theta + 0.12, wb, ws, ab, ass

    columns = (
        "sequence", "timestamp_us", "valid", "epoch", "base_gap_count", "small_gap_count",
        "base_impulse_raw_ms", "small_impulse_raw_ms", "q_rad", "base_omega_radps", "small_omega_radps",
        "base_kp_request", "base_kd_request",
    )
    csv_path = path / f"{experiment_id}.csv"
    with csv_path.open("w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(columns)
        for sample in range(16001):
            phase_time = dt * sample
            q, wb, ws, _, _ = state(phase_time)
            if sample % 10 == 0 and sample != 850:
                writer.writerow([
                    sample // 10, 1000 * sample, int(sample != 400), 1, int(sample >= 900), 0,
                    base_accumulator & analysis.MASK, small_accumulator & analysis.MASK,
                    q, wb, ws, 0, 0,
                ])
            q, wb, ws, ab, ass = state(phase_time + 0.5 * dt)
            wq = ws - wb
            resistance = (bq * wq + math.copysign(tau_c, wq)) if friction else 0.0
            small_nm = js * ass + resistance
            base_minus_small_nm = jb * ab - resistance
            if eccentric:
                chi = q + phi
                small_nm += h * (math.cos(chi) * ab + math.sin(chi) * wb ** 2)
                base_minus_small_nm += h * (math.cos(chi) * ass - math.sin(chi) * ws ** 2)
            base_nm = base_minus_small_nm + small_nm
            base_accumulator += round((base_nm / 1.08 + 12.0) * (4095.0 / 24.0))
            small_accumulator += round(small_nm / 0.00065)
    meta = path / f"{experiment_id}.json"
    meta.write_text(json.dumps({
        "experiment_id": experiment_id, "board": "synthetic", "configuration": "reference",
        "firmware": "synthetic-v1", "calibration_revision": "synth-1", "csv": csv_path.name,
        "time_alignment_confirmed": True, "alignment_evidence": "analytic synthetic clock",
    }), encoding="utf-8")
    return meta


class AnalysisTest(unittest.TestCase):
    def test_noisy_frames_crc_chunking_and_modular_impulse(self):
        clean = wire_frame(0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFF9)
        corrupted = bytearray(wire_frame(0, 0, 0xFFFFFFF1))
        corrupted[24] ^= 1
        last = wire_frame(1, 1, 0xFFFFFFEE)
        stream = io.BytesIO(b"noise" + clean + bytes(corrupted) + b"\x00\x00\x80\x7f" + last)
        rows = list(analysis.decode_frames(analysis.frames(stream, chunk_size=7)))
        self.assertEqual([row["sequence"] for row in rows], [0xFFFFFFFF, 1])
        self.assertEqual(rows[1]["timestamp_us"] - rows[0]["timestamp_us"], 2000)
        self.assertEqual(analysis.signed_delta32(rows[1]["small_impulse_raw_ms"],
                                                rows[0]["small_impulse_raw_ms"]), -11)
        self.assertEqual(analysis.signed_delta32(8, 0xFFFFFFFE), 10)
        self.assertFalse(analysis.adjacent(rows[0], rows[1], 10_000))

    def test_centered_and_eccentric_with_holdout(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            calibration = path / "calibration.json"
            calibration.write_text(json.dumps({
                "confirmed": True, "board": "synthetic", "configuration": "reference",
                "calibration_revision": "synth-1", "base_gamma": 1.08, "small_nm_per_raw": 0.00065,
            }), encoding="utf-8")
            for friction, eccentric in ((False, False), (True, False), (True, True)):
                with self.subTest(friction=friction, eccentric=eccentric):
                    train = synthetic_run(path, "train", 0.17, eccentric, friction)
                    validation = synthetic_run(path, "holdout", -0.73, eccentric, friction)
                    options = argparse.Namespace(
                        training=train, validation=validation, calibration=calibration,
                        friction=friction, eccentric=eccentric, window_edges=5, max_gap_us=12_000,
                    )
                    result = analysis.fit(options)
                    parameters = result["parameters"]
                    self.assertTrue(result["inertia_and_friction_checks_passed"])
                    self.assertAlmostEqual(parameters["J_b"], 0.12, delta=0.001)
                    self.assertAlmostEqual(parameters["J_s"], 0.032, delta=0.001)
                    if friction:
                        self.assertAlmostEqual(parameters["B_q"], 0.045, delta=0.002)
                        self.assertAlmostEqual(parameters["tau_c"], 0.085, delta=0.002)
                    if eccentric:
                        self.assertAlmostEqual(parameters["h"], 0.018, delta=0.001)
                        self.assertAlmostEqual(parameters["phi_rad"], 0.4, delta=0.04)
                    self.assertGreaterEqual(result["validation"]["breaks"], 4)
                    errors = result["validation"]["residual_rms_nm_s"]
                    self.assertLess(max(errors.values()), 0.0004)
            options.validation = options.training
            with self.assertRaisesRegex(ValueError, "separately captured"):
                analysis.fit(options)

    def test_external_scale_and_risk_screen(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "measure.csv"
            text = ["axis,nominal_nm,tangent_force_n,arm_m"]
            for axis, gamma in (("base", 1.2), ("small", 0.8)):
                text.extend(f"{axis},{nominal},{2 * (gamma * nominal + 0.02)},0.5"
                            for nominal in (-2, -1, 0, 1, 2))
            path.write_text("\n".join(text), encoding="utf-8")
            result = analysis.calibrate(path)
            self.assertAlmostEqual(result["base"]["scale"], 1.2)
            self.assertAlmostEqual(result["small"]["offset_nm"], 0.02)

            path.write_text(
                "configuration,small_mass_kg,axis_offset_m,centroid_offset_m,J_b_kgm2,J_s_kgm2,"
                "base_speed_max_radps,small_torque_scale_nm\n"
                "center,2,0.1,0.04,0.3,0.05,3,2\n"
                "offset,4,0.2,0.25,0.1,0.05,3,2\n", encoding="utf-8",
            )
            result = analysis.screen(path)
            self.assertEqual(result[0]["screening_band"], "compare")
            self.assertFalse(result[1]["positive_definite_all_q"])


if __name__ == "__main__":
    unittest.main()
