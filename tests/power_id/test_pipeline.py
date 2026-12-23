"""End-to-end validation for tools/power_id against golden C++ frame, synthetic runs, and legacy CSV."""

from __future__ import annotations

import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from tools.power_id.align import (
    apply_power_lag,
    clean_dataset,
    estimate_power_from_buffer_energy,
    estimate_power_lag_samples,
    frames_to_arrays,
)
from tools.power_id.fit import FitConfig, fit_dataset, predict_power
from tools.power_id.protocol import (
    FLAG_CHASSIS_ENABLED,
    FLAG_POWER_LIMITED,
    FLAG_RECORDING,
    PowerFrame,
    StreamDecoder,
    compute_drop_stats,
    encode_frame,
    load_frames_csv,
    load_legacy_3508_csv,
    save_frames_csv,
)
from tools.power_id.report import render_markdown_report


def test_stream_decoder_and_drops() -> None:
    frames = []
    for seq in (10, 11, 13, 14):  # gap at seq=12
        frames.append(
            PowerFrame(
                motor_count=4,
                seq=seq,
                tick_us=seq * 1000,
                meter_tick_us=seq * 1000,
                mode=1,
                scenario_id=3,
                phase_id=1,
                repeat_idx=0,
                flags=FLAG_RECORDING | FLAG_CHASSIS_ENABLED,
                power_source=1,
                power_valid=1,
                temp_max_c=38,
                dropped_total=2,
                buf_energy_j=50,
                ref_limit_w=100,
                v_bus_v=24.2,
                i_bus_a=2.0,
                p_meas_w=48.4,
                i_cmd_a=(1.0, -1.0, 2.0, -2.0),
                i_fb_a=(0.95, -0.95, 1.9, -1.9),
                w_rotor_radps=(100.0, -100.0, 200.0, -200.0),
            )
        )
    wire = bytearray(b"\x00\x5A\x99")  # noise including stray sync byte
    for idx, f in enumerate(frames):
        raw = encode_frame(f)
        if idx == 1:
            # Inject one corrupted copy before valid frame to verify CRC rejection + resync.
            bad = bytearray(raw)
            bad[10] ^= 0x55
            wire.extend(bad)
        wire.extend(raw)

    decoder = StreamDecoder()
    # Feed in small odd chunks to test split-packet handling.
    decoded = []
    for start in range(0, len(wire), 7):
        decoded.extend(decoder.feed(bytes(wire[start : start + 7])))

    assert len(decoded) == 4, f"expected 4 frames, got {len(decoded)}"
    assert decoder.crc_errors == 1, f"expected 1 crc error, got {decoder.crc_errors}"
    drops = compute_drop_stats(decoded)
    assert drops["seq_gaps"] == 1 and drops["board_dropped"] == 2

    with tempfile.TemporaryDirectory() as td:
        csv_path = Path(td) / "frames.csv"
        save_frames_csv(decoded, csv_path)
        reloaded = load_frames_csv(csv_path)
        assert len(reloaded) == 4
        assert math.isclose(reloaded[0].p_meas_w, 48.4, rel_tol=1e-5)


def test_cross_language_golden_frame() -> None:
    golden = REPO_ROOT / "tests" / "power_id" / "golden_frame_4m.bin"
    if not golden.exists():
        print("[SKIP] golden_frame_4m.bin not present (run C++ test first to generate).")
        return
    decoder = StreamDecoder()
    frames = decoder.feed(golden.read_bytes())
    assert len(frames) == 1 and decoder.crc_errors == 0
    f = frames[0]
    assert f.seq == 42 and f.tick_us == 123456 and f.meter_tick_us == 123000
    assert f.scenario_id == 3 and f.phase_id == 2 and f.repeat_idx == 1
    assert f.temp_max_c == 41 and f.dropped_total == 3 and f.buf_energy_j == 55 and f.ref_limit_w == 100
    assert math.isclose(f.v_bus_v, 24.5, rel_tol=1e-6)
    assert math.isclose(f.p_meas_w, 79.625, rel_tol=1e-6)
    assert math.isclose(f.i_cmd_a[3], 6.0, rel_tol=1e-6)
    assert math.isclose(f.w_rotor_radps[0], -100.0, rel_tol=1e-6)
    print("[PASS] cross-language golden frame matches C++ byte-for-byte.")


def test_synthetic_alignment_and_fit() -> None:
    rng = np.random.default_rng(7)
    true_coeffs = np.array([0.62, 0.01, 0.005, 0.0175, 0.115, 0.00001], dtype=np.float64)
    n_samples = 4000
    lag_true = 6  # meter lags control by 6 ms

    t = np.arange(n_samples) * 0.001
    scenario_id = np.zeros(n_samples, dtype=np.uint8)
    i_cmd = np.zeros((n_samples, 4))
    w_rot = np.zeros((n_samples, 4))
    temp = np.full(n_samples, 32, dtype=np.uint8)

    # S0: idle (0..499)
    scenario_id[:500] = 0
    # S1: free spin sweep (500..1199)
    scenario_id[500:1200] = 1
    w_rot[500:1200, :] = np.linspace(-650.0, 650.0, 700)[:, None]
    i_cmd[500:1200, :] = 0.4 * np.sign(w_rot[500:1200, :])
    # S2: low-speed current pulses (1200..1899)
    scenario_id[1200:1900] = 2
    i_cmd[1200:1900, :] = 10.0 * np.sin(2.0 * np.pi * 2.0 * t[1200:1900])[:, None]
    w_rot[1200:1900, :] = rng.normal(0.0, 15.0, (700, 4))
    # S3: 0 deg accel/decel (1900..2699)
    scenario_id[1900:2700] = 3
    w_rot[1900:2700, :] = 450.0 * np.sin(2.0 * np.pi * 0.7 * t[1900:2700])[:, None]
    i_cmd[1900:2700, :] = 8.0 * np.cos(2.0 * np.pi * 0.7 * t[1900:2700])[:, None]
    temp[1900:2700] = 42
    # S6: coupled motion (2700..3499)
    scenario_id[2700:3500] = 6
    i_cmd[2700:3500, :] = rng.uniform(-12.0, 12.0, (800, 4))
    w_rot[2700:3500, :] = rng.uniform(-600.0, 600.0, (800, 4))
    temp[2700:3500] = 55
    # S7: holdout load (3500..3999)
    scenario_id[3500:] = 7
    i_cmd[3500:, :] = 7.5
    w_rot[3500:, :] = 220.0
    temp[3500:] = 52

    p_true = predict_power(
        true_coeffs,
        i_cmd,
        w_rot,
        absolute_speed_loss=True,
        credit_regeneration=False,
    )
    p_noisy = p_true + rng.normal(0.0, 0.35, n_samples)
    # Apply meter lag: p_meas[t] reflects true power from (t - lag_true).
    p_delayed = np.roll(p_noisy, lag_true)
    p_delayed[:lag_true] = p_noisy[0]

    frames = []
    for k in range(n_samples):
        flags = FLAG_RECORDING | FLAG_CHASSIS_ENABLED
        if k == 2000:
            flags |= FLAG_POWER_LIMITED
        frames.append(
            PowerFrame(
                motor_count=4,
                seq=k,
                tick_us=k * 1000,
                meter_tick_us=max(0, k - lag_true) * 1000,
                mode=1,
                scenario_id=int(scenario_id[k]),
                phase_id=0,
                repeat_idx=0,
                flags=flags,
                power_source=1,
                power_valid=1,
                temp_max_c=int(temp[k]),
                dropped_total=0,
                buf_energy_j=40 if k < 3000 else 30,
                ref_limit_w=100,
                v_bus_v=24.0,
                i_bus_a=float(p_delayed[k] / 24.0),
                p_meas_w=float(p_delayed[k]),
                i_cmd_a=tuple(float(x) for x in i_cmd[k]),
                i_fb_a=tuple(float(x * 0.98) for x in i_cmd[k]),
                w_rotor_radps=tuple(float(x) for x in w_rot[k]),
            )
        )

    ds_raw = frames_to_arrays(frames)
    ds_clean, cstats = clean_dataset(ds_raw)
    assert cstats["dropped_samples"] == 1  # limited frame removed

    est_lag, corr = estimate_power_lag_samples(ds_clean, current_source="cmd", max_lag_samples=15)
    assert abs(est_lag - lag_true) <= 1, f"expected lag~{lag_true}, got {est_lag} (corr={corr:.3f})"

    ds_aligned = apply_power_lag(ds_clean, est_lag)
    res = fit_dataset(
        ds_aligned,
        FitConfig(
            absolute_speed_loss=True,
            credit_regeneration=False,
            current_source="cmd",
            solver="huber",
            holdout_scenarios=(7,),
        ),
    )
    assert res.train_metrics["rmse_w"] < 1.5, f"RMSE too high: {res.train_metrics['rmse_w']}"
    assert res.holdout_metrics is not None and res.holdout_metrics["rmse_w"] < 2.0
    assert abs(res.coeffs[3] - true_coeffs[3]) < 0.002
    assert abs(res.coeffs[4] - true_coeffs[4]) < 0.005
    assert "S7_HoldoutLoad" in res.loso_metrics

    buf_check = estimate_power_from_buffer_energy(ds_aligned)
    assert buf_check["windows"] >= 1
    md = render_markdown_report(
        res,
        source_path="synthetic",
        clean_stats=cstats,
        drop_stats=compute_drop_stats(frames),
        lag_samples=est_lag,
        lag_corr=corr,
        buf_check=buf_check,
    )
    assert "C++ Config Snippet" in md
    print(
        f"[PASS] synthetic fit: lag={est_lag} (true {lag_true}), "
        f"train RMSE={res.train_metrics['rmse_w']:.3f} W, "
        f"holdout RMSE={res.holdout_metrics['rmse_w']:.3f} W"
    )


def test_legacy_3508_cli() -> None:
    csv_path = (
        REPO_ROOT
        / "CHASSIS"
        / "user"
        / "core"
        / "Alg"
        / "PowerControl-TestVersion"
        / "PythonProject"
        / "data"
        / "Fitting"
        / "3508_power.csv"
    )
    if not csv_path.exists():
        print("[SKIP] legacy 3508_power.csv not found.")
        return
    with tempfile.TemporaryDirectory() as td:
        cmd = [
            sys.executable,
            "-m",
            "tools.power_id.report",
            str(csv_path),
            "--legacy-3508",
            "--no-plot",
            "--out-dir",
            td,
        ]
        proc = subprocess.run(cmd, cwd=str(REPO_ROOT), capture_output=True, text=True, check=False)
        assert proc.returncode == 0, f"CLI failed:\n{proc.stdout}\n{proc.stderr}"
        assert (Path(td) / "report.md").exists()
        assert (Path(td) / "fit_result.json").exists()
    print("[PASS] legacy 3508_power.csv CLI regression succeeded.")


if __name__ == "__main__":
    test_stream_decoder_and_drops()
    test_cross_language_golden_frame()
    test_synthetic_alignment_and_fit()
    test_legacy_3508_cli()
    print("All Python PowerId pipeline tests PASSED.")
