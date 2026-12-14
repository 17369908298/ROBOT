"""Decode Dual Yaw V1 logs and fit calibrated integral dynamics offline."""

import argparse
import csv
import json
import math
from pathlib import Path
import struct
import sys
import zlib

MAGIC = struct.pack("<ff", 22012.0, 1.0)
PAYLOAD = struct.Struct("<47f")
TAIL = b"\x00\x00\x80\x7f"
MASK = (1 << 32) - 1
CHANNELS = (
    "base_angle_rad", "base_omega_radps", "small_angle_rad", "small_omega_radps",
    "q_rad", "encoder_omega_radps", "small_imu_rx_age_ms", "base_imu_rx_age_ms",
    "encoder_rx_age_ms", "base_feedback_rx_age_ms", "base_submit_age_ms", "small_submit_age_ms",
    "base_raw", "small_raw", "base_feedback_nm", "small_feedback_nm", "base_feedback_raw",
    "small_feedback_raw", "mode", "flags", "relative_fault", "base_request_nm", "reaction_ff_nm",
)
EXTRAS = ("base_velocity_request_radps", "base_kp_request", "base_kd_request",
          "base_position_request_rad", "reaction_switch", "base_source_age_ms", "small_source_age_ms")
CSV_HEADER = (
    "sequence", "timestamp_us", "valid", *CHANNELS, "base_impulse_raw_ms", "small_impulse_raw_ms",
    "base_gap_count", "small_gap_count", "epoch", *EXTRAS,
)


def uint32(values, offset):
    low, high = values[offset:offset + 2]
    if not all(0 <= word <= 65535 and word.is_integer() for word in (low, high)):
        raise ValueError("invalid 16-bit word")
    return int(low) | int(high) << 16


def delta32(end, start):
    return (end - start) & MASK


def signed_delta32(end, start):
    return ((end - start + (1 << 31)) & MASK) - (1 << 31)


def frames(stream, chunk_size=65536):
    """Find complete CRC-framed payloads, keeping a partial candidate across reads."""
    buffer = b""
    frame_size = PAYLOAD.size + len(TAIL)
    while chunk := stream.read(chunk_size):
        buffer += chunk
        cursor = 0
        while True:
            start = buffer.find(MAGIC, cursor)
            if start < 0:
                buffer = buffer[max(cursor, len(buffer) - len(MAGIC) + 1):]
                break
            end = start + frame_size
            if end > len(buffer):
                buffer = buffer[start:]
                break
            candidate = buffer[start:end]
            cursor = start + 1
            if candidate[-len(TAIL):] != TAIL:
                continue
            values = PAYLOAD.unpack_from(candidate)
            checksum = zlib.crc32(candidate[:PAYLOAD.size - 4]) & 0xFFFFFF
            if values[-1] != checksum:
                continue
            yield values
            cursor = end


def decode(path):
    """Recover complete frames, preserving sequence and exact wrapped counters."""
    with path.open("rb") as stream:
        yield from decode_frames(frames(stream))


def decode_frames(payloads):
    previous_tick = None
    extended_ms = 0
    for values in payloads:
        if not all(math.isfinite(value) for value in values):
            continue
        try:
            tick, sequence = uint32(values, 2), uint32(values, 4)
            counters = [uint32(values, index) for index in range(29, 39, 2)]
        except ValueError:
            continue
        # Extend a uint32 tick wrap. A backward jump > half range is a new run.
        elapsed = tick if previous_tick is None else delta32(tick, previous_tick)
        if elapsed > 1 << 31 and previous_tick is not None:
            raise ValueError("clock reversal or reboot; capture each run in a separate file")
        previous_tick = tick
        extended_ms += elapsed
        fields = dict(zip(CHANNELS, values[6:29]))
        flags = int(fields["flags"])
        fields.update(sequence=sequence, timestamp_us=extended_ms * 1000,
                      valid=int((flags & 127) == 127 and not (flags & 512)))
        fields.update(zip(CSV_HEADER[3 + len(CHANNELS):], (*counters, *values[39:46])))
        yield fields


def write_decoded(source, output):
    rows = iter(decode(source))
    first = next(rows, None)
    if first is None:
        raise ValueError("no complete Dual Yaw V1 frames")
    stream = output.open("x", encoding="utf-8", newline="")
    try:
        with stream:
            writer = csv.DictWriter(stream, CSV_HEADER)
            writer.writeheader()
            writer.writerow(first)
            writer.writerows(rows)
    except (OSError, UnicodeError, ValueError, csv.Error):
        output.unlink()
        raise


def load_run(meta_path):
    metadata = json.loads(meta_path.read_text(encoding="utf-8"))
    for key in ("experiment_id", "board", "configuration", "firmware", "calibration_revision", "csv"):
        if not metadata.get(key):
            raise ValueError(f"{meta_path}: missing {key}")
    if metadata.get("time_alignment_confirmed") is not True or not metadata.get("alignment_evidence"):
        raise ValueError("fit requires measured sampling/command alignment evidence in experiment metadata")
    if metadata["experiment_id"].startswith("TBD"):
        raise ValueError("replace the experiment metadata placeholders")
    path = meta_path.parent / metadata["csv"]
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream, strict=True))
    required = (
        "sequence", "timestamp_us", "valid", "epoch", "base_gap_count", "small_gap_count",
        "base_impulse_raw_ms", "small_impulse_raw_ms", "q_rad", "base_omega_radps", "small_omega_radps",
    )
    gains = ("base_kp_request", "base_kd_request")
    if not rows or any(column not in rows[0] for column in (*required, *gains)):
        raise ValueError(f"{path}: missing samples or columns")
    result = []
    for row in rows:
        integers = {}
        for column in required[:-3]:
            value = int(row[column])
            if value < 0 or (column != "timestamp_us" and value > MASK):
                raise ValueError(f"{path}: invalid {column}")
            integers[column] = value
        if integers["valid"] == 1 and any(float(row[column]) != 0.0 for column in gains):
            raise ValueError(f"{path}: nonzero Base MIT gain in a force-only fitting sample")
        channels = {column: float(row[column]) for column in required[-3:]}
        result.append({**integers, **channels})
    return metadata, result


def read_scales(path, metadata):
    data = json.loads(path.read_text(encoding="utf-8"))
    if data.get("confirmed") is not True:
        raise ValueError("fit requires confirmed independent joint torque calibration")
    for key in ("board", "configuration", "calibration_revision"):
        if data.get(key) != metadata[key]:
            raise ValueError(f"calibration metadata mismatch: {key}")
    base_gamma = float(data["base_gamma"])
    small_nm_per_raw = float(data["small_nm_per_raw"])
    if not math.isfinite(base_gamma) or base_gamma <= 0.0 or not math.isfinite(small_nm_per_raw) or not small_nm_per_raw:
        raise ValueError("invalid joint torque scale")
    return base_gamma, small_nm_per_raw


def adjacent(left, right, max_gap_us):
    return (
        left["valid"] == right["valid"] == 1 and left["epoch"] == right["epoch"] != 0
        and delta32(right["sequence"], left["sequence"]) == 1
        and 0 < right["timestamp_us"] - left["timestamp_us"] <= max_gap_us
        and all(left[key] == right[key] for key in ("base_gap_count", "small_gap_count"))
        and all(math.isfinite(row[key]) for row in (left, right)
                for key in ("q_rad", "base_omega_radps", "small_omega_radps"))
    )


def features(row):
    q, wb, ws = row["q_rad"], row["base_omega_radps"], row["small_omega_radps"]
    wq = ws - wb
    sign = float(wq > 0) - float(wq < 0)
    sin_q, cos_q = math.sin(q), math.cos(q)
    return (wb, ws, wq, sign, sin_q * wb * ws, cos_q * wb * ws,
            cos_q * wb, -sin_q * wb, cos_q * ws, -sin_q * ws)


def integrate_window(window, scales, friction, eccentric):
    base_gamma, small_nm_per_raw = scales
    start, end = window[0], window[-1]
    drive_base = signed_delta32(end["base_impulse_raw_ms"], start["base_impulse_raw_ms"])
    drive_small = signed_delta32(end["small_impulse_raw_ms"], start["small_impulse_raw_ms"])
    elapsed_s = (end["timestamp_us"] - start["timestamp_us"]) * 1e-6
    base_torque_impulse = base_gamma * (drive_base * (24.0 / 4095.0) * 1e-3 - 12.0 * elapsed_s)
    small_torque_impulse = small_nm_per_raw * drive_small * 1e-3
    left, *rest = window
    first = prev = features(left)
    quadrature = [0.0] * 4
    for right in rest:
        current = features(right)
        half_dt = (right["timestamp_us"] - left["timestamp_us"]) * 0.5e-6
        for j in range(4):
            quadrature[j] += half_dt * (prev[j + 2] + current[j + 2])
        left, prev = right, current
    base = [prev[0] - first[0], 0.0]
    small = [0.0, prev[1] - first[1]]
    if friction:
        base.extend(-value for value in quadrature[:2])
        small.extend(quadrature[:2])
    if eccentric:
        sine, cosine = quadrature[2:]
        base.extend((prev[8] - first[8] - sine, prev[9] - first[9] - cosine))
        small.extend((prev[6] - first[6] + sine, prev[7] - first[7] + cosine))
    return (base, small), (base_torque_impulse - small_torque_impulse, small_torque_impulse)


def regressors(rows, scales, friction, eccentric, window_edges, max_gap_us):
    window = []
    design, target = [], []
    rejected = 0
    for row in rows:
        if window and not adjacent(window[-1], row, max_gap_us):
            window.clear()
            rejected += 1
        window.append(row)
        if len(window) == window_edges + 1:
            # Half-range ambiguity in signed modular impulse deltas is excluded by an interval cap.
            if (row["timestamp_us"] - window[0]["timestamp_us"]) > 10_000_000:
                raise ValueError("integration window exceeds ten seconds")
            regressors_, target_ = integrate_window(window, scales, friction, eccentric)
            design.extend(regressors_)
            target.extend(target_)
            window = [row]
    return design, target, rejected


def fit(args):
    import numpy as np

    train_meta, train = load_run(args.training)
    validation_meta, validation = load_run(args.validation)
    for key in ("board", "configuration", "firmware", "calibration_revision"):
        if train_meta[key] != validation_meta[key]:
            raise ValueError(f"training and validation differ: {key}")
    if train_meta["experiment_id"] == validation_meta["experiment_id"] or train == validation:
        raise ValueError("use a separately captured validation experiment")
    scales = read_scales(args.calibration, train_meta)
    keys = ["J_b", "J_s"]
    if args.friction:
        keys.extend(("B_q", "tau_c"))
    if args.eccentric:
        keys.extend(("h_cos_phi", "h_sin_phi"))
    opts = (scales, args.friction, args.eccentric, args.window_edges, args.max_gap_us)
    a, y, train_breaks = regressors(train, *opts)
    v, v_y, validation_breaks = regressors(validation, *opts)
    if len(a) <= len(keys) or len(v) < 4:
        raise ValueError("too few complete training or validation windows")
    a, y, v, v_y = map(np.asarray, (a, y, v, v_y))
    column_scale = np.linalg.norm(a, axis=0)
    if np.any(column_scale == 0):
        raise ValueError("unexcited model column")
    normalized = a / column_scale
    normalized_estimate, _, rank, singular_values = np.linalg.lstsq(normalized, y, rcond=None)
    condition = float(singular_values[0] / singular_values[-1]) if singular_values[-1] > 0 else math.inf
    if rank != len(keys) or condition > 1e6:
        raise ValueError("ill-conditioned experiment; estimate is unidentifiable")
    estimates = normalized_estimate / column_scale
    residual = y - a @ estimates
    model_variance = float(residual @ residual / (len(y) - rank))
    covariance = np.linalg.pinv(normalized.T @ normalized) * model_variance
    standard_errors = np.sqrt(np.maximum(0.0, np.diag(covariance))) / column_scale
    results = {key: float(value) for key, value in zip(keys, estimates)}
    h = math.hypot(results.get("h_cos_phi", 0.0), results.get("h_sin_phi", 0.0))
    phi = math.atan2(results.get("h_sin_phi", 0.0), results.get("h_cos_phi", 0.0))
    if args.eccentric:
        results.update(h=h, phi_rad=phi)
    physical = results["J_b"] > 0 and results["J_s"] > 0 and results["J_b"] * results["J_s"] > h * h
    if args.friction:
        physical = physical and results["B_q"] >= 0 and results["tau_c"] >= 0

    def rms_by_axis(error):
        return {name: float(np.sqrt(np.mean(error[index::2] ** 2)))
                for index, name in enumerate(("base", "small"))}

    return {
        "parameters": results,
        "inertia_and_friction_checks_passed": physical,
        "condition_number": condition,
        "approximate_95_percent_half_width": {
            key: 1.96 * float(sd) for key, sd in zip(keys, standard_errors)
        },
        "training": {
            "experiment": train_meta["experiment_id"], "windows": len(a) // 2, "breaks": train_breaks,
            "residual_rms_nm_s": rms_by_axis(residual),
        },
        "validation": {
            "experiment": validation_meta["experiment_id"], "windows": len(v) // 2, "breaks": validation_breaks,
            "residual_rms_nm_s": rms_by_axis(v_y - v @ estimates),
        },
    }


def calibrate(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream, strict=True))
    report = {}
    for axis in ("base", "small"):
        points = [(float(row["nominal_nm"]), float(row["tangent_force_n"]) * float(row["arm_m"]))
                  for row in rows if row["axis"] == axis]
        if not all(math.isfinite(x) and math.isfinite(y) for x, y in points):
            raise ValueError(f"{axis}: nonfinite calibration measurement")
        if sum(x > 0 for x, _ in points) < 2 or sum(x < 0 for x, _ in points) < 2:
            raise ValueError(f"{axis}: independent force measurements required in both directions")
        mean_x = sum(x for x, _ in points) / len(points)
        mean_y = sum(y for _, y in points) / len(points)
        gamma = sum((x - mean_x) * (y - mean_y) for x, y in points) / sum((x - mean_x) ** 2 for x, _ in points)
        offset = mean_y - gamma * mean_x
        error = math.sqrt(sum((y - offset - gamma * x) ** 2 for x, y in points) / len(points))
        report[axis] = {"scale": gamma, "offset_nm": offset, "residual_rms_nm": error, "samples": len(points)}
    return report


def screen(path):
    output = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream, strict=True):
            values = [float(row[key]) for key in ("small_mass_kg", "axis_offset_m", "centroid_offset_m",
                                                  "J_b_kgm2", "J_s_kgm2", "base_speed_max_radps", "small_torque_scale_nm")]
            if not all(math.isfinite(value) and value >= 0.0 for value in values):
                raise ValueError("mechanical values must be finite and nonnegative")
            mass, axis, centroid, jb, js, speed, torque = values
            if min(mass, jb, js, torque) <= 0.0:
                raise ValueError("mass, inertia and torque scale must be positive")
            h = mass * axis * centroid
            eta = h / js
            output.append({
                "configuration": row["configuration"], "h_kgm2": h, "eta": eta, "eta_base": h / jb,
                "centrifugal_ratio_upper_bound": h * speed ** 2 / torque,
                "positive_definite_all_q": jb * js > h * h,
                "screening_band": "small" if eta < 0.15 else "compare" if eta <= 0.30 else "prominent",
            })
    if not output:
        raise ValueError("no mechanical configurations")
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    decoder = commands.add_parser("decode")
    decoder.add_argument("input", type=Path)
    decoder.add_argument("output", type=Path)
    estimator = commands.add_parser("fit")
    estimator.add_argument("--training", type=Path, required=True)
    estimator.add_argument("--validation", type=Path, required=True)
    estimator.add_argument("--calibration", type=Path, required=True)
    estimator.add_argument("--window-edges", type=int, default=5)
    estimator.add_argument("--max-gap-us", type=int, default=30_000)
    estimator.add_argument("--friction", action="store_true")
    estimator.add_argument("--eccentric", action="store_true")
    commands.add_parser("calibrate").add_argument("input", type=Path)
    commands.add_parser("screen").add_argument("input", type=Path)
    args = parser.parse_args()
    try:
        if args.command == "decode":
            write_decoded(args.input, args.output)
            return 0
        if args.command == "fit":
            if args.window_edges < 1 or args.max_gap_us < 1:
                raise ValueError("window-edges and max-gap-us must be positive")
            output = fit(args)
        elif args.command == "calibrate":
            output = calibrate(args.input)
        else:
            output = screen(args.input)
        print(json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False))
    except (OSError, UnicodeError, ValueError, KeyError, TypeError, ImportError, csv.Error) as error:
        print(str(error), file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
