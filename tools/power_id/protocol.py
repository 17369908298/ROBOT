"""Binary frame codec matching shared/power_id/power_id_frame.hpp byte-for-byte."""

from __future__ import annotations

import csv
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

SYNC_BYTES = b"\x5A\xA5"
PROTOCOL_VERSION = 1

MODE_NAMES = {
    0: "idle",
    1: "manual_guided",
    2: "auto_current_sweep",
    3: "auto_speed_sweep",
}

POWER_SOURCE_NAMES = {
    0: "none",
    1: "external_uart_meter",
    2: "supercap_telemetry",
    3: "referee_buffer_delta",
}

SCENARIO_NAMES = {
    0: "S0_StaticIdle",
    1: "S1_FreeSpinSweep",
    2: "S2_LowSpeedCurrent",
    3: "S3_Linear0Deg",
    4: "S4_Linear45Deg",
    5: "S5_SpinSteps",
    6: "S6_CoupledMotion",
    7: "S7_HoldoutLoad",
}

FLAG_RECORDING = 1 << 0
FLAG_POWER_LIMIT_ENABLED = 1 << 1
FLAG_POWER_LIMITED = 1 << 2
FLAG_POWER_FAULT = 1 << 3
FLAG_SAFETY_ABORT = 1 << 4
FLAG_CHASSIS_ENABLED = 1 << 5
FLAG_MOTOR_OFFLINE = 1 << 6
FLAG_REMOTE_OVERRIDE = 1 << 7

_FIXED_HEADER_STRUCT = struct.Struct("<2sBBIII4B4B3H3f")
_CRC_STRUCT = struct.Struct("<H")


def encoded_size(motor_count: int) -> int:
    if not (1 <= motor_count <= 8):
        raise ValueError(f"motor_count must be 1..8, got {motor_count}")
    return 44 + 12 * motor_count


def crc16_ccitt(data: bytes) -> int:
    """CRC16-CCITT (poly 0x1021, init 0xFFFF), identical to C++ implementation."""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class PowerFrame:
    motor_count: int
    seq: int
    tick_us: int
    meter_tick_us: int
    mode: int
    scenario_id: int
    phase_id: int
    repeat_idx: int
    flags: int
    power_source: int
    power_valid: int
    temp_max_c: int
    dropped_total: int
    buf_energy_j: int
    ref_limit_w: int
    v_bus_v: float
    i_bus_a: float
    p_meas_w: float
    i_cmd_a: Tuple[float, ...]
    i_fb_a: Tuple[float, ...]
    w_rotor_radps: Tuple[float, ...]

    def has_flag(self, mask: int) -> bool:
        return (self.flags & mask) != 0


def encode_frame(frame: PowerFrame) -> bytes:
    n = frame.motor_count
    if len(frame.i_cmd_a) != n or len(frame.i_fb_a) != n or len(frame.w_rotor_radps) != n:
        raise ValueError("motor array lengths must match motor_count")
    header = _FIXED_HEADER_STRUCT.pack(
        SYNC_BYTES,
        PROTOCOL_VERSION,
        n,
        frame.seq & 0xFFFFFFFF,
        frame.tick_us & 0xFFFFFFFF,
        frame.meter_tick_us & 0xFFFFFFFF,
        frame.mode & 0xFF,
        frame.scenario_id & 0xFF,
        frame.phase_id & 0xFF,
        frame.repeat_idx & 0xFF,
        frame.flags & 0xFF,
        frame.power_source & 0xFF,
        frame.power_valid & 0xFF,
        frame.temp_max_c & 0xFF,
        frame.dropped_total & 0xFFFF,
        frame.buf_energy_j & 0xFFFF,
        frame.ref_limit_w & 0xFFFF,
        float(frame.v_bus_v),
        float(frame.i_bus_a),
        float(frame.p_meas_w),
    )
    motor_fmt = struct.Struct(f"<{3 * n}f")
    motors = motor_fmt.pack(*frame.i_cmd_a, *frame.i_fb_a, *frame.w_rotor_radps)
    body = header + motors
    crc = crc16_ccitt(body)
    return body + _CRC_STRUCT.pack(crc)


class StreamDecoder:
    """Incremental byte-stream decoder with resync and CRC error counting."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.crc_errors = 0
        self.version_errors = 0

    def feed(self, data: bytes) -> List[PowerFrame]:
        self._buf.extend(data)
        frames: List[PowerFrame] = []
        while True:
            idx = self._buf.find(SYNC_BYTES)
            if idx < 0:
                # Keep trailing 0x5A in case sync splits across reads.
                if len(self._buf) > 0 and self._buf[-1] == SYNC_BYTES[0]:
                    del self._buf[:-1]
                else:
                    self._buf.clear()
                break
            if idx > 0:
                del self._buf[:idx]
            if len(self._buf) < 4:
                break
            version = self._buf[2]
            motor_count = self._buf[3]
            if version != PROTOCOL_VERSION or not (1 <= motor_count <= 8):
                self.version_errors += 1
                del self._buf[:2]
                continue
            size = encoded_size(motor_count)
            if len(self._buf) < size:
                break
            raw = bytes(self._buf[:size])
            expected_crc = _CRC_STRUCT.unpack_from(raw, size - 2)[0]
            actual_crc = crc16_ccitt(raw[:-2])
            if expected_crc != actual_crc:
                self.crc_errors += 1
                del self._buf[:2]
                continue
            del self._buf[:size]
            frames.append(_unpack_payload(raw, motor_count))
        return frames


def _unpack_payload(raw: bytes, motor_count: int) -> PowerFrame:
    unpacked = _FIXED_HEADER_STRUCT.unpack_from(raw, 0)
    motor_fmt = struct.Struct(f"<{3 * motor_count}f")
    m = motor_fmt.unpack_from(raw, _FIXED_HEADER_STRUCT.size)
    return PowerFrame(
        motor_count=motor_count,
        seq=unpacked[3],
        tick_us=unpacked[4],
        meter_tick_us=unpacked[5],
        mode=unpacked[6],
        scenario_id=unpacked[7],
        phase_id=unpacked[8],
        repeat_idx=unpacked[9],
        flags=unpacked[10],
        power_source=unpacked[11],
        power_valid=unpacked[12],
        temp_max_c=unpacked[13],
        dropped_total=unpacked[14],
        buf_energy_j=unpacked[15],
        ref_limit_w=unpacked[16],
        v_bus_v=unpacked[17],
        i_bus_a=unpacked[18],
        p_meas_w=unpacked[19],
        i_cmd_a=tuple(m[0:motor_count]),
        i_fb_a=tuple(m[motor_count : 2 * motor_count]),
        w_rotor_radps=tuple(m[2 * motor_count : 3 * motor_count]),
    )


def compute_drop_stats(frames: Sequence[PowerFrame]) -> Dict[str, int]:
    """Count missing sequence numbers and board-reported ring drops."""
    if not frames:
        return {"frames": 0, "seq_gaps": 0, "board_dropped": 0}
    gaps = 0
    prev = frames[0].seq
    for f in frames[1:]:
        diff = (f.seq - prev) & 0xFFFFFFFF
        if diff > 1 and diff < 0x80000000:
            gaps += diff - 1
        prev = f.seq
    return {
        "frames": len(frames),
        "seq_gaps": gaps,
        "board_dropped": max(f.dropped_total for f in frames),
    }


def csv_header(motor_count: int) -> List[str]:
    cols = [
        "seq",
        "tick_us",
        "meter_tick_us",
        "mode",
        "scenario_id",
        "phase_id",
        "repeat_idx",
        "flags",
        "power_source",
        "power_valid",
        "temp_max_c",
        "dropped_total",
        "buf_energy_j",
        "ref_limit_w",
        "v_bus_v",
        "i_bus_a",
        "p_meas_w",
    ]
    cols.extend(f"i_cmd_{i}" for i in range(motor_count))
    cols.extend(f"i_fb_{i}" for i in range(motor_count))
    cols.extend(f"w_rotor_{i}" for i in range(motor_count))
    return cols


def save_frames_csv(frames: Sequence[PowerFrame], path: Path) -> None:
    if not frames:
        raise ValueError("no frames to save")
    n = frames[0].motor_count
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(csv_header(n))
        for f in frames:
            if f.motor_count != n:
                raise ValueError("mixed motor_count in single CSV stream")
            writer.writerow(
                [
                    f.seq,
                    f.tick_us,
                    f.meter_tick_us,
                    f.mode,
                    f.scenario_id,
                    f.phase_id,
                    f.repeat_idx,
                    f.flags,
                    f.power_source,
                    f.power_valid,
                    f.temp_max_c,
                    f.dropped_total,
                    f.buf_energy_j,
                    f.ref_limit_w,
                    f"{f.v_bus_v:.6f}",
                    f"{f.i_bus_a:.6f}",
                    f"{f.p_meas_w:.6f}",
                    *(f"{x:.6f}" for x in f.i_cmd_a),
                    *(f"{x:.6f}" for x in f.i_fb_a),
                    *(f"{x:.6f}" for x in f.w_rotor_radps),
                ]
            )


def load_frames_csv(path: Path) -> List[PowerFrame]:
    with path.open("r", newline="", encoding="utf-8") as fh:
        reader = csv.DictReader(fh)
        if reader.fieldnames is None:
            raise ValueError(f"empty CSV: {path}")
        motor_count = sum(1 for col in reader.fieldnames if col.startswith("i_cmd_"))
        if motor_count < 1:
            raise ValueError(f"missing i_cmd_* columns in {path}")
        frames: List[PowerFrame] = []
        for row in reader:
            frames.append(
                PowerFrame(
                    motor_count=motor_count,
                    seq=int(row["seq"]),
                    tick_us=int(row["tick_us"]),
                    meter_tick_us=int(row["meter_tick_us"]),
                    mode=int(row["mode"]),
                    scenario_id=int(row["scenario_id"]),
                    phase_id=int(row["phase_id"]),
                    repeat_idx=int(row["repeat_idx"]),
                    flags=int(row["flags"]),
                    power_source=int(row["power_source"]),
                    power_valid=int(row["power_valid"]),
                    temp_max_c=int(row["temp_max_c"]),
                    dropped_total=int(row["dropped_total"]),
                    buf_energy_j=int(row["buf_energy_j"]),
                    ref_limit_w=int(row["ref_limit_w"]),
                    v_bus_v=float(row["v_bus_v"]),
                    i_bus_a=float(row["i_bus_a"]),
                    p_meas_w=float(row["p_meas_w"]),
                    i_cmd_a=tuple(float(row[f"i_cmd_{i}"]) for i in range(motor_count)),
                    i_fb_a=tuple(float(row[f"i_fb_{i}"]) for i in range(motor_count)),
                    w_rotor_radps=tuple(float(row[f"w_rotor_{i}"]) for i in range(motor_count)),
                )
            )
    return frames


def load_legacy_3508_csv(path: Path, motor_count: int = 1) -> List[PowerFrame]:
    """Import legacy CHASSIS 3508_power.csv (columns: np, nc, no -> P, I, w) as PowerFrame list."""
    frames: List[PowerFrame] = []
    with path.open("r", newline="", encoding="utf-8") as fh:
        reader = csv.reader(fh)
        header = next(reader, None)
        if header is None:
            return frames
        start_rows = []
        try:
            float(header[0])
            start_rows.append(header)
        except (TypeError, ValueError):
            pass

        def _append(row: Sequence[str], idx: int) -> None:
            if len(row) < 3:
                return
            try:
                p_w = float(row[0])
                i_a = float(row[1])
                w_radps = float(row[2])
            except ValueError:
                return
            zeros = (0.0,) * (motor_count - 1)
            frames.append(
                PowerFrame(
                    motor_count=motor_count,
                    seq=idx,
                    tick_us=idx * 1000,
                    meter_tick_us=idx * 1000,
                    mode=2,
                    scenario_id=1,
                    phase_id=0,
                    repeat_idx=0,
                    flags=FLAG_RECORDING | FLAG_CHASSIS_ENABLED,
                    power_source=1,
                    power_valid=1,
                    temp_max_c=0,
                    dropped_total=0,
                    buf_energy_j=0,
                    ref_limit_w=0,
                    v_bus_v=24.0,
                    i_bus_a=p_w / 24.0,
                    p_meas_w=p_w,
                    i_cmd_a=(i_a,) + zeros,
                    i_fb_a=(i_a,) + zeros,
                    w_rotor_radps=(w_radps,) + zeros,
                )
            )

        idx = 0
        for row in start_rows:
            _append(row, idx)
            idx += 1
        for row in reader:
            _append(row, idx)
            idx += 1
    return frames


def load_binary_file(path: Path) -> Tuple[List[PowerFrame], Dict[str, int]]:
    decoder = StreamDecoder()
    frames = decoder.feed(path.read_bytes())
    stats = compute_drop_stats(frames)
    stats["crc_errors"] = decoder.crc_errors
    stats["version_errors"] = decoder.version_errors
    return frames, stats
