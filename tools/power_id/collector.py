"""USB CDC binary frame collector with live stats, run metadata, and offline simulation."""

from __future__ import annotations

import argparse
import json
import subprocess
import time
from datetime import datetime
from pathlib import Path
from typing import List, Optional

from .protocol import (
    SCENARIO_NAMES,
    StreamDecoder,
    compute_drop_stats,
    save_frames_csv,
)


def _git_head() -> str:
    try:
        out = subprocess.check_output(["git", "rev-parse", "HEAD"], text=True, stderr=subprocess.DEVNULL)
        return out.strip()
    except Exception:
        return "unknown"


def _create_run_dir(base_dir: Path, tag: str) -> Path:
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    suffix = f"_{tag}" if tag else ""
    run_dir = base_dir / f"run_{stamp}{suffix}"
    run_dir.mkdir(parents=True, exist_ok=True)
    return run_dir


def collect_from_serial(
    *,
    port: str,
    baud: int,
    duration_s: float,
    out_dir: Path,
    tag: str,
    notes: str,
    battery_v: Optional[float],
    surface: str,
    meter_name: str,
) -> Path:
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise SystemExit("pyserial is required for live capture: pip install pyserial") from exc

    run_dir = _create_run_dir(out_dir, tag)
    bin_path = run_dir / "frames.bin"
    csv_path = run_dir / "frames.csv"
    meta_path = run_dir / "meta.json"

    decoder = StreamDecoder()
    frames = []
    start = time.monotonic()
    last_print = start

    print(f"Opening {port} @ {baud} bps -> {run_dir}")
    print("Press Ctrl+C to stop and finalize CSV/meta.json.")

    with serial.Serial(port=port, baudrate=baud, timeout=0.05) as ser, bin_path.open("wb") as raw_fh:
        try:
            while True:
                now = time.monotonic()
                if duration_s > 0.0 and (now - start) >= duration_s:
                    break
                chunk = ser.read(4096)
                if not chunk:
                    continue
                raw_fh.write(chunk)
                decoded = decoder.feed(chunk)
                frames.extend(decoded)

                if now - last_print >= 1.0 and frames:
                    last = frames[-1]
                    elapsed = max(1e-3, now - start)
                    rate = len(frames) / elapsed
                    sc_name = SCENARIO_NAMES.get(last.scenario_id, f"S{last.scenario_id}")
                    print(
                        f"[{elapsed:6.1f}s] frames={len(frames)} rate={rate:6.1f}Hz "
                        f"crc_err={decoder.crc_errors} drop={last.dropped_total} "
                        f"sc={sc_name}(p{last.phase_id}/r{last.repeat_idx}) "
                        f"P={last.p_meas_w:6.1f}W V={last.v_bus_v:4.1f}V T={last.temp_max_c}C"
                    )
                    last_print = now
        except KeyboardInterrupt:
            print("\nCapture interrupted by user; saving collected frames...")

    drop_stats = compute_drop_stats(frames)
    drop_stats["crc_errors"] = decoder.crc_errors
    drop_stats["version_errors"] = decoder.version_errors
    if frames:
        save_frames_csv(frames, csv_path)

    meta = {
        "captured_at": datetime.now().isoformat(),
        "git_head": _git_head(),
        "port": port,
        "baud": baud,
        "duration_s": round(time.monotonic() - start, 3),
        "tag": tag,
        "notes": notes,
        "battery_start_v": battery_v,
        "surface": surface,
        "meter_name": meter_name,
        "stats": drop_stats,
        "files": {
            "bin": bin_path.name,
            "csv": csv_path.name if frames else None,
        },
    }
    meta_path.write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")
    print(f"Saved {len(frames)} frames to {run_dir} (seq_gaps={drop_stats['seq_gaps']}, crc_err={decoder.crc_errors})")
    return run_dir


def main() -> int:
    parser = argparse.ArgumentParser(description="Collect Power-ID binary frames over USB CDC serial.")
    parser.add_argument("--port", required=True, help="USB CDC serial port (e.g. COM7)")
    parser.add_argument("--baud", type=int, default=921600, help="Nominal baud rate (ignored by USB CDC)")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop automatically after N seconds (0=manual)")
    parser.add_argument("--out-dir", type=Path, default=Path("captures/power_id"))
    parser.add_argument("--tag", default="")
    parser.add_argument("--notes", default="")
    parser.add_argument("--battery-v", type=float, default=None)
    parser.add_argument("--surface", default="unknown")
    parser.add_argument("--meter", default="uart_meter")
    args = parser.parse_args()

    collect_from_serial(
        port=args.port,
        baud=args.baud,
        duration_s=args.duration,
        out_dir=args.out_dir,
        tag=args.tag,
        notes=args.notes,
        battery_v=args.battery_v,
        surface=args.surface,
        meter_name=args.meter,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
