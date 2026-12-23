"""Data cleaning, time-lag alignment, and referee buffer-energy cross-check."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .protocol import (
    FLAG_CHASSIS_ENABLED,
    FLAG_MOTOR_OFFLINE,
    FLAG_POWER_FAULT,
    FLAG_POWER_LIMITED,
    FLAG_RECORDING,
    FLAG_SAFETY_ABORT,
    PowerFrame,
)


@dataclass
class DatasetArrays:
    """Columnar numpy representation ready for alignment and fitting."""

    seq: np.ndarray
    time_s: np.ndarray
    meter_time_s: np.ndarray
    mode: np.ndarray
    scenario_id: np.ndarray
    phase_id: np.ndarray
    repeat_idx: np.ndarray
    flags: np.ndarray
    power_source: np.ndarray
    power_valid: np.ndarray
    temp_max_c: np.ndarray
    buf_energy_j: np.ndarray
    ref_limit_w: np.ndarray
    v_bus_v: np.ndarray
    i_bus_a: np.ndarray
    p_meas_w: np.ndarray
    i_cmd_a: np.ndarray  # shape (M, N)
    i_fb_a: np.ndarray  # shape (M, N)
    w_rotor_radps: np.ndarray  # shape (M, N)

    @property
    def num_samples(self) -> int:
        return int(self.p_meas_w.shape[0])

    @property
    def motor_count(self) -> int:
        return int(self.i_cmd_a.shape[1])

    def slice_mask(self, mask: np.ndarray) -> "DatasetArrays":
        return DatasetArrays(
            seq=self.seq[mask],
            time_s=self.time_s[mask],
            meter_time_s=self.meter_time_s[mask],
            mode=self.mode[mask],
            scenario_id=self.scenario_id[mask],
            phase_id=self.phase_id[mask],
            repeat_idx=self.repeat_idx[mask],
            flags=self.flags[mask],
            power_source=self.power_source[mask],
            power_valid=self.power_valid[mask],
            temp_max_c=self.temp_max_c[mask],
            buf_energy_j=self.buf_energy_j[mask],
            ref_limit_w=self.ref_limit_w[mask],
            v_bus_v=self.v_bus_v[mask],
            i_bus_a=self.i_bus_a[mask],
            p_meas_w=self.p_meas_w[mask],
            i_cmd_a=self.i_cmd_a[mask],
            i_fb_a=self.i_fb_a[mask],
            w_rotor_radps=self.w_rotor_radps[mask],
        )


def frames_to_arrays(frames: Sequence[PowerFrame]) -> DatasetArrays:
    if not frames:
        raise ValueError("empty frame sequence")
    tick0 = frames[0].tick_us
    # Handle 32-bit microsecond wrap-around safely.
    time_s = np.array([((f.tick_us - tick0) & 0xFFFFFFFF) * 1e-6 for f in frames], dtype=np.float64)
    meter_s = np.array(
        [((f.meter_tick_us - tick0) & 0xFFFFFFFF) * 1e-6 for f in frames], dtype=np.float64
    )
    return DatasetArrays(
        seq=np.array([f.seq for f in frames], dtype=np.int64),
        time_s=time_s,
        meter_time_s=meter_s,
        mode=np.array([f.mode for f in frames], dtype=np.uint8),
        scenario_id=np.array([f.scenario_id for f in frames], dtype=np.uint8),
        phase_id=np.array([f.phase_id for f in frames], dtype=np.uint8),
        repeat_idx=np.array([f.repeat_idx for f in frames], dtype=np.uint8),
        flags=np.array([f.flags for f in frames], dtype=np.uint8),
        power_source=np.array([f.power_source for f in frames], dtype=np.uint8),
        power_valid=np.array([f.power_valid for f in frames], dtype=np.uint8),
        temp_max_c=np.array([f.temp_max_c for f in frames], dtype=np.uint8),
        buf_energy_j=np.array([f.buf_energy_j for f in frames], dtype=np.float64),
        ref_limit_w=np.array([f.ref_limit_w for f in frames], dtype=np.float64),
        v_bus_v=np.array([f.v_bus_v for f in frames], dtype=np.float64),
        i_bus_a=np.array([f.i_bus_a for f in frames], dtype=np.float64),
        p_meas_w=np.array([f.p_meas_w for f in frames], dtype=np.float64),
        i_cmd_a=np.array([f.i_cmd_a for f in frames], dtype=np.float64),
        i_fb_a=np.array([f.i_fb_a for f in frames], dtype=np.float64),
        w_rotor_radps=np.array([f.w_rotor_radps for f in frames], dtype=np.float64),
    )


def clean_dataset(
    ds: DatasetArrays,
    *,
    require_recording: bool = True,
    exclude_limited: bool = True,
    exclude_faults: bool = True,
    max_temp_c: Optional[int] = None,
    min_voltage_v: Optional[float] = None,
    max_voltage_v: Optional[float] = None,
    p_abs_max_w: float = 1000.0,
) -> Tuple[DatasetArrays, Dict[str, int]]:
    """Filter invalid, non-finite, faulted, limited, or out-of-range frames."""
    mask = (ds.power_valid != 0) & np.isfinite(ds.p_meas_w) & (np.abs(ds.p_meas_w) <= p_abs_max_w)
    mask &= np.all(np.isfinite(ds.i_cmd_a), axis=1)
    mask &= np.all(np.isfinite(ds.i_fb_a), axis=1)
    mask &= np.all(np.isfinite(ds.w_rotor_radps), axis=1)
    if require_recording:
        mask &= (ds.flags & FLAG_RECORDING) != 0
    if exclude_limited:
        mask &= (ds.flags & FLAG_POWER_LIMITED) == 0
    if exclude_faults:
        bad = FLAG_POWER_FAULT | FLAG_SAFETY_ABORT | FLAG_MOTOR_OFFLINE
        mask &= (ds.flags & bad) == 0
    if max_temp_c is not None:
        mask &= ds.temp_max_c <= max_temp_c
    if min_voltage_v is not None:
        mask &= ds.v_bus_v >= min_voltage_v
    if max_voltage_v is not None:
        mask &= ds.v_bus_v <= max_voltage_v

    stats = {
        "input_samples": ds.num_samples,
        "kept_samples": int(np.sum(mask)),
        "dropped_samples": int(ds.num_samples - np.sum(mask)),
    }
    return ds.slice_mask(mask), stats


def estimate_power_lag_samples(
    ds: DatasetArrays,
    *,
    current_source: str = "cmd",
    max_lag_samples: int = 40,
) -> Tuple[int, float]:
    """
    Estimate sample lag `k` where p_meas[t + k] aligns best with motor proxy power[t].

    Positive lag means power meter measurement lags behind control tick (common with
    UART transport + meter internal averaging filter).
    """
    if ds.num_samples < 2 * max_lag_samples + 10:
        return 0, 0.0
    currents = ds.i_cmd_a if current_source == "cmd" else ds.i_fb_a
    # Simple physical proxy: sum(max(0, Kt*I*w) + R*I^2) without needing fitted coeffs.
    proxy = np.sum(np.maximum(0.0, 0.016 * currents * ds.w_rotor_radps) + 0.115 * currents**2, axis=1)
    p = ds.p_meas_w
    proxy_z = proxy - np.mean(proxy)
    p_z = p - np.mean(p)
    denom = float(np.linalg.norm(proxy_z) * np.linalg.norm(p_z))
    if denom < 1e-9:
        return 0, 0.0

    best_lag = 0
    best_corr = -1.0
    for lag in range(-max_lag_samples, max_lag_samples + 1):
        if lag > 0:
            a = proxy_z[:-lag]
            b = p_z[lag:]
        elif lag < 0:
            a = proxy_z[-lag:]
            b = p_z[:lag]
        else:
            a = proxy_z
            b = p_z
        d = float(np.linalg.norm(a) * np.linalg.norm(b))
        if d < 1e-9:
            continue
        corr = float(np.dot(a, b) / d)
        if corr > best_corr:
            best_corr = corr
            best_lag = lag
    return best_lag, best_corr


def apply_power_lag(ds: DatasetArrays, lag_samples: int) -> DatasetArrays:
    """Shift p_meas_w (and bus signals) backward by `lag_samples` to align with tick_us."""
    if lag_samples == 0:
        return ds
    n = ds.num_samples
    if abs(lag_samples) >= n:
        raise ValueError(f"lag_samples={lag_samples} exceeds sample count={n}")
    if lag_samples > 0:
        keep_x = slice(0, n - lag_samples)
        keep_y = slice(lag_samples, n)
    else:
        k = -lag_samples
        keep_x = slice(k, n)
        keep_y = slice(0, n - k)
    return DatasetArrays(
        seq=ds.seq[keep_x],
        time_s=ds.time_s[keep_x],
        meter_time_s=ds.meter_time_s[keep_y],
        mode=ds.mode[keep_x],
        scenario_id=ds.scenario_id[keep_x],
        phase_id=ds.phase_id[keep_x],
        repeat_idx=ds.repeat_idx[keep_x],
        flags=ds.flags[keep_x],
        power_source=ds.power_source[keep_y],
        power_valid=ds.power_valid[keep_y],
        temp_max_c=ds.temp_max_c[keep_x],
        buf_energy_j=ds.buf_energy_j[keep_x],
        ref_limit_w=ds.ref_limit_w[keep_x],
        v_bus_v=ds.v_bus_v[keep_y],
        i_bus_a=ds.i_bus_a[keep_y],
        p_meas_w=ds.p_meas_w[keep_y],
        i_cmd_a=ds.i_cmd_a[keep_x],
        i_fb_a=ds.i_fb_a[keep_x],
        w_rotor_radps=ds.w_rotor_radps[keep_x],
    )


def estimate_power_from_buffer_energy(
    ds: DatasetArrays,
    *,
    buffer_max_j: float = 60.0,
    min_window_s: float = 0.2,
) -> Dict[str, object]:
    """
    Cross-check power using referee 0x0202 energy balance on unsaturated windows only:
        P_avg ~= P_limit - (E_end - E_start) / dt
    """
    if ds.num_samples < 2:
        return {"windows": 0, "mean_error_w": None}
    valid = (
        (ds.ref_limit_w > 0.0)
        & (ds.buf_energy_j > 1.0)
        & (ds.buf_energy_j < buffer_max_j - 1.0)
        & ((ds.flags & FLAG_CHASSIS_ENABLED) != 0)
    )
    windows: List[Dict[str, float]] = []
    i = 0
    n = ds.num_samples
    while i < n:
        if not valid[i]:
            i += 1
            continue
        j = i
        while j < n and valid[j] and ds.ref_limit_w[j] == ds.ref_limit_w[i]:
            j += 1
        dt = float(ds.time_s[j - 1] - ds.time_s[i])
        if dt >= min_window_s:
            de = float(ds.buf_energy_j[j - 1] - ds.buf_energy_j[i])
            p_buf_est = float(ds.ref_limit_w[i] - de / dt)
            p_meas_avg = float(np.mean(ds.p_meas_w[i:j]))
            windows.append(
                {
                    "dt_s": dt,
                    "p_limit_w": float(ds.ref_limit_w[i]),
                    "p_buf_est_w": p_buf_est,
                    "p_meas_avg_w": p_meas_avg,
                    "err_w": p_meas_avg - p_buf_est,
                }
            )
        i = j
    if not windows:
        return {"windows": 0, "mean_error_w": None, "details": []}
    errs = np.array([w["err_w"] for w in windows], dtype=np.float64)
    return {
        "windows": len(windows),
        "mean_error_w": float(np.mean(errs)),
        "rmse_w": float(np.sqrt(np.mean(errs**2))),
        "details": windows,
    }
