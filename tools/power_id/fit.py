"""Multi-variant fitting, physical constraints, collinearity diagnostics, and LOSO validation."""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
from scipy.optimize import least_squares

from .align import DatasetArrays
from .protocol import SCENARIO_NAMES

COEFF_NAMES = ("c0_const", "c1_I", "c2_w_loss", "c3_Iw", "c4_I2", "c5_w2")


@dataclass
class FitConfig:
    absolute_speed_loss: bool = True
    credit_regeneration: bool = False
    current_source: str = "cmd"  # "cmd" or "fb"
    solver: str = "huber"  # "ols", "ridge", "huber"
    ridge_alpha: float = 1e-3
    huber_f_scale: float = 5.0
    enforce_physical_bounds: bool = True
    fixed_power_w: float = 0.0
    holdout_scenarios: Tuple[int, ...] = (7,)


@dataclass
class FitMetrics:
    n_samples: int
    rmse_w: float
    mae_w: float
    p95_abs_err_w: float
    max_abs_err_w: float
    r2: float
    energy_error_pct: Optional[float]


@dataclass
class FitResult:
    config: Dict[str, object]
    coeffs: List[float]
    train_metrics: Dict[str, object]
    holdout_metrics: Optional[Dict[str, object]]
    per_scenario_metrics: Dict[str, Dict[str, object]]
    loso_metrics: Dict[str, Dict[str, object]]
    temp_bucket_coeffs: Dict[str, Dict[str, object]]
    diagnostics: Dict[str, object]
    warnings: List[str]


def build_motor_features(
    currents: np.ndarray,
    speeds: np.ndarray,
    *,
    absolute_speed_loss: bool,
) -> np.ndarray:
    """Return tensor of shape (M, N, 6) matching PowerControlBase::EstimatePower."""
    w_loss = np.abs(speeds) if absolute_speed_loss else speeds
    ones = np.ones_like(currents)
    return np.stack(
        [ones, currents, w_loss, currents * speeds, currents**2, speeds**2],
        axis=-1,
    )


def predict_power(
    coeffs: Sequence[float],
    currents: np.ndarray,
    speeds: np.ndarray,
    *,
    absolute_speed_loss: bool,
    credit_regeneration: bool,
    fixed_power_w: float = 0.0,
) -> np.ndarray:
    c = np.asarray(coeffs, dtype=np.float64)
    phi = build_motor_features(currents, speeds, absolute_speed_loss=absolute_speed_loss)
    per_motor = np.tensordot(phi, c, axes=([-1], [0]))  # shape (M, N)
    if not credit_regeneration:
        per_motor = np.maximum(0.0, per_motor)
    return fixed_power_w + np.sum(per_motor, axis=1)


def compute_metrics(y_true: np.ndarray, y_pred: np.ndarray, time_s: Optional[np.ndarray] = None) -> FitMetrics:
    err = y_pred - y_true
    abs_err = np.abs(err)
    rmse = float(np.sqrt(np.mean(err**2)))
    mae = float(np.mean(abs_err))
    p95 = float(np.percentile(abs_err, 95))
    max_err = float(np.max(abs_err))
    ss_res = float(np.sum(err**2))
    ss_tot = float(np.sum((y_true - np.mean(y_true)) ** 2))
    r2 = 1.0 - ss_res / ss_tot if ss_tot > 1e-12 else 0.0

    energy_pct: Optional[float] = None
    if time_s is not None and len(time_s) >= 2:
        dt = np.diff(time_s)
        valid_dt = (dt > 0.0) & (dt < 0.1)
        if np.any(valid_dt):
            e_true = float(np.sum(0.5 * (y_true[:-1][valid_dt] + y_true[1:][valid_dt]) * dt[valid_dt]))
            e_pred = float(np.sum(0.5 * (y_pred[:-1][valid_dt] + y_pred[1:][valid_dt]) * dt[valid_dt]))
            if abs(e_true) > 1.0:
                energy_pct = 100.0 * (e_pred - e_true) / e_true

    return FitMetrics(
        n_samples=int(len(y_true)),
        rmse_w=rmse,
        mae_w=mae,
        p95_abs_err_w=p95,
        max_abs_err_w=max_err,
        r2=float(r2),
        energy_error_pct=energy_pct,
    )


def compute_collinearity(phi_sum: np.ndarray) -> Dict[str, object]:
    """Compute condition number and VIF on aggregated motor design matrix (M, 6)."""
    # Scale columns (skip constant term for VIF) to inspect conditioning.
    norms = np.linalg.norm(phi_sum, axis=0)
    safe_norms = np.where(norms > 1e-12, norms, 1.0)
    scaled = phi_sum / safe_norms
    cond = float(np.linalg.cond(scaled))

    vifs: Dict[str, float] = {}
    for j in range(1, phi_sum.shape[1]):
        cols = [k for k in range(phi_sum.shape[1]) if k != j]
        xj = phi_sum[:, j]
        x_other = phi_sum[:, cols]
        coef, *_ = np.linalg.lstsq(x_other, xj, rcond=None)
        pred = x_other @ coef
        ss_res = float(np.sum((xj - pred) ** 2))
        ss_tot = float(np.sum((xj - np.mean(xj)) ** 2))
        if ss_tot < 1e-12:
            vifs[COEFF_NAMES[j]] = float("inf")
        else:
            r2 = max(0.0, min(1.0, 1.0 - ss_res / ss_tot))
            vifs[COEFF_NAMES[j]] = float("inf") if (1.0 - r2) < 1e-9 else float(1.0 / (1.0 - r2))
    return {"condition_number": cond, "vif": vifs}


def solve_coeffs(
    currents: np.ndarray,
    speeds: np.ndarray,
    p_target: np.ndarray,
    cfg: FitConfig,
) -> np.ndarray:
    """Solve 6 motor coefficients under configured loss/bounds/regeneration model."""
    phi = build_motor_features(currents, speeds, absolute_speed_loss=cfg.absolute_speed_loss)
    phi_sum = np.sum(phi, axis=1)  # (M, 6)
    y = p_target - cfg.fixed_power_w

    # Warm-start via linear ridge/OLS on linear sum model.
    if cfg.ridge_alpha > 0.0 and cfg.solver == "ridge":
        reg = np.eye(6) * cfg.ridge_alpha
        reg[0, 0] = 0.0
        x0 = np.linalg.solve(phi_sum.T @ phi_sum + reg, phi_sum.T @ y)
    else:
        x0, *_ = np.linalg.lstsq(phi_sum, y, rcond=None)

    if cfg.enforce_physical_bounds:
        lb = np.array([0.0, -np.inf, 0.0, -np.inf, 0.0, 0.0], dtype=np.float64)
        ub = np.array([np.inf, np.inf, np.inf, np.inf, np.inf, np.inf], dtype=np.float64)
        x0 = np.maximum(x0, lb + np.where(np.isfinite(lb), 1e-7, 0.0))
    else:
        lb = np.full(6, -np.inf, dtype=np.float64)
        ub = np.full(6, np.inf, dtype=np.float64)

    # Fast closed-form path only for unconstrained OLS/Ridge with credit_regeneration=True.
    if cfg.credit_regeneration and not cfg.enforce_physical_bounds and cfg.solver in ("ols", "ridge"):
        return x0

    loss_name = "soft_l1" if cfg.solver == "huber" else "linear"
    reg_sqrt = np.sqrt(cfg.ridge_alpha) if cfg.solver == "ridge" and cfg.ridge_alpha > 0.0 else 0.0

    def residual(c: np.ndarray) -> np.ndarray:
        per_motor = np.tensordot(phi, c, axes=([-1], [0]))
        if not cfg.credit_regeneration:
            per_motor = np.maximum(0.0, per_motor)
        r = np.sum(per_motor, axis=1) - y
        if reg_sqrt > 0.0:
            return np.concatenate([r, reg_sqrt * c[1:]])
        return r

    res = least_squares(
        residual,
        x0,
        bounds=(lb, ub),
        loss=loss_name,
        f_scale=cfg.huber_f_scale,
        max_nfev=400,
    )
    return res.x


def _select_currents(ds: DatasetArrays, source: str) -> np.ndarray:
    if source == "cmd":
        return ds.i_cmd_a
    if source == "fb":
        return ds.i_fb_a
    raise ValueError(f"current_source must be 'cmd' or 'fb', got {source}")


def fit_dataset(ds: DatasetArrays, cfg: FitConfig) -> FitResult:
    currents = _select_currents(ds, cfg.current_source)
    speeds = ds.w_rotor_radps

    holdout_mask = np.isin(ds.scenario_id, cfg.holdout_scenarios)
    train_mask = ~holdout_mask
    if not np.any(train_mask):
        # Fallback if dataset only contains holdout scenarios (e.g. legacy single-file CSV).
        train_mask = np.ones(ds.num_samples, dtype=bool)
        holdout_mask = np.zeros(ds.num_samples, dtype=bool)

    coeffs = solve_coeffs(currents[train_mask], speeds[train_mask], ds.p_meas_w[train_mask], cfg)
    pred_all = predict_power(
        coeffs,
        currents,
        speeds,
        absolute_speed_loss=cfg.absolute_speed_loss,
        credit_regeneration=cfg.credit_regeneration,
        fixed_power_w=cfg.fixed_power_w,
    )

    train_m = asdict(compute_metrics(ds.p_meas_w[train_mask], pred_all[train_mask], ds.time_s[train_mask]))
    holdout_m: Optional[Dict[str, object]] = None
    if np.any(holdout_mask):
        holdout_m = asdict(
            compute_metrics(ds.p_meas_w[holdout_mask], pred_all[holdout_mask], ds.time_s[holdout_mask])
        )

    per_scenario: Dict[str, Dict[str, object]] = {}
    unique_scenarios = sorted(int(s) for s in np.unique(ds.scenario_id))
    for sid in unique_scenarios:
        sm = ds.scenario_id == sid
        name = SCENARIO_NAMES.get(sid, f"S{sid}")
        per_scenario[name] = asdict(compute_metrics(ds.p_meas_w[sm], pred_all[sm], ds.time_s[sm]))

    # Leave-One-Scenario-Out cross validation (only when >= 2 scenarios exist).
    loso: Dict[str, Dict[str, object]] = {}
    if len(unique_scenarios) >= 2:
        for sid in unique_scenarios:
            val_m = ds.scenario_id == sid
            tr_m = ~val_m
            if int(np.sum(tr_m)) < 20 or int(np.sum(val_m)) < 5:
                continue
            c_fold = solve_coeffs(currents[tr_m], speeds[tr_m], ds.p_meas_w[tr_m], cfg)
            p_val = predict_power(
                c_fold,
                currents[val_m],
                speeds[val_m],
                absolute_speed_loss=cfg.absolute_speed_loss,
                credit_regeneration=cfg.credit_regeneration,
                fixed_power_w=cfg.fixed_power_w,
            )
            name = SCENARIO_NAMES.get(sid, f"S{sid}")
            loso[name] = asdict(compute_metrics(ds.p_meas_w[val_m], p_val, ds.time_s[val_m]))

    # Temperature buckets to quantify copper resistance drift c4(T).
    temp_buckets: Dict[str, Dict[str, object]] = {}
    for label, lo, hi in [("lt35C", 1, 35), ("35to50C", 35, 50), ("ge50C", 50, 200)]:
        bm = train_mask & (ds.temp_max_c >= lo) & (ds.temp_max_c < hi)
        if int(np.sum(bm)) >= 100:
            c_b = solve_coeffs(currents[bm], speeds[bm], ds.p_meas_w[bm], cfg)
            temp_buckets[label] = {
                "n_samples": int(np.sum(bm)),
                "coeffs": [float(v) for v in c_b],
                "c4_ohm_equiv": float(c_b[4]),
            }

    phi_train = np.sum(
        build_motor_features(
            currents[train_mask], speeds[train_mask], absolute_speed_loss=cfg.absolute_speed_loss
        ),
        axis=1,
    )
    diag = compute_collinearity(phi_train)

    warnings: List[str] = []
    if float(diag["condition_number"]) > 1e5:
        warnings.append(
            f"High condition number ({diag['condition_number']:.2e}); check excitation diversity."
        )
    if abs(float(coeffs[1])) > 0.2:
        warnings.append(
            f"c1_I={coeffs[1]:.4f} is unusually large; check sign balance or current offset."
        )
    if float(coeffs[4]) <= 1e-6:
        warnings.append("c4_I2 hit near zero; add S2_LowSpeedCurrent pulses to decouple copper loss.")

    return FitResult(
        config=asdict(cfg),
        coeffs=[float(v) for v in coeffs],
        train_metrics=train_m,
        holdout_metrics=holdout_m,
        per_scenario_metrics=per_scenario,
        loso_metrics=loso,
        temp_bucket_coeffs=temp_buckets,
        diagnostics=diag,
        warnings=warnings,
    )


def format_cpp_snippet(result: FitResult, source_label: str = "") -> str:
    c = result.coeffs
    abs_loss = "true" if result.config["absolute_speed_loss"] else "false"
    lines = [
        "// Generated by tools/power_id/report.py",
    ]
    if source_label:
        lines.append(f"// Source: {source_label}")
    lines.append(
        f"// Model: absolute_speed_loss={abs_loss}, "
        f"credit_regeneration={str(bool(result.config['credit_regeneration'])).lower()}, "
        f"current_source={result.config['current_source']}, solver={result.config['solver']}"
    )
    lines.append(
        f"// Train RMSE={result.train_metrics['rmse_w']:.3f} W, R2={result.train_metrics['r2']:.4f}"
    )
    if result.holdout_metrics:
        lines.append(
            f"// Holdout RMSE={result.holdout_metrics['rmse_w']:.3f} W, "
            f"P95={result.holdout_metrics['p95_abs_err_w']:.3f} W"
        )
    lines.append("float coeffs[6]{")
    lines.append(
        f"    {c[0]:.9f}f, {c[1]:.9f}f, {c[2]:.9f}f, "
        f"{c[3]:.9f}f, {c[4]:.9f}f, {c[5]:.9f}f,"
    )
    lines.append("};")
    lines.append(f"bool absolute_speed_loss{{{abs_loss}}};")
    return "\n".join(lines)
