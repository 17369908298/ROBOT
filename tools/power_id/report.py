"""Report generator and CLI for aligning, fitting, comparing, and exporting Model A coeffs."""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Optional

import numpy as np

from .align import (
    apply_power_lag,
    clean_dataset,
    estimate_power_from_buffer_energy,
    estimate_power_lag_samples,
    frames_to_arrays,
)
from .fit import COEFF_NAMES, FitConfig, FitResult, fit_dataset, format_cpp_snippet, predict_power
from .protocol import (
    compute_drop_stats,
    load_binary_file,
    load_frames_csv,
    load_legacy_3508_csv,
)


def _write_plots(
    out_dir: Path,
    time_s: np.ndarray,
    p_meas: np.ndarray,
    p_pred: np.ndarray,
    currents: np.ndarray,
    speeds: np.ndarray,
) -> Optional[Path]:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        return None

    err = p_pred - p_meas
    fig, axes = plt.subplots(2, 2, figsize=(12, 8))

    # Downsample long time series for readable plots.
    stride = max(1, len(time_s) // 4000)
    axes[0, 0].plot(time_s[::stride], p_meas[::stride], label="Measured", linewidth=0.9)
    axes[0, 0].plot(time_s[::stride], p_pred[::stride], label="Predicted", linewidth=0.9, alpha=0.85)
    axes[0, 0].set_title("Power Time Series (W)")
    axes[0, 0].set_xlabel("Time (s)")
    axes[0, 0].legend()
    axes[0, 0].grid(True, alpha=0.3)

    axes[0, 1].hist(err, bins=60, edgecolor="black", alpha=0.75)
    axes[0, 1].set_title(f"Residual Histogram (RMSE={np.sqrt(np.mean(err**2)):.2f} W)")
    axes[0, 1].set_xlabel("P_pred - P_meas (W)")
    axes[0, 1].grid(True, alpha=0.3)

    i_rms = np.sqrt(np.mean(currents**2, axis=1))
    axes[1, 0].scatter(i_rms[::stride], err[::stride], s=4, alpha=0.4)
    axes[1, 0].axhline(0.0, color="red", linewidth=0.8)
    axes[1, 0].set_title("Residual vs RMS Motor Current")
    axes[1, 0].set_xlabel("RMS I (A)")
    axes[1, 0].set_ylabel("Residual (W)")
    axes[1, 0].grid(True, alpha=0.3)

    w_abs = np.mean(np.abs(speeds), axis=1)
    axes[1, 1].scatter(w_abs[::stride], err[::stride], s=4, alpha=0.4)
    axes[1, 1].axhline(0.0, color="red", linewidth=0.8)
    axes[1, 1].set_title("Residual vs Mean |Rotor Speed|")
    axes[1, 1].set_xlabel("|w| (rad/s)")
    axes[1, 1].set_ylabel("Residual (W)")
    axes[1, 1].grid(True, alpha=0.3)

    fig.tight_layout()
    plot_path = out_dir / "fit_report.png"
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)
    return plot_path


def render_markdown_report(
    result: FitResult,
    *,
    source_path: str,
    clean_stats: dict,
    drop_stats: dict,
    lag_samples: int,
    lag_corr: float,
    buf_check: dict,
    compare_fb: Optional[FitResult] = None,
) -> str:
    lines = [
        "# Power Model A Fitting Report",
        "",
        f"- Source: `{source_path}`",
        f"- Frames: {drop_stats.get('frames', 0)}, seq gaps: {drop_stats.get('seq_gaps', 0)}, "
        f"board dropped: {drop_stats.get('board_dropped', 0)}",
        f"- Cleaned: kept {clean_stats['kept_samples']} / {clean_stats['input_samples']} "
        f"(dropped {clean_stats['dropped_samples']})",
        f"- Lag alignment: {lag_samples} samples (corr={lag_corr:.4f})",
        f"- Condition number: {result.diagnostics['condition_number']:.3e}",
        "",
        "## Coefficients",
        "",
        "| Name | Value |",
        "| --- | --- |",
    ]
    for name, val in zip(COEFF_NAMES, result.coeffs):
        lines.append(f"| `{name}` | `{val:.9f}` |")

    lines.extend(["", "## Summary Metrics", ""])
    tm = result.train_metrics
    lines.append(
        f"- **Train**: N={tm['n_samples']}, RMSE={tm['rmse_w']:.3f} W, MAE={tm['mae_w']:.3f} W, "
        f"P95={tm['p95_abs_err_w']:.3f} W, Max={tm['max_abs_err_w']:.3f} W, R2={tm['r2']:.4f}"
    )
    if result.holdout_metrics:
        hm = result.holdout_metrics
        lines.append(
            f"- **Holdout**: N={hm['n_samples']}, RMSE={hm['rmse_w']:.3f} W, MAE={hm['mae_w']:.3f} W, "
            f"P95={hm['p95_abs_err_w']:.3f} W, Max={hm['max_abs_err_w']:.3f} W, R2={hm['r2']:.4f}"
        )
    if compare_fb is not None:
        lines.append(
            f"- **I_fb comparison**: Train RMSE={compare_fb.train_metrics['rmse_w']:.3f} W "
            f"(vs {result.config['current_source']} RMSE={tm['rmse_w']:.3f} W)"
        )
    if buf_check.get("windows", 0) > 0:
        lines.append(
            f"- **Referee buffer check**: {buf_check['windows']} windows, "
            f"mean_err={buf_check['mean_error_w']:.2f} W, rmse={buf_check['rmse_w']:.2f} W"
        )

    if result.per_scenario_metrics:
        lines.extend(
            [
                "",
                "## Per-Scenario Metrics",
                "",
                "| Scenario | N | RMSE (W) | P95 (W) | Max (W) | R2 |",
                "| --- | --- | --- | --- | --- | --- |",
            ]
        )
        for name, m in result.per_scenario_metrics.items():
            lines.append(
                f"| {name} | {m['n_samples']} | {m['rmse_w']:.3f} | "
                f"{m['p95_abs_err_w']:.3f} | {m['max_abs_err_w']:.3f} | {m['r2']:.4f} |"
            )

    if result.loso_metrics:
        lines.extend(
            [
                "",
                "## Leave-One-Scenario-Out (LOSO)",
                "",
                "| Validation Scenario | N | RMSE (W) | P95 (W) | R2 |",
                "| --- | --- | --- | --- | --- |",
            ]
        )
        for name, m in result.loso_metrics.items():
            lines.append(
                f"| {name} | {m['n_samples']} | {m['rmse_w']:.3f} | "
                f"{m['p95_abs_err_w']:.3f} | {m['r2']:.4f} |"
            )

    if result.temp_bucket_coeffs:
        lines.extend(
            [
                "",
                "## Temperature Buckets (c4 copper-loss drift)",
                "",
                "| Bucket | N | c4 (Ohm equiv) |",
                "| --- | --- | --- |",
            ]
        )
        for bucket, info in result.temp_bucket_coeffs.items():
            lines.append(f"| {bucket} | {info['n_samples']} | {info['c4_ohm_equiv']:.6f} |")

    if result.warnings:
        lines.extend(["", "## Warnings", ""])
        for w in result.warnings:
            lines.append(f"- {w}")

    lines.extend(["", "## C++ Config Snippet", "", "```cpp", format_cpp_snippet(result, source_path), "```", ""])
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Fit CHASSIS Model A motor power coefficients.")
    parser.add_argument("input", type=Path, help="Input frames.bin, frames.csv, or legacy 3508_power.csv")
    parser.add_argument("--out-dir", type=Path, default=None, help="Output directory for report & plots")
    parser.add_argument("--legacy-3508", action="store_true", help="Parse input as legacy (P, I, w) CSV")
    parser.add_argument("--signed-speed-loss", action="store_true", help="Use w instead of |w|")
    parser.add_argument("--credit-regen", action="store_true", help="Credit negative motor power")
    parser.add_argument("--current-source", choices=("cmd", "fb"), default="cmd")
    parser.add_argument("--solver", choices=("ols", "ridge", "huber"), default="huber")
    parser.add_argument("--ridge-alpha", type=float, default=1e-3)
    parser.add_argument("--no-bounds", action="store_true", help="Disable physical non-negativity bounds")
    parser.add_argument("--max-lag", type=int, default=40, help="Max sample lag search window (0 to disable)")
    parser.add_argument("--holdout", type=str, default="7", help="Comma-separated scenario IDs held out")
    parser.add_argument("--no-plot", action="store_true")
    parser.add_argument("--compare-fb", action="store_true", help="Also fit using i_fb_a for comparison")
    args = parser.parse_args()

    out_dir = args.out_dir or (args.input.parent / "report")
    out_dir.mkdir(parents=True, exist_ok=True)

    if args.legacy_3508:
        frames = load_legacy_3508_csv(args.input)
        drop_stats = compute_drop_stats(frames)
    elif args.input.suffix.lower() == ".bin":
        frames, drop_stats = load_binary_file(args.input)
    else:
        frames = load_frames_csv(args.input)
        drop_stats = compute_drop_stats(frames)

    ds_raw = frames_to_arrays(frames)
    ds_clean, clean_stats = clean_dataset(ds_raw, require_recording=not args.legacy_3508)
    if ds_clean.num_samples < 10:
        raise SystemExit(f"Not enough valid samples after cleaning: {ds_clean.num_samples}")

    lag = 0
    corr = 0.0
    if args.max_lag > 0 and not args.legacy_3508:
        lag, corr = estimate_power_lag_samples(
            ds_clean, current_source=args.current_source, max_lag_samples=args.max_lag
        )
        ds_aligned = apply_power_lag(ds_clean, lag)
    else:
        ds_aligned = ds_clean

    buf_check = estimate_power_from_buffer_energy(ds_aligned) if not args.legacy_3508 else {"windows": 0}
    holdouts = tuple(int(x.strip()) for x in args.holdout.split(",") if x.strip())

    cfg = FitConfig(
        absolute_speed_loss=not args.signed_speed_loss,
        credit_regeneration=args.credit_regen,
        current_source=args.current_source,
        solver=args.solver,
        ridge_alpha=args.ridge_alpha,
        enforce_physical_bounds=not args.no_bounds,
        holdout_scenarios=holdouts,
    )
    result = fit_dataset(ds_aligned, cfg)

    compare_fb: Optional[FitResult] = None
    if args.compare_fb and not args.legacy_3508:
        fb_cfg = FitConfig(
            absolute_speed_loss=cfg.absolute_speed_loss,
            credit_regeneration=cfg.credit_regeneration,
            current_source="fb",
            solver=cfg.solver,
            ridge_alpha=cfg.ridge_alpha,
            enforce_physical_bounds=cfg.enforce_physical_bounds,
            holdout_scenarios=cfg.holdout_scenarios,
        )
        compare_fb = fit_dataset(ds_aligned, fb_cfg)

    json_path = out_dir / "fit_result.json"
    json_path.write_text(
        json.dumps(
            {
                "source": str(args.input),
                "drop_stats": drop_stats,
                "clean_stats": clean_stats,
                "lag_samples": lag,
                "lag_corr": corr,
                "buffer_check": buf_check,
                "result": result.__dict__,
                "compare_fb": compare_fb.__dict__ if compare_fb else None,
            },
            indent=2,
            ensure_ascii=False,
        ),
        encoding="utf-8",
    )

    md_text = render_markdown_report(
        result,
        source_path=str(args.input),
        clean_stats=clean_stats,
        drop_stats=drop_stats,
        lag_samples=lag,
        lag_corr=corr,
        buf_check=buf_check,
        compare_fb=compare_fb,
    )
    md_path = out_dir / "report.md"
    md_path.write_text(md_text, encoding="utf-8")

    if not args.no_plot:
        currents = ds_aligned.i_cmd_a if cfg.current_source == "cmd" else ds_aligned.i_fb_a
        p_pred = predict_power(
            result.coeffs,
            currents,
            ds_aligned.w_rotor_radps,
            absolute_speed_loss=cfg.absolute_speed_loss,
            credit_regeneration=cfg.credit_regeneration,
            fixed_power_w=cfg.fixed_power_w,
        )
        _write_plots(out_dir, ds_aligned.time_s, ds_aligned.p_meas_w, p_pred, currents, ds_aligned.w_rotor_radps)

    print(f"Wrote {md_path} and {json_path}")
    print(format_cpp_snippet(result, str(args.input)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
