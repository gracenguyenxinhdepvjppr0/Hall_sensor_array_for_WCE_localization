"""Compare Dir-Est, Sec-Der and two hybrids on a 4x4 Hall array.

All methods use the same calibrated field and one ground-truth seed per frame.
Sensor positions and ground-truth XYZ are read directly from their CSVs.
Calibration offsets in uT are converted to mT and correction gains are calculated
as 1 / gain from the gain_Bx/By/Bz columns.
The matching calibrated_moment.csv is read next to the calibration CSV by default.
Use --field-axes Bx or --field-axes Bx By to fit a subset of field components.
LM skips methods that have fewer residuals than the five pose parameters.
Sec-Der applies the five-point spatial Laplacian to both fields, scaled by dx*dy.
Hybrid retains all direct residuals and appends normalized Sec-Der residuals.
Corner + Sec-Der retains only the direct residuals at the four corner sensors.
Timing covers the LM call for each frame. See comparison_summary.csv for both
method-specific scores and scores on samples where all enabled solvers converged.
Figure 1 overlays ground truth and the available estimates in Matplotlib. The
checkboxes show or hide each estimate in the 3D and coordinate plots. The
script also saves the combined PNG and one PNG per method against ground truth.
Use --view-saved to reopen Figure 1 from the saved comparison results.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import numpy as np
import pandas as pd

REPO_ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(REPO_ROOT))

from Calibration.calibrate_metrics import (  # noqa: E402
    AXES,
    SENSOR_AXIS_SIGNS,
    load_sensor_channels,
)
from Optimization import localization_common as localization  # noqa: E402


MAGNETIC_CSV = REPO_ROOT / "Data/Magnetic/Random_data_141226.csv"
GROUND_TRUTH_CSV = REPO_ROOT / "Data/Coordinates/Random_points_coordinates_141226.csv"
SENSOR_POSITIONS_CSV = REPO_ROOT / "Data/Sensors/Hall_sensor_positions_20261214_111114.csv"
SENSOR_CALIBRATION_CSV = REPO_ROOT / "Calibration/calibrated_sensor_parameters.csv"
MOMENT_CSV = REPO_ROOT / "Calibration/calibrated_moment.csv"
OUTPUT_DIR = Path(__file__).resolve().parent / "results_sec_der_dir_est"
METHOD_LABELS = {
    "dir_est": "Dir-Est",
    "sec_der": "Sec-Der",
    "hybrid": "Hybrid",
    "corner_sec_der": "Corner + Sec-Der",
}


def laplacian_4x4(positions_m):
    """Map 16 sensor values to the four interior nodes in array order."""
    x, x_index = np.unique(positions_m[:, 0], return_inverse=True)
    y, y_index = np.unique(positions_m[:, 1], return_inverse=True)
    if len(x) != 4 or len(y) != 4 or np.ptp(positions_m[:, 2]) > 1e-8:
        raise ValueError("Sec-Der requires a planar 4x4 grid aligned with X and Y.")
    dx = x[1] - x[0]
    dy = y[1] - y[0]
    cells = 4 * y_index + x_index
    if (len(np.unique(cells)) != 16 or not np.allclose(np.diff(x), dx, atol=1e-8)
            or not np.allclose(np.diff(y), dy, atol=1e-8)):
        raise ValueError("Sec-Der requires one sensor at each point of a regular 4x4 grid.")

    grid = np.argsort(cells).reshape(4, 4)
    rows = np.arange(4)
    stencil = np.zeros((4, 16))
    x_weight = dy / dx
    y_weight = dx / dy
    stencil[rows, grid[1:-1, :-2].ravel()] = x_weight
    stencil[rows, grid[1:-1, 2:].ravel()] = x_weight
    stencil[rows, grid[:-2, 1:-1].ravel()] = y_weight
    stencil[rows, grid[2:, 1:-1].ravel()] = y_weight
    stencil[rows, grid[1:-1, 1:-1].ravel()] = -2.0 * (x_weight + y_weight)
    return stencil, dx, dy


def hybrid_operator(stencil, direct_indices=None):
    """Append derivative residuals with equal expected block energy for white noise."""
    n_interior, n_sensors = stencil.shape
    direct = np.eye(n_sensors)
    if direct_indices is not None:
        direct = direct[direct_indices]
    # Unit row norms put each derivative channel on the same noise scale as a direct channel.
    normalized = stencil / np.linalg.norm(stencil, axis=1, keepdims=True)
    # Match the summed weight of blocks with different numbers of channels.
    return np.vstack((direct, np.sqrt(len(direct) / n_interior) * normalized))


def run_comparison(corrected, positions_m, moment, initial_states, operators, max_nfev, *, field_axes=None):
    runs = {name: [] for name in operators}
    methods = tuple(operators)
    for index, (sample, seed) in enumerate(zip(corrected, initial_states, strict=True), start=1):
        # Rotate which solver goes first to reduce timing bias from run order.
        first = (index - 1) % len(methods)
        order = methods[first:] + methods[:first]
        for name in order:
            runs[name].append(localization.localize_sample(
                sample, positions_m, moment, SENSOR_AXIS_SIGNS,
                None, 1, max_nfev, seed, field_operator=operators[name], field_axes=field_axes,
            ))
        if index % 500 == 0 or index == len(corrected):
            print(f"Compared {index}/{len(corrected)} samples.", flush=True)
    return runs


def summarize_runs(runs, sample_ids, truth, truth_axes):
    tables = {}
    summaries = {}
    for name, solutions in runs.items():
        poses, axes, diagnostics = zip(*solutions)
        tables[name], summaries[name] = localization.evaluate(
            sample_ids, truth, truth_axes, np.asarray(poses), np.asarray(axes), diagnostics,
        )

    shared = np.logical_and.reduce([table["success"].to_numpy() for table in tables.values()])
    for name, table in tables.items():
        paired = table.loc[shared]
        summaries[name].update(
            method=name,
            n_common_converged=int(shared.sum()),
            common_rmse_position_3d_mm=float(np.sqrt((paired["position_error_mm"]**2).mean())),
            common_rmse_axis_deg=float(np.sqrt((paired["axis_error_deg"]**2).mean())),
            common_rmse_field_uT=float(np.sqrt((paired["field_rmse_uT"]**2).mean())),
            common_convergence_mean_ms=float(paired["optimization_ms"].mean()),
            common_convergence_p95_ms=float(paired["optimization_ms"].quantile(0.95)),
        )
    return tables, summaries


def save_comparison_plot(tables, path=None, dataset_name=None, *, window=False, field_label=None):
    first_method, ground_truth = next(iter(tables.items()))
    heading = f"{METHOD_LABELS[first_method]} vs ground truth" if len(tables) == 1 else "Position comparison"
    sample_ids = pd.to_numeric(ground_truth["sample_id"], errors="coerce").to_numpy(dtype=float)
    consecutive = len(sample_ids) > 1 and np.all(np.diff(sample_ids) == 1)
    dataset_label = dataset_name or f"{len(ground_truth)} samples"
    title = f"{heading} · {dataset_label}"
    if field_label:
        title += f" · {field_label}"
    localization.save_coordinate_plot(
        ground_truth, path,
        estimates={METHOD_LABELS[name]: table for name, table in tables.items()},
        title=title, connect_trajectory=consecutive,
        window=window, use_sample_ids=True, toggle_estimates=window,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--magnetic", type=Path, default=MAGNETIC_CSV)
    parser.add_argument("--ground-truth", type=Path, default=GROUND_TRUTH_CSV)
    parser.add_argument("--sensor-positions", type=Path, default=SENSOR_POSITIONS_CSV)
    parser.add_argument("--calibration", type=Path, default=SENSOR_CALIBRATION_CSV,
                        help="Sensor calibration CSV with gain_Bx/By/Bz and magnetic offsets in mT or uT")
    parser.add_argument("--moment", type=Path,
                        help="Moment CSV (default: calibrated_moment.csv beside --calibration)")
    parser.add_argument("--max-nfev", type=int, default=150,
                        help="LM function evaluation limit per sample (default: %(default)s)")
    parser.add_argument("--field-axes", nargs="+", type=str.capitalize, choices=AXES, default=AXES,
                        help="Magnetic components used in the fit (default: Bx By Bz)")
    parser.add_argument("--output-dir", type=Path, help="Output directory, with an axis suffix by default for subsets")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--no-show", action="store_true", help="Save plots without opening the Matplotlib window")
    display.add_argument("--view-saved", action="store_true", help="Open Figure 1 from the saved pose CSVs")
    args = parser.parse_args(argv)
    if args.moment is None:
        args.moment = args.calibration.with_name(MOMENT_CSV.name)
    if len(set(args.field_axes)) != len(args.field_axes):
        parser.error("--field-axes requires distinct components.")
    selected_axes = tuple(axis for axis in AXES if axis in args.field_axes)
    field_label = " + ".join(selected_axes)
    field_axis_indices = (None if selected_axes == AXES
                          else tuple(AXES.index(axis) for axis in selected_axes))
    if args.output_dir is None:
        args.output_dir = OUTPUT_DIR
        if field_axis_indices is not None:
            axis_suffix = "_".join(axis.lower() for axis in selected_axes)
            args.output_dir = args.output_dir.with_name(f"{args.output_dir.name}_{axis_suffix}")

    poses_paths = {name: args.output_dir / f"{name}_poses.csv" for name in METHOD_LABELS}
    summary_path = args.output_dir / "comparison_summary.csv"
    if not args.no_show:
        from matplotlib import pyplot as plt

    if args.view_saved:
        try:
            saved = pd.read_csv(summary_path)
            if saved.empty:
                raise ValueError(f"{summary_path}: no saved methods to plot.")
            tables = {name: pd.read_csv(poses_paths[name]) for name in saved["method"]}
            saved_field_label = saved.iloc[0].get("field_axes", " + ".join(AXES))
            save_comparison_plot(tables, window=True, field_label=saved_field_label)
            plt.show(block=True)
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            parser.exit(1, f"Error: {error}\n")
        return 0

    if args.max_nfev < 1:
        parser.error("--max-nfev must be positive.")

    plot_path = args.output_dir / "comparison_coordinates.png"
    figure_paths = {name: args.output_dir / f"{name}_coordinates.png" for name in METHOD_LABELS}
    inputs = (args.magnetic, args.ground_truth, args.sensor_positions, args.calibration, args.moment)
    outputs = {path.resolve() for path in (summary_path, *poses_paths.values(), plot_path, *figure_paths.values())}
    if outputs & {path.resolve() for path in inputs if path is not None}:
        parser.error("Choose an output directory that will not overwrite an input CSV.")

    try:
        params, active, moment = localization.load_calibration(
            args.calibration, args.moment, args.sensor_positions,
        )
        if not active.all():
            raise ValueError("This comparison requires 16 calibrated sensors for all four Sec-Der stencils.")
        positions_m, correction_gains, offsets_mt = np.hsplit(params, 3)
        stencil, dx, dy = laplacian_4x4(positions_m)
        corners = np.flatnonzero(~np.any(stencil, axis=0))
        operators = {
            "dir_est": None,
            "sec_der": stencil,
            "hybrid": hybrid_operator(stencil),
            "corner_sec_der": hybrid_operator(stencil, direct_indices=corners),
        }
        residual_counts = {
            name: len(selected_axes) * (len(positions_m) if matrix is None else len(matrix))
            for name, matrix in operators.items()
        }
        n_parameters = len(localization.POSE_COLUMNS)
        for name, count in residual_counts.items():
            if count < n_parameters:
                print(f"Skipping {METHOD_LABELS[name]} for {field_label}: "
                      f"LM needs at least {n_parameters} residuals and this method has {count}.", flush=True)
                del operators[name]
        measured, magnetic_ids = load_sensor_channels(args.magnetic)
        if len(measured) == 0:
            raise ValueError(f"{args.magnetic}: no magnetic samples.")
        corrected = (measured[:, active] - offsets_mt) * correction_gains
        sample_ids, truth, truth_axes = localization.load_ground_truth(args.ground_truth, magnetic_ids, len(measured))
        if not np.isfinite(truth_axes).all():
            raise ValueError(f"{args.ground_truth}: ground-truth seeds require pitch/yaw or mx,my,mz.")
        initial_states = np.column_stack((truth[:, :3], localization.angles_from_axis(truth_axes)))

        sensor_z_mm = positions_m[:, 2] * 1000.0
        print(f"Sensor Z from CSV: {sensor_z_mm.min():g} to {sensor_z_mm.max():g} mm.", flush=True)
        print(f"Sensor calibration: {args.calibration.resolve()}")
        print(f"Moment: {moment:.9g} A*m^2 from {args.moment.resolve()}")
        print(f"Comparing {len(operators)} methods on {len(corrected)} samples with {field_label}. "
              f"Corner sensors: {(corners + 1).tolist()}.", flush=True)
        runs = run_comparison(corrected, positions_m, moment, initial_states, operators, args.max_nfev,
                              field_axes=field_axis_indices)
        tables, summaries = summarize_runs(runs, sample_ids, truth, truth_axes)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        for name, table in tables.items():
            summaries[name].update(
                initialization="ground-truth",
                moment_A_m2=moment, dx_mm=1000.0 * dx, dy_mm=1000.0 * dy, max_nfev=args.max_nfev,
                residual_count=residual_counts[name], field_axes=field_label,
                magnetic_csv=str(args.magnetic.resolve()), ground_truth_csv=str(args.ground_truth.resolve()),
                sensor_positions_csv=str((args.sensor_positions or args.calibration).resolve()),
                calibration_csv=str(args.calibration.resolve()), moment_csv=str(args.moment.resolve()),
            )
            table.to_csv(poses_paths[name], index=False)
        pd.DataFrame(summaries.values()).to_csv(summary_path, index=False)
        save_comparison_plot(tables, plot_path, args.magnetic.stem, field_label=field_label)
        for name, table in tables.items():
            save_comparison_plot({name: table}, figure_paths[name], args.magnetic.stem, field_label=field_label)
        if not args.no_show:
            save_comparison_plot(tables, dataset_name=args.magnetic.stem, window=True, field_label=field_label)
    except (OSError, ValueError, KeyError, RuntimeError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"Error: {error}\n")

    for name, row in summaries.items():
        print(f"{METHOD_LABELS[name]} ({row['residual_count']} residuals): "
              f"converged {row['n_converged']}/{row['n_samples']}, "
              f"3D RMSE {row['rmse_position_3d_mm']:.3f} mm, "
              f"LM {row['convergence_mean_ms']:.3f} ms/sample, "
              f"P95 {row['convergence_p95_ms']:.3f} ms/sample.")
        print(f"  Common samples ({row['n_common_converged']}): "
              f"3D RMSE {row['common_rmse_position_3d_mm']:.3f} mm, "
              f"LM {row['common_convergence_mean_ms']:.3f} ms/sample.")
    print(f"Summary: {summary_path.resolve()}")
    print(f"XYZ comparison: {plot_path.resolve()}")
    for name in tables:
        print(f"{METHOD_LABELS[name]} figure: {figure_paths[name].resolve()}")
    if not args.no_show:
        plt.show(block=True)
    return 0 if summaries["dir_est"]["n_common_converged"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
