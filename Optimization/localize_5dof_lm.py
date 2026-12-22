"""Batch 5-DOF magnetic localization from the repository's CSV exports.

Run `python Optimization/localize_5dof_lm.py --help` for input overrides.
Edit the paths below to select another dataset. Position in the ground-truth
CSV is in m (x,y,z) or mm (x_mm,y_mm,z_mm). Orientation is taken from its
magnet axis (mx,my,mz), or from pitch/yaw in degrees when the axis is absent.
Use --sensor-positions to supply fixed robot-frame sensor XYZ in mm, in the
same frame as ground truth. Otherwise XYZ comes from the sensor calibration.
Ground-truth XYZ is used directly for initialization and comparison.
Calibration offset columns in uT are converted to mT when loaded. LM fits
(B_measured_mT - offset_mT) * correction_gain.
Each correction gain is calculated as 1 / gain from gain_Bx/By/Bz in the CSV.
The matching calibrated_moment.csv is read next to the calibration CSV by default.
Ground-truth initialization is for evaluating convergence from the known pose.
Use --initialization field to initialize from the magnetic measurements.
The output directory contains the result CSVs and the PNG figure.
The script opens a Matplotlib Figure 1 with the 3D path and X/Y/Z comparisons.
Use --view-saved to reopen the figure from an existing localization_poses.csv.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from time import perf_counter

import numpy as np
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parents[1]
if not __package__:
    sys.path.insert(0, str(REPO_ROOT))

from Calibration.calibrate_metrics import (  # noqa: E402
    AXES,
    N_SENSORS,
    SENSOR_AXIS_SIGNS,
    dipole_field_mt,
    load_sensor_channels,
)
from Optimization.localization_common import (  # noqa: E402
    ANGLE_COLUMNS,
    POSE_COLUMNS,
    POSITION_COLUMNS,
    angles_from_axis,
    axis_from_angles,
    choose_seeds,
    evaluate,
    load_calibration,
    load_ground_truth,
    load_sensor_corrections,
    localize_sample,
    numeric_columns,
    order_sensor_rows,
    prepare_seeds,
    save_coordinate_plot,
)


MAGNETIC_CSV = REPO_ROOT / "Data/Magnetic/Random_data_141226.csv"
GROUND_TRUTH_CSV = REPO_ROOT / "Data/Coordinates/Random_points_coordinates_141226.csv"
CALIBRATION_DIR = REPO_ROOT / "Calibration"
SENSOR_CALIBRATION_CSV = CALIBRATION_DIR / "calibrated_sensor_parameters.csv"
SENSOR_POSITIONS_CSV = REPO_ROOT / "Data/Sensors/Hall_sensor_positions_20261214_111114.csv"
MOMENT_CSV = CALIBRATION_DIR / "calibrated_moment.csv"
OUTPUT_DIR = Path(__file__).resolve().parent / "results_5dof_lm"
CALIBRATION_MODEL = "auto"
INITIALIZATION = "ground-truth"

LEGACY_CALIBRATION_DIRS = tuple(
    REPO_ROOT / "Calibration/results" / name for name in (
        "random_141226",
        "random_141226_robot_positions",
    )
)


def plot_localization(results, path=None, *, window=False):
    sample_ids = pd.to_numeric(results["sample_id"], errors="coerce").to_numpy(dtype=float)
    consecutive = len(sample_ids) > 1 and np.all(np.diff(sample_ids) == 1)
    save_coordinate_plot(
        results, path, title=f"5-DOF LM vs ground truth · {len(results)} samples",
        connect_trajectory=consecutive, use_sample_ids=True, window=window,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--magnetic", type=Path, default=MAGNETIC_CSV, help="Magnetic array CSV")
    parser.add_argument("--calibration", type=Path, default=SENSOR_CALIBRATION_CSV,
                        help="Sensor calibration CSV with gain_Bx/By/Bz and magnetic offsets in mT or uT")
    parser.add_argument("--sensor-positions", type=Path, default=SENSOR_POSITIONS_CSV,
                        help="Array geometry CSV with x_mm,y_mm,z_mm in sensor 1..16 order, or with sensor_number")
    parser.add_argument("--moment", type=Path,
                        help="Moment CSV (default: calibrated_moment.csv beside --calibration)")
    parser.add_argument("--ground-truth", type=Path, default=GROUND_TRUTH_CSV, help="Robot pose CSV")
    parser.add_argument("--output-dir", type=Path, default=OUTPUT_DIR)
    parser.add_argument("--calibration-model", choices=("auto", "current", "legacy"), default=CALIBRATION_MODEL,
                        help="Auto uses legacy only for the shipped 021226_3 calibrations with zero magnetic offsets")
    parser.add_argument("--initialization", choices=("ground-truth", "field"),
                        help=f"LM seed source (default: {INITIALIZATION}, or field with --seed-center-mm)")
    parser.add_argument("--seed-center-mm", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        help="Use one specified initial dipole center with field initialization")
    parser.add_argument("--starts", type=int, default=4,
                        help="Maximum LM starts per sample with field initialization (default: %(default)s)")
    parser.add_argument("--max-nfev", type=int, default=150, help="LM evaluation limit per start (default: %(default)s)")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--no-show", action="store_true", help="Save plots without opening the Matplotlib window")
    display.add_argument("--view-saved", action="store_true", help="Open Figure 1 from saved localization_poses.csv")
    args = parser.parse_args(argv)
    if args.moment is None:
        args.moment = args.calibration.with_name(MOMENT_CSV.name)
    poses_path = args.output_dir / "localization_poses.csv"
    if not args.no_show:
        from matplotlib import pyplot as plt

    if args.view_saved:
        try:
            plot_localization(pd.read_csv(poses_path), window=True)
            plt.show(block=True)
        except (OSError, ValueError, KeyError, RuntimeError) as error:
            parser.exit(1, f"Error: {error}\n")
        return 0

    if args.starts < 1 or args.max_nfev < 1:
        parser.error("--starts and --max-nfev must be positive.")
    initialization = args.initialization or ("field" if args.seed_center_mm is not None else INITIALIZATION)
    if args.seed_center_mm is not None:
        if initialization == "ground-truth":
            parser.error("--seed-center-mm requires field initialization.")
        if not np.isfinite(args.seed_center_mm).all():
            parser.error("--seed-center-mm must contain finite XYZ coordinates.")

    inputs = (args.magnetic, args.calibration, args.moment, args.ground_truth, args.sensor_positions)
    summary_path = args.output_dir / "localization_summary.csv"
    plot_path = args.output_dir / "localization_coordinates.png"
    outputs = {path.resolve() for path in (poses_path, summary_path, plot_path)}
    if outputs & {path.resolve() for path in inputs if path is not None}:
        parser.error("Choose an output directory that will not overwrite an input CSV.")

    try:
        params, active, moment = load_calibration(
            args.calibration, args.moment, args.sensor_positions,
        )
        measured, magnetic_ids = load_sensor_channels(args.magnetic)
        if len(measured) == 0:
            raise ValueError(f"{args.magnetic}: no magnetic samples.")
        model = args.calibration_model
        has_field_offsets = np.any(params[:, 6:9] != 0)
        if model == "auto":
            legacy_folder = args.calibration.resolve().parent in LEGACY_CALIBRATION_DIRS
            model = "legacy" if legacy_folder and not has_field_offsets else "current"
        if model == "legacy" and has_field_offsets:
            raise ValueError(f"{args.calibration}: nonzero magnetic offsets require --calibration-model current.")
        field_axis_signs = (1.0, 1.0, 1.0) if model == "legacy" else SENSOR_AXIS_SIGNS
        positions_m, correction_gains, offsets_mt = np.hsplit(params, 3)
        corrected = (measured[:, active] - offsets_mt) * correction_gains
        sample_ids, truth, truth_axes = load_ground_truth(args.ground_truth, magnetic_ids, len(measured))
        start = perf_counter()
        if initialization == "ground-truth":
            if not np.isfinite(truth_axes).all():
                raise ValueError(f"{args.ground_truth}: ground-truth initialization requires pitch/yaw or mx,my,mz. "
                                 "Use --initialization field if the CSV contains only XYZ.")
            initial_states = np.column_stack((truth[:, :3], angles_from_axis(truth_axes)))
            seed_grid = None
        else:
            initial_states = [None] * len(corrected)
            seed_grid = prepare_seeds(positions_m, moment, field_axis_signs, args.seed_center_mm)
        seed_setup_ms = (perf_counter() - start) * 1000.0
        poses, axes, diagnostics = zip(*(
            localize_sample(sample, positions_m, moment, field_axis_signs,
                            seed_grid, args.starts, args.max_nfev, initial_state)
            for sample, initial_state in zip(corrected, initial_states)
        ))
        results, summary = evaluate(sample_ids, truth, truth_axes, np.asarray(poses), np.asarray(axes), diagnostics)
        summary.update(n_sensors_used=int(active.sum()), calibration_model=model, initialization=initialization,
                       moment_A_m2=moment, seed_setup_ms=seed_setup_ms,
                       sensor_positions_csv=str((args.sensor_positions or args.calibration).resolve()),
                       calibration_csv=str(args.calibration.resolve()), moment_csv=str(args.moment.resolve()))
        args.output_dir.mkdir(parents=True, exist_ok=True)
        results.to_csv(poses_path, index=False)
        pd.DataFrame([summary]).to_csv(summary_path, index=False)
        plot_localization(results, plot_path, window=not args.no_show)
    except (OSError, ValueError, KeyError, RuntimeError, np.linalg.LinAlgError) as error:
        parser.exit(1, f"Error: {error}\n")

    print(f"Sensor positions: {summary['sensor_positions_csv']}")
    print(f"Sensor calibration: {summary['calibration_csv']}")
    print(f"Moment: {moment:.9g} A*m^2 from {summary['moment_csv']}")
    print(f"Calibration model: {model}; using ground-truth XYZ from the CSV.")
    print(f"LM initialization: {initialization}")
    print(f"LM converged: {summary['n_converged']}/{summary['n_samples']} samples; "
          f"{summary['n_sensors_used']} calibrated sensors.")
    print(f"Position RMSE: {summary['rmse_position_3d_mm']:.3f} mm (3D), "
          f"{summary['rmse_x_mm']:.3f}, {summary['rmse_y_mm']:.3f}, {summary['rmse_z_mm']:.3f} mm (X/Y/Z).")
    if summary["n_orientation_evaluated"]:
        print(f"Orientation RMSE: {summary['rmse_pitch_deg']:.3f} deg pitch, "
              f"{summary['rmse_yaw_deg']:.3f} deg yaw, {summary['rmse_axis_deg']:.3f} deg axis.")
    if summary["n_converged"]:
        print(f"LM time for converged samples: {summary['convergence_total_ms']:.3f} ms total, "
              f"{summary['convergence_mean_ms']:.3f} ms/sample mean, "
              f"{summary['convergence_p95_ms']:.3f} ms/sample P95.")
    if summary["n_converged"] < summary["n_samples"]:
        print(f"LM time across all samples: {summary['optimization_total_ms']:.3f} ms total.")
    print(f"Per-sample results: {poses_path.resolve()}")
    print(f"Summary: {summary_path.resolve()}")
    print(f"XYZ comparison: {plot_path.resolve()}")
    if not args.no_show:
        plt.show(block=True)
    return 0 if summary["n_converged"] else 1


if __name__ == "__main__":
    sys.exit(main())
