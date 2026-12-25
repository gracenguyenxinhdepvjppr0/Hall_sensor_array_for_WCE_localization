#!/usr/bin/env python3
"""Joint dipole calibration for the existing 16-sensor Hall array data.

Fits each sensor's x, y and z position, per-axis gain and offset, and one shared
dipole moment magnitude. The initial sensor positions come from the input CSV.
The magnetic moment points opposite to the recorded world-frame axis (mx,my,mz).
Magnet positions are taken directly from x, y and z in the pose CSV (metres).
The sensor axes are (X, -Y, -Z) relative to world XYZ, so the measurement model
is B_measured ~= gain * B_dipole_sensor + offset.

Moment and mean gain affect the field scale together, so priors around the
nominal moment and gain=1 anchor their estimates. Because bounds are required,
SciPy's bounded Trust Region Reflective (TRF) solver is used.
"""

from __future__ import annotations

import argparse
import re
from pathlib import Path

import numpy as np
import pandas as pd
from scipy.optimize import least_squares
from scipy.sparse import coo_matrix


N_SENSORS = 16
AXES = ("Bx", "By", "Bz")
SENSOR_AXIS_SIGNS = (1.0, -1.0, -1.0)  # World XYZ to sensor XYZ.
N_SENSOR_PARAMS = 9  # x,y,z; gains Bx,By,Bz; offsets Bx,By,Bz

MU0 = 4.0 * np.pi * 1e-7
MU0_OVER_4PI = 1e-7
BR_T = 1.4
MAGNET_RADIUS_M = 0.005
MAGNET_LENGTH_M = 0.010
MAGNET_VOLUME_M3 = np.pi * MAGNET_RADIUS_M**2 * MAGNET_LENGTH_M
NOMINAL_MOMENT_A_M2 = BR_T * MAGNET_VOLUME_M3 / MU0

REPO_ROOT = Path(__file__).resolve().parents[1]
DATA_DIR = REPO_ROOT / "Data"

# Chỉ cần sửa tên file trong cấu hình này để chọn dữ liệu calibration.
# Mỗi cặp gồm (file đo trong Data/Magnetic, file tọa độ trong Data/Coordinates).
CALIBRATION_DATASETS = [
    ("Random_data_171226.csv", "Random_points_coordinates_171226.csv"),
]
SENSOR_POSITIONS_FILE = "Hall_sensor_positions_20261217_145817.csv"

DEFAULT_MEASUREMENTS = [
    DATA_DIR / "Magnetic" / measurement_name
    for measurement_name, _ in CALIBRATION_DATASETS
]
DEFAULT_POSES = [
    DATA_DIR / "Coordinates" / pose_name
    for _, pose_name in CALIBRATION_DATASETS
]
DEFAULT_SENSOR_POSITIONS = DATA_DIR / "Sensors" / SENSOR_POSITIONS_FILE


def resolve_data_file(path: Path, data_subdirectory: str) -> Path:
    """Resolve a bare file name inside its standard Data subdirectory."""
    path = Path(path)
    if path.is_absolute() or path.parent != Path("."):
        return path
    return DATA_DIR / data_subdirectory / path


def parse_args(argv=None):
    parser = argparse.ArgumentParser(
        description=(
            "Calib 16 sensor: fit vị trí XYZ, gain/offset XYZ và moment từ."
        )
    )
    parser.add_argument(
        "--measurements", nargs="+", type=Path, default=DEFAULT_MEASUREMENTS,
        help="Magnetic CSV file names (looked up in Data/Magnetic) or paths.",
    )
    parser.add_argument(
        "--poses", nargs="+", type=Path, default=DEFAULT_POSES,
        help=("Pose CSV file names (looked up in Data/Coordinates) or paths, "
              "paired in the same order as --measurements."),
    )
    parser.add_argument(
        "--sensor-positions", type=Path, default=DEFAULT_SENSOR_POSITIONS,
        help="Sensor coordinates CSV file name (looked up in Data/Sensors) or path.",
    )
    parser.add_argument(
        "--output-dir", type=Path,
        default=Path(__file__).resolve().parent,
        help="Directory for the three calibration result CSVs.",
    )
    parser.add_argument(
        "--no-show", action="store_true",
        help="Save calibration plots without opening Matplotlib windows.",
    )
    parser.add_argument(
        "--position-bound-mm", type=float, nargs=3, default=(5.0, 5.0, 5.0),
        metavar=("DX", "DY", "DZ"),
        help="Symmetric XYZ position bounds around the sensor CSV values, in mm.",
    )
    parser.add_argument(
        "--position-prior-mm", type=float, nargs=3, default=(10.0, 7.5, 1.0),
        metavar=("SX", "SY", "SZ"),
        help="XYZ position prior standard deviations in mm.",
    )
    parser.add_argument(
        "--gain-bounds", type=float, nargs=2, default=(0.5, 1.5),
        metavar=("LOWER", "UPPER"),
        help="Per-axis gain bounds; initial and prior gain is 1.",
    )
    parser.add_argument(
        "--gain-prior-sigma", type=float, default=0.25,
        help="Gain prior standard deviation around 1.",
    )
    parser.add_argument(
        "--offset-bounds", type=float, nargs=2, default=(-1.0, 1.0),
        metavar=("LOWER", "UPPER"),
        help="Per-axis offset bounds in mT; initial and prior offset is 0.",
    )
    parser.add_argument(
        "--offset-prior-sigma", type=float, default=0.25,
        help="Offset prior standard deviation around 0 mT.",
    )
    parser.add_argument(
        "--exclude-sensors", nargs="*", type=int, default=(),
        help="Sensor numbers to exclude from calibration.",
    )
    parser.add_argument(
        "--moment-initial", type=float, default=NOMINAL_MOMENT_A_M2,
        help=f"Initial shared moment in A*m^2 (default from Br*V/mu0: {NOMINAL_MOMENT_A_M2:.6g}).",
    )
    parser.add_argument(
        "--moment-bounds", type=float, nargs=2,
        default=(0.5 * NOMINAL_MOMENT_A_M2, 2 * NOMINAL_MOMENT_A_M2),
        metavar=("LOWER", "UPPER"),
        help="Absolute shared moment bounds in A*m^2.",
    )
    parser.add_argument(
        "--moment-prior-fraction", type=float, default=0.25,
        help="Moment prior sigma as a fraction of --moment-initial.",
    )
    parser.add_argument(
        "--field-scale-mt", type=float, default=0.02,
        help="Field residual scale used by the robust least-squares objective, in mT.",
    )
    parser.add_argument(
        "--max-nfev", type=int, default=5000,
        help="Maximum number of function evaluations.",
    )
    args = parser.parse_args(argv)

    if len(args.measurements) != len(args.poses):
        parser.error("--measurements and --poses must contain the same number of files.")
    positive_values = [
        *args.position_bound_mm, *args.position_prior_mm,
        *args.gain_bounds, args.gain_prior_sigma, args.offset_prior_sigma,
        args.moment_initial, *args.moment_bounds,
        args.moment_prior_fraction, args.field_scale_mt,
    ]
    if not np.isfinite(positive_values).all() or any(v <= 0 for v in positive_values):
        parser.error("Bounds, prior scales, moment and field scale must be finite and positive.")
    if args.gain_bounds[0] >= args.gain_bounds[1]:
        parser.error("Gain bounds must satisfy LOWER < UPPER.")
    if not args.gain_bounds[0] <= 1.0 <= args.gain_bounds[1]:
        parser.error("Gain bounds must include the initial gain of 1.")
    if (not np.isfinite(args.offset_bounds).all()
            or args.offset_bounds[0] >= args.offset_bounds[1]):
        parser.error("Offset bounds must be finite and satisfy LOWER < UPPER.")
    if not args.offset_bounds[0] <= 0.0 <= args.offset_bounds[1]:
        parser.error("Offset bounds must include the initial offset of 0 mT.")
    if not args.moment_bounds[0] < args.moment_bounds[1]:
        parser.error("Moment bounds must satisfy LOWER < UPPER.")
    if not args.moment_bounds[0] <= args.moment_initial <= args.moment_bounds[1]:
        parser.error("The initial moment must lie within --moment-bounds.")
    if len(set(args.exclude_sensors)) != len(args.exclude_sensors):
        parser.error("--exclude-sensors cannot contain duplicates.")
    if any(sensor < 1 or sensor > N_SENSORS for sensor in args.exclude_sensors):
        parser.error(f"--exclude-sensors values must be from 1 to {N_SENSORS}.")
    if len(args.exclude_sensors) >= N_SENSORS:
        parser.error("At least one sensor must remain active.")
    if args.max_nfev <= 0:
        parser.error("--max-nfev must be greater than zero.")
    return args


def _channel_header(column):
    """Return (sensor_number_1_based, axis_index, unit) for supported CSV headers."""
    patterns = (
        re.fullmatch(r"(Bx|By|Bz)_sensor_?(\d+)(?:_(mT|uT|µT))?", column),
        re.fullmatch(r"sensor_?(\d+)_(Bx|By|Bz)(?:_(mT|uT|µT))?", column),
        re.fullmatch(r"(Bx|By|Bz)_(mT|uT|µT)_sensor_?(\d+)", column),
    )
    if patterns[0]:
        axis, sensor_id, unit = patterns[0].groups()
    elif patterns[1]:
        sensor_id, axis, unit = patterns[1].groups()
    elif patterns[2]:
        axis, unit, sensor_id = patterns[2].groups()
    else:
        return None

    axis_index = AXES.index(axis)
    # Some UART exports number sensors 0..15; trajectory exports use 1..16.
    return int(sensor_id), axis_index, (unit or "mT")


def load_sensor_channels(path: Path):
    """Load a wide magnetic CSV and return B in mT as (rows, 16, 3), plus IDs."""
    frame = pd.read_csv(path)
    mapped = {}
    sensor_ids = set()

    for column in frame.columns:
        parsed = _channel_header(str(column))
        if parsed is None:
            continue
        sensor_id, axis_index, unit = parsed
        sensor_ids.add(sensor_id)
        key = (sensor_id, axis_index)
        if key in mapped:
            raise ValueError(f"{path}: duplicate channel for sensor/axis {key}.")
        mapped[key] = (column, unit)

    if sensor_ids == set(range(N_SENSORS)):
        id_shift = 1
    elif sensor_ids == set(range(1, N_SENSORS + 1)):
        id_shift = 0
    else:
        raise ValueError(
            f"{path}: expected exactly 16 sensors numbered 0..15 or 1..16; "
            f"found {sorted(sensor_ids)}."
        )

    values = np.empty((len(frame), N_SENSORS, 3), dtype=float)
    for sensor_zero in range(N_SENSORS):
        source_id = sensor_zero + 1 - id_shift
        for axis_index in range(3):
            key = (source_id, axis_index)
            if key not in mapped:
                raise ValueError(f"{path}: missing sensor {source_id}, axis {AXES[axis_index]}.")
            column, unit = mapped[key]
            numbers = pd.to_numeric(frame[column], errors="coerce").to_numpy(dtype=float)
            if not np.isfinite(numbers).all():
                raise ValueError(f"{path}: non-numeric or non-finite values in {column}.")
            values[:, sensor_zero, axis_index] = numbers * (
                0.001 if unit in ("uT", "µT") else 1.0
            )

    sample_ids = None
    if "sample_id" in frame.columns:
        sample_ids = frame["sample_id"].to_numpy()
        if pd.isna(sample_ids).any():
            raise ValueError(f"{path}: sample_id contains missing values.")
        if len(np.unique(sample_ids)) != len(sample_ids):
            raise ValueError(f"{path}: sample_id values are not unique.")
    return values, sample_ids


def load_sensor_positions(path: Path):
    frame = pd.read_csv(path)
    required = ("x_mm", "y_mm", "z_mm")
    if not set(required).issubset(frame.columns):
        raise ValueError(f"{path}: expected columns x_mm,y_mm,z_mm.")
    positions_mm = frame.loc[:, required].apply(
        pd.to_numeric, errors="coerce"
    ).to_numpy(dtype=float)
    if positions_mm.shape != (N_SENSORS, 3) or not np.isfinite(positions_mm).all():
        raise ValueError(f"{path}: expected exactly {N_SENSORS} finite sensor positions.")
    return positions_mm / 1000.0


def load_pose_file(path: Path):
    frame = pd.read_csv(path)
    required = ("x", "y", "z", "mx", "my", "mz")
    if not set(required).issubset(frame.columns):
        raise ValueError(f"{path}: expected columns x,y,z,mx,my,mz.")
    values = frame.loc[:, required].apply(
        pd.to_numeric, errors="coerce"
    ).to_numpy(dtype=float)
    if len(values) == 0 or not np.isfinite(values).all():
        raise ValueError(f"{path}: pose/orientation columns must be finite and non-empty.")

    directions = values[:, 3:]
    norms = np.linalg.norm(directions, axis=1, keepdims=True)
    if np.any(norms <= 0):
        raise ValueError(f"{path}: magnet directions mx,my,mz must be non-zero.")
    directions = directions / norms

    ids = None
    if "sample_id" in frame.columns:
        ids = frame["sample_id"].to_numpy()
        if pd.isna(ids).any() or len(np.unique(ids)) != len(ids):
            raise ValueError(f"{path}: sample_id must be present and unique.")
    return values[:, :3], directions, ids


def load_paired_dataset(measurement_path: Path, pose_path: Path):
    measured, measurement_ids = load_sensor_channels(measurement_path)
    magnet_positions, directions, pose_ids = load_pose_file(pose_path)

    if measurement_ids is not None and pose_ids is not None:
        id_to_row = {sample_id: row for row, sample_id in enumerate(measurement_ids)}
        if set(id_to_row) != set(pose_ids):
            raise ValueError(
                f"{measurement_path.name} and {pose_path.name}: sample_id sets differ."
            )
        order = [id_to_row[sample_id] for sample_id in pose_ids]
        measured = measured[order]
    elif len(measured) != len(magnet_positions):
        raise ValueError(
            f"{measurement_path.name} has {len(measured)} rows but "
            f"{pose_path.name} has {len(magnet_positions)} poses and no shared sample_id."
        )

    if len(measured) != len(magnet_positions):
        raise ValueError(
            f"{measurement_path.name} and {pose_path.name}: row counts do not match."
        )
    return magnet_positions, directions, measured


def dipole_field_mt(magnet_positions, directions, sensor_positions, moment):
    """Ideal dipole field in world XYZ, in mT; magnet positions are centers in m."""
    r_vec = sensor_positions[None, :, :] - magnet_positions[:, None, :]
    radius = np.linalg.norm(r_vec, axis=2, keepdims=True)
    if not np.isfinite(radius).all() or np.any(radius <= 1e-9):
        raise ValueError("A sensor position coincides with a magnet center.")
    m_vec = -moment * directions
    mdotr = np.sum(r_vec * m_vec[:, None, :], axis=2, keepdims=True)
    return (1e3 * MU0_OVER_4PI) * (
        3.0 * r_vec * mdotr / radius**5 - m_vec[:, None, :] / radius**3
    )


def predict_measurement_mt(magnet_positions, directions, sensor_params, moment):
    """Predict the recorded sensor channels, including gain and offset."""
    field_world = dipole_field_mt(
        magnet_positions, directions, sensor_params[:, :3], moment
    )
    field_sensor = field_world * SENSOR_AXIS_SIGNS
    return field_sensor * sensor_params[None, :, 3:6] + sensor_params[None, :, 6:9]


def make_jacobian_sparsity(n_samples, active_sensor_indices):
    """Sparsity for fitted sensor parameters and one shared moment."""
    n_active = len(active_sensor_indices)
    n_sensor_parameters = n_active * N_SENSOR_PARAMS
    n_field_rows = n_samples * n_active * 3
    n_residuals = n_field_rows + n_sensor_parameters + 1
    n_parameters = n_sensor_parameters + 1
    rows, cols = [], []

    row_grid = np.arange(n_field_rows).reshape(n_samples, n_active, 3)
    for active_slot in range(n_active):
        sensor_cols = np.arange(
            active_slot * N_SENSOR_PARAMS,
            (active_slot + 1) * N_SENSOR_PARAMS,
        )
        sensor_rows = row_grid[:, active_slot, :].ravel()
        rows.extend(np.repeat(sensor_rows, N_SENSOR_PARAMS))
        cols.extend(np.tile(sensor_cols, len(sensor_rows)))

    rows.extend(np.arange(n_field_rows))
    cols.extend(np.full(n_field_rows, n_sensor_parameters))

    prior_rows = n_field_rows + np.arange(n_sensor_parameters)
    rows.extend(prior_rows)
    cols.extend(np.arange(n_sensor_parameters))
    rows.append(n_field_rows + n_sensor_parameters)
    cols.append(n_sensor_parameters)

    return coo_matrix(
        (np.ones(len(rows), dtype=bool), (rows, cols)),
        shape=(n_residuals, n_parameters),
    ).tocsr()

def optimize_calibration(args, sensor_positions, magnet_positions,
                         directions, measured, active_sensor_indices):
    n_samples = len(measured)
    initial_all = np.zeros((N_SENSORS, N_SENSOR_PARAMS), dtype=float)
    initial_all[:, :3] = sensor_positions
    initial_all[:, 3:6] = 1.0

    initial_sensors = initial_all[active_sensor_indices]
    n_active = len(active_sensor_indices)
    n_sensor_parameters = n_active * N_SENSOR_PARAMS
    x0 = np.r_[initial_sensors.ravel(), args.moment_initial]

    position_bound_m = np.asarray(args.position_bound_mm, dtype=float) / 1000.0
    position_prior_m = np.asarray(args.position_prior_mm, dtype=float) / 1000.0
    lower_fit = initial_sensors.copy()
    upper_fit = initial_sensors.copy()
    lower_fit[:, :3] -= position_bound_m
    upper_fit[:, :3] += position_bound_m
    lower_fit[:, 3:6] = args.gain_bounds[0]
    upper_fit[:, 3:6] = args.gain_bounds[1]
    lower_fit[:, 6:9] = args.offset_bounds[0]
    upper_fit[:, 6:9] = args.offset_bounds[1]
    lower = np.r_[lower_fit.ravel(), args.moment_bounds[0]]
    upper = np.r_[upper_fit.ravel(), args.moment_bounds[1]]

    moment_prior_sigma = args.moment_prior_fraction * args.moment_initial
    sensor_prior_scales = np.r_[
        position_prior_m, [args.gain_prior_sigma] * 3, [args.offset_prior_sigma] * 3
    ]
    field_scale = args.field_scale_mt
    measured_active = measured[:, active_sensor_indices, :]

    def residual(parameters):
        sensor_params = parameters[:n_sensor_parameters].reshape(
            n_active, N_SENSOR_PARAMS
        )
        moment = parameters[n_sensor_parameters]
        predicted_measurement = predict_measurement_mt(
            magnet_positions, directions, sensor_params, moment
        )
        magnetic = (predicted_measurement - measured_active) / field_scale

        prior_parameters = (
            (sensor_params - initial_sensors) / sensor_prior_scales
        ).ravel()
        prior_moment = np.asarray([
            (moment - args.moment_initial) / moment_prior_sigma
        ])
        return np.r_[magnetic.ravel(), prior_parameters, prior_moment]

    x_scale = np.r_[
        np.tile(sensor_prior_scales, n_active), moment_prior_sigma
    ]
    result = least_squares(
        residual,
        x0,
        bounds=(lower, upper),
        method="trf",
        jac_sparsity=make_jacobian_sparsity(
            n_samples, active_sensor_indices
        ),
        x_scale=x_scale,
        loss="soft_l1",
        f_scale=1.0,
        max_nfev=args.max_nfev,
        verbose=1,
    )
    if (
        not result.success
        or not np.isfinite(result.x).all()
        or not np.isfinite(result.fun).all()
        or not np.isfinite(result.cost)
    ):
        raise RuntimeError(
            f"Calibration did not converge successfully: {result.message}"
        )
    initial_all[active_sensor_indices] = result.x[
        :n_sensor_parameters
    ].reshape(n_active, N_SENSOR_PARAMS)
    moment = float(result.x[n_sensor_parameters])
    return initial_all, moment, result

def save_calibration_plots(output_dir, measured, predicted, rmse_sensor_ut, active_sensor_indices, *, show=True):
    """Save per-sensor RMSE and measured versus calibrated-model field plots."""
    if not show:
        import matplotlib

        matplotlib.use("Agg")

    from matplotlib import pyplot as plt

    plot_dir = output_dir / "calibration_plots"
    plot_dir.mkdir(parents=True, exist_ok=True)

    figure, ax = plt.subplots(figsize=(10, 5), layout="constrained")
    sensor_numbers = active_sensor_indices + 1
    ax.bar(sensor_numbers, rmse_sensor_ut[active_sensor_indices], color="#2477ad")
    ax.set(title="Calibration RMSE by sensor", xlabel="Sensor number", ylabel="RMSE XYZ (µT)")
    ax.set_xticks(sensor_numbers)
    ax.grid(axis="y", alpha=0.3)
    ax.set_axisbelow(True)
    figure.savefig(plot_dir / "rmse_by_sensor.png", dpi=160)
    if not show:
        plt.close(figure)

    sample_index = np.arange(1, len(measured) + 1)
    for sensor in active_sensor_indices:
        figure, axes = plt.subplots(3, 1, figsize=(11, 8), layout="constrained", sharex=True)
        figure.suptitle(f"Sensor {sensor + 1} · measured and calibrated model")
        for axis, ax in enumerate(axes):
            ax.plot(sample_index, measured[:, sensor, axis] * 1000.0,
                    label="B measured", color="#d36b24", linestyle="--", linewidth=1)
            ax.plot(sample_index, predicted[:, sensor, axis] * 1000.0,
                    label="B calibrated model", color="#2477ad", linewidth=1)
            ax.set_ylabel(f"{AXES[axis]} (µT)")
            ax.grid(alpha=0.25)
        axes[0].legend()
        axes[-1].set_xlabel("Sample index")
        figure.savefig(plot_dir / f"sensor_{sensor + 1:02d}_field.png", dpi=160)
        if not show:
            plt.close(figure)

    if show:
        plt.show(block=True)


def save_results(output_dir, sensor_params, moment, args, measured,
                 magnet_positions, directions, active_sensor_indices):
    output_dir.mkdir(parents=True, exist_ok=True)
    positions_mm = sensor_params[:, :3] * 1000.0
    gains = sensor_params[:, 3:6]
    offsets_mt = sensor_params[:, 6:9]
    predicted_measurement = predict_measurement_mt(
        magnet_positions, directions, sensor_params, moment
    )
    errors_mt = predicted_measurement - measured
    active_errors = errors_mt[:, active_sensor_indices, :]
    active_rmse_axis = 1000.0 * np.sqrt(np.mean(active_errors**2, axis=0))
    rmse_axis_ut = np.full((N_SENSORS, 3), np.nan, dtype=float)
    rmse_axis_ut[active_sensor_indices] = active_rmse_axis
    rmse_sensor_ut = np.full(N_SENSORS, np.nan, dtype=float)
    rmse_sensor_ut[active_sensor_indices] = np.sqrt(
        np.mean(active_rmse_axis**2, axis=1)
    )
    measured_std_ut = 1000.0 * np.std(measured, axis=0)

    parameters = pd.DataFrame({
        "sensor_number": np.arange(1, N_SENSORS + 1),
        "calibrated": np.isin(np.arange(N_SENSORS), active_sensor_indices),
        "x_mm": positions_mm[:, 0],
        "y_mm": positions_mm[:, 1],
        "z_mm": positions_mm[:, 2],
        "offset_Bx_mT": offsets_mt[:, 0],
        "offset_By_mT": offsets_mt[:, 1],
        "offset_Bz_mT": offsets_mt[:, 2],
        "gain_Bx": gains[:, 0],
        "gain_By": gains[:, 1],
        "gain_Bz": gains[:, 2],
    })
    parameters.to_csv(
        output_dir / "calibrated_sensor_parameters.csv",
        index=False,
        float_format="%.10g",
    )

    moment_table = pd.DataFrame([{
        "moment_magnitude_A_m2": moment,
        "moment_status": "optimized",
        "nominal_moment_from_BrV_over_mu0_A_m2": NOMINAL_MOMENT_A_M2,
        "Br_T": BR_T,
        "magnet_volume_m3": MAGNET_VOLUME_M3,
        "gain_prior_center": 1.0,
        "offset_prior_center_mT": 0.0,
        "field_RMSE_uT": float(np.sqrt(np.mean(errors_mt[:, active_sensor_indices, :]**2)) * 1000.0),
        "n_samples": len(measured),
        "n_sensors_used": len(active_sensor_indices),
        "excluded_sensor_numbers": ",".join(str(i + 1) for i in range(N_SENSORS) if i not in active_sensor_indices),
    }])
    moment_table.to_csv(
        output_dir / "calibrated_moment.csv",
        index=False,
        float_format="%.10g",
    )

    metrics = pd.DataFrame({
        "sensor_number": np.arange(1, N_SENSORS + 1),
        "calibrated": np.isin(np.arange(N_SENSORS), active_sensor_indices),
        "RMSE_Bx_uT": rmse_axis_ut[:, 0],
        "RMSE_By_uT": rmse_axis_ut[:, 1],
        "RMSE_Bz_uT": rmse_axis_ut[:, 2],
        "RMSE_xyz_uT": rmse_sensor_ut,
        "std_measured_Bx_uT": measured_std_ut[:, 0],
        "std_measured_By_uT": measured_std_ut[:, 1],
        "std_measured_Bz_uT": measured_std_ut[:, 2],
    })
    metrics.to_csv(
        output_dir / "calibration_metrics.csv",
        index=False,
        float_format="%.10g",
    )
    save_calibration_plots(
        output_dir, measured, predicted_measurement, rmse_sensor_ut, active_sensor_indices,
        show=not args.no_show,
    )
    return errors_mt, measured_std_ut


def main(argv=None):
    args = parse_args(argv)
    args.sensor_positions = resolve_data_file(args.sensor_positions, "Sensors")
    args.measurements = [
        resolve_data_file(path, "Magnetic") for path in args.measurements
    ]
    args.poses = [resolve_data_file(path, "Coordinates") for path in args.poses]

    if not args.sensor_positions.exists():
        raise FileNotFoundError(f"Sensor position CSV not found: {args.sensor_positions}")

    sensor_positions = load_sensor_positions(args.sensor_positions)

    pose_parts, direction_parts, measured_parts = [], [], []
    for measurement_path, pose_path in zip(args.measurements, args.poses):
        if not measurement_path.exists():
            raise FileNotFoundError(f"Measurement CSV not found: {measurement_path}")
        if not pose_path.exists():
            raise FileNotFoundError(f"Pose CSV not found: {pose_path}")
        magnet_pos, directions, measured = load_paired_dataset(
            measurement_path, pose_path
        )
        pose_parts.append(magnet_pos)
        direction_parts.append(directions)
        measured_parts.append(measured)
        print(
            f"Loaded {measurement_path.name} + {pose_path.name}: "
            f"{len(measured)} paired samples"
        )

    magnet_positions = np.concatenate(pose_parts, axis=0)
    directions = np.concatenate(direction_parts, axis=0)
    measured = np.concatenate(measured_parts, axis=0)
    if not np.isfinite(measured).all():
        raise ValueError("Magnetic data contains non-finite values.")

    excluded_sensor_indices = np.asarray(args.exclude_sensors, dtype=int) - 1
    active_sensor_indices = np.asarray([
        sensor for sensor in range(N_SENSORS)
        if sensor not in set(excluded_sensor_indices)
    ], dtype=int)
    channel_std = np.std(measured[:, active_sensor_indices, :], axis=0)
    low_variation = np.argwhere(channel_std < 1e-5)
    if len(low_variation):
        details = ", ".join(
            f"S{active_sensor_indices[sensor] + 1}-{AXES[axis]}"
            for sensor, axis in low_variation
        )
        print(
            "WARNING: low-variation channels (gain is weakly identifiable and "
            f"will stay near its prior): {details}"
        )

    print(f"Sensor count: {N_SENSORS}")
    print(f"Paired pose samples: {len(measured)}")
    print(f"Sensors used: {len(active_sensor_indices)}; excluded: {list(args.exclude_sensors)}")
    print("Using magnet positions directly from the pose CSV.")
    print("Fitting sensor X, Y and Z around the CSV positions.")
    print("Fitting gain and offset in sensor axes (X, -Y, -Z) relative to world XYZ.")
    print(f"Initial shared moment: {args.moment_initial:.6g} A*m^2")
    print(
        "Moment is calibrated with bounds and a prior around Br*V/mu0."
    )

    sensor_params, moment, result = optimize_calibration(
        args, sensor_positions, magnet_positions, directions, measured,
        active_sensor_indices,
    )
    errors_mt, _ = save_results(
        args.output_dir, sensor_params, moment, args, measured,
        magnet_positions, directions, active_sensor_indices,
    )
    print(f"\nSolver: {result.message}")
    print(f"Function evaluations: {result.nfev}")
    print(f"Calibrated moment: {moment:.9g} A*m^2")
    print(f"Overall field RMSE: {np.sqrt(np.mean(errors_mt[:, active_sensor_indices, :]**2)) * 1000.0:.6g} uT")
    print("\nSaved:")
    print(f"  {args.output_dir / 'calibrated_sensor_parameters.csv'}")
    print(f"  {args.output_dir / 'calibrated_moment.csv'}")
    print(f"  {args.output_dir / 'calibration_metrics.csv'}")
    print(f"  {args.output_dir / 'calibration_plots'}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, RuntimeError, OSError, pd.errors.ParserError) as exc:
        raise SystemExit(f"Calibration error: {exc}") from exc











