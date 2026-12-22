"""Compare Dir-Est, Sec-Der and two hybrids on a 4x4 Hall array.

All methods use the same calibrated field and one ground-truth seed per frame.
Field predictions use fitted sensor XYZ from the calibration CSV by default.
The nominal 4x4 array defines the Sec-Der neighbors, corners and grid spacing.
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
import re
from pathlib import Path
from time import perf_counter

import numpy as np
import pandas as pd
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator
from scipy.optimize import least_squares


REPO_ROOT = Path(__file__).resolve().parents[1]
MAGNETIC_CSV = REPO_ROOT / "Data/Magnetic/Random_data_171226.csv"
GROUND_TRUTH_CSV = REPO_ROOT / "Data/Coordinates/Random_points_coordinates_171226.csv"
GRID_POSITIONS_CSV = REPO_ROOT / "Data/Sensors/Hall_sensor_positions_20261217_145817.csv"
SENSOR_CALIBRATION_CSV = REPO_ROOT / "Calibration/calibrated_sensor_parameters.csv"
MOMENT_CSV = REPO_ROOT / "Calibration/calibrated_moment.csv"
OUTPUT_DIR = Path(__file__).resolve().parent / "results_sec_der_dir_est"
METHOD_LABELS = {
    "dir_est": "Dir-Est",
    "sec_der": "Sec-Der",
    "hybrid": "Hybrid",
    "corner_sec_der": "Corner + Sec-Der",
}

N_SENSORS = 16
AXES = ("Bx", "By", "Bz")
SENSOR_AXIS_SIGNS = (1.0, -1.0, -1.0)  # World XYZ to sensor XYZ.
MU0_OVER_4PI = 1e-7
POSITION_COLUMNS = ("x_mm", "y_mm", "z_mm")
ANGLE_COLUMNS = ("pitch_deg", "yaw_deg")
POSE_COLUMNS = (*POSITION_COLUMNS, *ANGLE_COLUMNS)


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


def numeric_columns(frame, columns, path):
    missing = set(columns) - set(frame.columns)
    if missing:
        raise ValueError(f"{path}: missing columns {', '.join(sorted(missing))}.")
    values = frame[list(columns)].apply(pd.to_numeric, errors="coerce").to_numpy(dtype=float, copy=True)
    if len(values) == 0 or not np.isfinite(values).all():
        raise ValueError(f"{path}: expected finite values in {', '.join(columns)}.")
    return values


def order_sensor_rows(frame, path):
    if len(frame) != N_SENSORS:
        raise ValueError(f"{path}: expected exactly {N_SENSORS} sensor rows.")
    if "sensor_number" in frame:
        frame = frame.sort_values("sensor_number")
        if not np.array_equal(frame["sensor_number"].to_numpy(), np.arange(1, N_SENSORS + 1)):
            raise ValueError(f"{path}: expected one row for each sensor 1 through {N_SENSORS}.")
    return frame


def load_sensor_corrections(sensor_path):
    """Load reciprocal correction gains and offsets in mT for active sensors."""
    frame = pd.read_csv(sensor_path)
    if not {"sensor_number", "calibrated"}.issubset(frame.columns):
        raise ValueError(f"{sensor_path}: expected sensor_number and calibrated columns.")
    frame = order_sensor_rows(frame, sensor_path)
    flags = frame["calibrated"].astype(str).str.strip().str.lower()
    if not flags.isin(("true", "false")).all():
        raise ValueError(f"{sensor_path}: calibrated must be True or False.")
    active = flags.eq("true").to_numpy()
    if active.sum() < 3:
        raise ValueError(f"{sensor_path}: need at least three calibrated sensors.")
    active_frame = frame.loc[active]
    gain_columns = tuple(f"gain_{axis}" for axis in AXES)
    gains = numeric_columns(active_frame, gain_columns, sensor_path)
    if np.any(gains <= 0):
        raise ValueError(f"{sensor_path}: active sensor gains must be positive.")

    offset_columns_ut = tuple(f"offset_{axis}_uT" for axis in AXES)
    if set(offset_columns_ut).intersection(frame.columns):
        offsets_mt = numeric_columns(active_frame, offset_columns_ut, sensor_path) / 1000.0
    else:
        offset_columns_mt = tuple(f"offset_{axis}_mT" for axis in AXES)
        offsets_mt = numeric_columns(active_frame, offset_columns_mt, sensor_path)
    return frame, active, 1.0 / gains, offsets_mt


def load_calibration(sensor_path, moment_path, positions_path=None):
    frame, active, correction_gains, offsets_mt = load_sensor_corrections(sensor_path)
    if positions_path is None or Path(positions_path).resolve() == Path(sensor_path).resolve():
        positions_mm = numeric_columns(frame.loc[active], POSITION_COLUMNS, sensor_path)
    else:
        positions_frame = order_sensor_rows(pd.read_csv(positions_path), positions_path)
        positions_mm = numeric_columns(positions_frame, POSITION_COLUMNS, positions_path)[active]
    params = np.column_stack((positions_mm / 1000.0, correction_gains, offsets_mt))

    moments = numeric_columns(pd.read_csv(moment_path), ("moment_magnitude_A_m2",), moment_path)
    if len(moments) != 1 or moments[0, 0] <= 0:
        raise ValueError(f"{moment_path}: expected one positive moment magnitude in A*m^2.")
    return params, active, float(moments[0, 0])


def axis_from_angles(angles_rad):
    pitch, yaw = np.moveaxis(angles_rad, -1, 0)
    return np.stack((np.cos(pitch) * np.cos(yaw), np.cos(pitch) * np.sin(yaw),
                     np.sin(pitch)), axis=-1)


def angles_from_axis(axis):
    x, y, z = np.moveaxis(axis, -1, 0)
    return np.stack((np.arctan2(z, np.hypot(x, y)), np.arctan2(y, x)), axis=-1)


def load_ground_truth(path, magnetic_ids, sample_count):
    frame = pd.read_csv(path)
    if magnetic_ids is None or "sample_id" not in frame:
        print("Pairing by row order because at least one CSV has no sample_id.")
    if "sample_id" in frame:
        ids = frame["sample_id"]
        if ids.isna().any() or not ids.is_unique:
            raise ValueError(f"{path}: sample_id values must be present and unique.")
        if magnetic_ids is not None:
            if set(ids) != set(magnetic_ids):
                raise ValueError(f"{path}: sample_id values differ from the magnetic CSV.")
            frame = frame.set_index("sample_id").loc[magnetic_ids].reset_index()
        sample_ids = frame["sample_id"].to_numpy()
    else:
        sample_ids = magnetic_ids if magnetic_ids is not None else np.arange(1, sample_count + 1)
    if len(frame) != sample_count:
        raise ValueError(f"{path}: expected {sample_count} rows to match the magnetic CSV.")

    if set(POSITION_COLUMNS).issubset(frame.columns):
        positions_mm = numeric_columns(frame, POSITION_COLUMNS, path)
    else:
        positions_mm = 1000.0 * numeric_columns(frame, ("x", "y", "z"), path)

    direction_columns = ("mx", "my", "mz")
    if set(direction_columns).issubset(frame.columns):
        axes = numeric_columns(frame, direction_columns, path)
        norms = np.linalg.norm(axes, axis=1, keepdims=True)
        if np.any(norms == 0):
            raise ValueError(f"{path}: magnet axes must have nonzero length.")
        axes /= norms
    elif set(ANGLE_COLUMNS).issubset(frame.columns):
        axes = axis_from_angles(np.radians(numeric_columns(frame, ANGLE_COLUMNS, path)))
    elif {"pitch", "yaw"}.issubset(frame.columns):
        axes = axis_from_angles(np.radians(numeric_columns(frame, ("pitch", "yaw"), path)))
    else:
        axes = np.full_like(positions_mm, np.nan)
    return sample_ids, np.column_stack((positions_mm, np.degrees(angles_from_axis(axes)))), axes


def localize_sample(corrected, positions_m, moment, seed, max_nfev, *, field_operator=None, field_axes=None):
    """Fit one pose using the selected field components and spatial operator."""
    def field_error(state):
        prediction = dipole_field_mt(
            state[None, :3] / 1000.0, axis_from_angles(state[None, 3:]), positions_m, moment,
        ) * SENSOR_AXIS_SIGNS
        error = prediction[0] - corrected
        return error if field_axes is None else error[:, field_axes]

    def residual(state):
        error = field_error(state)
        if field_operator is not None:
            error = field_operator @ error
        return error.ravel()

    start = perf_counter()
    try:
        fit = least_squares(residual, seed, method="lm", x_scale=[50, 50, 50, 1, 1], max_nfev=max_nfev)
    except ValueError as exc:
        if str(exc) != "A sensor position coincides with a magnet center.":
            raise
        fit = None
    elapsed_ms = (perf_counter() - start) * 1000.0
    metrics = {"seed_ms": 0.0, "optimization_ms": elapsed_ms, "lm_runs": 1,
               "nfev": fit.nfev if fit is not None else 0}
    if fit is None or not np.isfinite(fit.cost) or not np.isfinite(fit.x).all():
        return np.full(5, np.nan), np.full(3, np.nan), dict(
            metrics, success=False, lm_status=-1, field_rmse_uT=np.nan,
        )

    axis = axis_from_angles(fit.x[3:])
    pose = np.r_[fit.x[:3], np.degrees(angles_from_axis(axis))]
    field_residual = fit.fun if field_operator is None else field_error(fit.x)
    return pose, axis, dict(
        metrics, success=bool(fit.success), lm_status=int(fit.status),
        field_rmse_uT=1000.0 * np.sqrt(np.mean(field_residual**2)),
    )


def evaluate(sample_ids, truth, truth_axes, estimated, estimated_axes, diagnostics):
    results = pd.DataFrame(diagnostics)
    results.insert(0, "sample_id", sample_ids)
    valid = results["success"].to_numpy()
    errors = estimated - truth
    errors[:, 3:] = (errors[:, 3:] + 180) % 360 - 180
    errors[~valid] = np.nan
    distance = np.linalg.norm(errors[:, :3], axis=1)
    axis_error = np.degrees(np.arctan2(
        np.linalg.norm(np.cross(truth_axes, estimated_axes), axis=1),
        np.sum(truth_axes * estimated_axes, axis=1),
    ))
    axis_error[~valid] = np.nan

    def rmse(values):
        finite = values[np.isfinite(values)]
        return float(np.sqrt(np.mean(finite**2))) if finite.size else np.nan

    summary = {"n_samples": len(results), "n_converged": int(valid.sum()),
               "n_orientation_evaluated": int(np.isfinite(axis_error).sum())}
    for index, column in enumerate(POSE_COLUMNS):
        results[f"estimated_{column}"] = estimated[:, index]
        results[f"ground_truth_{column}"] = truth[:, index]
        results[f"error_{column}"] = errors[:, index]
        summary[f"rmse_{column}"] = rmse(errors[:, index])
    results["position_error_mm"] = distance
    results["axis_error_deg"] = axis_error
    summary["rmse_position_3d_mm"] = rmse(distance)
    summary["rmse_axis_deg"] = rmse(axis_error)
    summary["optimization_total_ms"] = float(results["optimization_ms"].sum())
    summary["optimization_mean_ms"] = float(results["optimization_ms"].mean())
    summary["optimization_p95_ms"] = float(results["optimization_ms"].quantile(0.95))
    converged_times = results.loc[valid, "optimization_ms"]
    summary["convergence_total_ms"] = float(converged_times.sum())
    summary["convergence_mean_ms"] = float(converged_times.mean())
    summary["convergence_p95_ms"] = float(converged_times.quantile(0.95))
    summary["seed_mean_ms"] = float(results["seed_ms"].mean())
    return results, summary


def save_coordinate_plot(results, path=None, *, estimates=None,
                         title="Ground truth and LM position estimates", connect_trajectory=False,
                         window=False, use_sample_ids=False, reference_xyz_mm=None, toggle_estimates=False):
    """Plot positions in 3D and by sample, optionally with a background point cloud."""
    truth_columns = [f"ground_truth_{column}" for column in POSITION_COLUMNS]
    estimate_columns = [f"estimated_{column}" for column in POSITION_COLUMNS]
    trajectories = {"Ground truth": results[truth_columns].to_numpy(dtype=float)}
    estimates = {"LM estimate": results} if estimates is None else estimates
    for label, table in estimates.items():
        if not table["sample_id"].equals(results["sample_id"]):
            raise ValueError(f"{label}: expected the same sample order as ground truth.")
        xyz = table[estimate_columns].to_numpy(dtype=float, copy=True)
        xyz[~table["success"].to_numpy(dtype=bool)] = np.nan
        trajectories[label] = xyz

    sample_order = np.arange(1, len(results) + 1)
    sample_axis, sample_label = sample_order, "Sample order"
    if use_sample_ids:
        numeric_ids = pd.to_numeric(results["sample_id"], errors="coerce").to_numpy(dtype=float)
        if np.isfinite(numeric_ids).all() and results["sample_id"].is_unique:
            sample_axis, sample_label = numeric_ids, "Sample ID (original CSV)"
    truth_color = "#182D49" if connect_trajectory else "#185C91"
    colors = (truth_color, "#B54917", "#117B73", "#74419C", "#2062AB")
    line_styles = ("-", "--", "-.", ":", (0, (5, 2, 1, 2, 1, 2)))
    plot_widths = (1.2, 0.85) if connect_trajectory else (1.4, 1.1)
    marker = None if connect_trajectory and len(results) >= 500 else "."
    show_controls = window and toggle_estimates and bool(estimates)

    if window:
        from matplotlib import pyplot as plt

        figure = plt.figure(figsize=(14 if show_controls else 12, 6.8), layout="constrained")
    else:
        figure = Figure(figsize=(12, 6.8), layout="constrained")
        FigureCanvasAgg(figure)
    figure.get_layout_engine().set(w_pad=0.14, h_pad=0.10)
    figure.suptitle(title, fontsize=16, fontweight="bold")
    widths = (0.36, 1.08, 1) if show_controls else (1.08, 1)
    grid = figure.add_gridspec(3, len(widths), width_ratios=widths)

    spatial = figure.add_subplot(grid[:, -2], projection="3d")
    spatial.set_title("3D trajectory" if connect_trajectory else "3D positions", loc="left")
    spatial.set(xlabel="X (mm)", ylabel="Y (mm)", zlabel="Z (mm)")
    plotted = np.vstack(list(trajectories.values()))
    if reference_xyz_mm is not None:
        reference_xyz_mm = np.unique(reference_xyz_mm, axis=0)
        spatial.scatter(*reference_xyz_mm.T, s=9, color="#AEB8C5", alpha=0.55,
                        depthshade=False, label="Full ground-truth grid", zorder=1)
        spatial.computed_zorder = False
        plotted = np.vstack((plotted, reference_xyz_mm))
    default_z_locator = spatial.zaxis.get_major_locator()

    def set_spatial_aspect(points):
        span = np.ptp(points, axis=0)
        spatial.set_box_aspect(np.maximum(span, 1.0))
        locator = MaxNLocator(nbins=3) if span[2] < 0.25 * max(span[:2]) else default_z_locator
        spatial.zaxis.set_major_locator(locator)

    set_spatial_aspect(plotted[np.isfinite(plotted).all(axis=1)])

    x_plot = figure.add_subplot(grid[0, -1])
    x_plot.set_title("Coordinates by sample", loc="left")
    axis_plots = (x_plot, figure.add_subplot(grid[1, -1], sharex=x_plot),
                  figure.add_subplot(grid[2, -1], sharex=x_plot))
    estimate_artists = {}
    for index, (label, xyz) in enumerate(trajectories.items()):
        color = colors[index % len(colors)]
        style = line_styles[index % len(line_styles)]
        is_truth = index == 0
        if connect_trajectory:
            spatial_artist, = spatial.plot(*xyz.T, label=label, color=color, linestyle=style,
                                           linewidth=1.2 if is_truth else 0.8, alpha=1.0 if is_truth else 0.55,
                                           zorder=4 if is_truth else 2)
        else:
            spatial_artist = spatial.scatter(*xyz.T, s=14 if is_truth else 18, marker="o" if is_truth else "x",
                                             color=color, label=label, depthshade=False, zorder=3 if is_truth else 2)
        artists = [spatial_artist]
        for axis, subplot in enumerate(axis_plots):
            line, = subplot.plot(sample_axis, xyz[:, axis], label=label, color=color,
                                 linestyle="None" if use_sample_ids and not connect_trajectory else style,
                                 linewidth=plot_widths[0 if is_truth else 1], marker=marker, markersize=2.5,
                                 alpha=0.8 if connect_trajectory and not is_truth else 1.0,
                                 zorder=4 if is_truth else 2)
            artists.append(line)
        if not is_truth:
            estimate_artists[label] = artists

    legend_handles, legend_labels = spatial.get_legend_handles_labels()
    if show_controls:
        from matplotlib.widgets import CheckButtons

        panel = figure.add_subplot(grid[0, 0])
        panel.set_title("Estimated paths", loc="left", fontsize=11)
        selector = CheckButtons(panel, list(estimate_artists), [True] * len(estimate_artists))
        for index, text in enumerate(selector.labels, start=1):
            text.set_color(colors[index % len(colors)])

        def toggle_path(label):
            selected_artists = estimate_artists[label]
            visible = not selected_artists[0].get_visible()
            for artist in selected_artists:
                artist.set_visible(visible)

            visible_xyz = [xyz for name, xyz in trajectories.items()
                           if name not in estimate_artists or estimate_artists[name][0].get_visible()]
            if reference_xyz_mm is not None:
                visible_xyz.append(reference_xyz_mm)
            points = np.vstack(visible_xyz)
            points = points[np.isfinite(points).all(axis=1)]
            spatial.set_autoscale_on(True)
            spatial.auto_scale_xyz(*points.T, had_data=False)
            set_spatial_aspect(points)
            for subplot in axis_plots:
                subplot.relim(visible_only=True)
                subplot.autoscale(enable=True, axis="y")
            figure.canvas.draw_idle()

        selector.on_clicked(toggle_path)
        # Matplotlib keeps weak references to widget callbacks.
        figure._estimate_selector = selector
        legend_handles, legend_labels = zip(*(
            (handle, label) for handle, label in zip(legend_handles, legend_labels, strict=True)
            if label not in estimate_artists
        ))
    spatial.legend(legend_handles, legend_labels, loc="upper left", frameon=False)

    for axis_name, subplot in zip("XYZ", axis_plots):
        subplot.set_ylabel(f"{axis_name} (mm)")
        subplot.ticklabel_format(axis="y", useOffset=False)
        subplot.grid(axis="y", color="#DBE1E7", linewidth=0.6)
        subplot.set_axisbelow(True)
    for subplot in axis_plots[:-1]:
        subplot.tick_params(labelbottom=False)
    if use_sample_ids:
        axis_plots[-1].margins(x=0.01)
    else:
        axis_plots[-1].set_xlim(0.5, len(results) + 0.5)
    axis_plots[-1].set_xlabel(sample_label)
    axis_plots[-1].xaxis.set_major_locator(MaxNLocator(integer=True))
    if show_controls:
        # Keep the controls and plots stationary as the axis limits and 3D view change.
        figure.canvas.draw()
        figure.set_layout_engine("none")
    if path is not None:
        figure.savefig(path, dpi=180)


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
            runs[name].append(localize_sample(
                sample, positions_m, moment, seed, max_nfev, field_operator=operators[name], field_axes=field_axes,
            ))
        if index % 500 == 0 or index == len(corrected):
            print(f"Compared {index}/{len(corrected)} samples.", flush=True)
    return runs


def summarize_runs(runs, sample_ids, truth, truth_axes):
    tables = {}
    summaries = {}
    for name, solutions in runs.items():
        poses, axes, diagnostics = zip(*solutions)
        tables[name], summaries[name] = evaluate(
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
    save_coordinate_plot(
        ground_truth, path,
        estimates={METHOD_LABELS[name]: table for name, table in tables.items()},
        title=title, connect_trajectory=consecutive,
        window=window, use_sample_ids=True, toggle_estimates=window,
    )


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--magnetic", type=Path, default=MAGNETIC_CSV)
    parser.add_argument("--ground-truth", type=Path, default=GROUND_TRUTH_CSV)
    parser.add_argument("--sensor-positions", type=Path,
                        help="Override sensor XYZ in mm (default: fitted XYZ from --calibration)")
    parser.add_argument("--grid-positions", type=Path,
                        help="Nominal regular grid CSV for Sec-Der (default: --sensor-positions if supplied, "
                             "otherwise the 171226 array)")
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
    grid_path = args.grid_positions or args.sensor_positions or GRID_POSITIONS_CSV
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
    inputs = (args.magnetic, args.ground_truth, args.sensor_positions, grid_path, args.calibration, args.moment)
    outputs = {path.resolve() for path in (summary_path, *poses_paths.values(), plot_path, *figure_paths.values())}
    if outputs & {path.resolve() for path in inputs if path is not None}:
        parser.error("Choose an output directory that will not overwrite an input CSV.")

    try:
        params, active, moment = load_calibration(
            args.calibration, args.moment, args.sensor_positions,
        )
        if not active.all():
            raise ValueError("This comparison requires 16 calibrated sensors for all four Sec-Der stencils.")
        positions_m, correction_gains, offsets_mt = np.hsplit(params, 3)
        grid_frame = order_sensor_rows(pd.read_csv(grid_path), grid_path)
        grid_mm = numeric_columns(grid_frame, POSITION_COLUMNS, grid_path)
        stencil, dx, dy = laplacian_4x4(grid_mm / 1000.0)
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
        n_parameters = len(POSE_COLUMNS)
        for name, count in residual_counts.items():
            if count < n_parameters:
                print(f"Skipping {METHOD_LABELS[name]} for {field_label}: "
                      f"LM needs at least {n_parameters} residuals and this method has {count}.", flush=True)
                del operators[name]
        measured, magnetic_ids = load_sensor_channels(args.magnetic)
        if len(measured) == 0:
            raise ValueError(f"{args.magnetic}: no magnetic samples.")
        corrected = (measured[:, active] - offsets_mt) * correction_gains
        sample_ids, truth, truth_axes = load_ground_truth(args.ground_truth, magnetic_ids, len(measured))
        if not np.isfinite(truth_axes).all():
            raise ValueError(f"{args.ground_truth}: ground-truth seeds require pitch/yaw or mx,my,mz.")
        initial_states = np.column_stack((truth[:, :3], angles_from_axis(truth_axes)))

        sensor_z_mm = positions_m[:, 2] * 1000.0
        print(f"Sensor Z from CSV: {sensor_z_mm.min():g} to {sensor_z_mm.max():g} mm.", flush=True)
        print(f"Sensor calibration: {args.calibration.resolve()}")
        print(f"Sec-Der grid: {grid_path.resolve()} (dx={dx * 1000:g}, dy={dy * 1000:g} mm)")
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
                grid_positions_csv=str(grid_path.resolve()),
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
