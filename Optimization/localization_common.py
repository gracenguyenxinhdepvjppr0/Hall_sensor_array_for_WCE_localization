"""CSV loaders, dipole LM solver, metrics and coordinate plots used by the localization scripts."""

from __future__ import annotations

from pathlib import Path
from time import perf_counter

import numpy as np
import pandas as pd
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator
from scipy.optimize import least_squares

from Calibration.calibrate_metrics import AXES, N_SENSORS, dipole_field_mt


POSITION_COLUMNS = ("x_mm", "y_mm", "z_mm")
ANGLE_COLUMNS = ("pitch_deg", "yaw_deg")
POSE_COLUMNS = (*POSITION_COLUMNS, *ANGLE_COLUMNS)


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


def load_calibration(sensor_path, moment_path, positions_path=None, *, sensor_z_shift_mm=0.0):
    frame, active, correction_gains, offsets_mt = load_sensor_corrections(sensor_path)
    if positions_path is None or Path(positions_path).resolve() == Path(sensor_path).resolve():
        positions_mm = numeric_columns(frame.loc[active], POSITION_COLUMNS, sensor_path)
    else:
        positions_frame = order_sensor_rows(pd.read_csv(positions_path), positions_path)
        positions_mm = numeric_columns(positions_frame, POSITION_COLUMNS, positions_path)[active]
        positions_mm[:, 2] += sensor_z_shift_mm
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


def prepare_seeds(positions_m, moment, field_axis_signs, custom_center_mm):
    """Cache the linear response to three orthogonal dipole directions on a grid."""
    sensor_mm = positions_m * 1000.0
    if custom_center_mm is None:
        x = np.linspace(sensor_mm[:, 0].min() - 30.0, sensor_mm[:, 0].max() + 30.0, 7)
        y = np.linspace(sensor_mm[:, 1].min() - 30.0, sensor_mm[:, 1].max() + 30.0, 7)
        distances = np.array([25.0, 50.0, 80.0, 120.0, 180.0, 270.0])
        z = np.r_[sensor_mm[:, 2].min() - distances, sensor_mm[:, 2].max() + distances]
        centers_mm = np.stack(np.meshgrid(x, y, z, indexing="ij"), axis=-1).reshape(-1, 3)
    else:
        centers_mm = np.asarray(custom_center_mm, dtype=float)[None, :]

    centers_m = np.repeat(centers_mm / 1000.0, 3, axis=0)
    basis = np.tile(np.eye(3), (len(centers_mm), 1))
    response = dipole_field_mt(centers_m, basis, positions_m, moment) * field_axis_signs
    response = response.reshape(len(centers_mm), 3, -1).transpose(0, 2, 1).copy()
    return centers_mm, response, np.linalg.pinv(response)


def choose_seeds(corrected, seed_grid, max_starts):
    centers_mm, response, inverse = seed_grid
    signal = corrected.ravel()
    axes = inverse @ signal
    lengths = np.linalg.norm(axes, axis=1, keepdims=True)
    axes = np.divide(axes, lengths, out=np.tile([1.0, 0.0, 0.0], (len(axes), 1)), where=lengths > 0)
    errors = (response @ axes[:, :, None]).squeeze(-1) - signal
    order = np.argsort(np.sum(errors**2, axis=1), kind="stable")
    chosen = []
    for index in order:
        # Spread restarts across the workspace to give LM different starting basins.
        if any(np.linalg.norm(centers_mm[index] - centers_mm[other]) < 45.0 for other in chosen):
            continue
        chosen.append(index)
        if len(chosen) == max_starts:
            break
    return np.column_stack((centers_mm[chosen], angles_from_axis(axes[chosen])))


def localize_sample(corrected, positions_m, moment, field_axis_signs,
                    seed_grid, max_starts, max_nfev, initial_state=None, *, field_operator=None, field_axes=None):
    """Fit center XYZ in mm and magnetic-axis pitch/yaw in radians using LM."""
    def field_error(state):
        prediction = dipole_field_mt(
            state[None, :3] / 1000.0, axis_from_angles(state[None, 3:]), positions_m, moment,
        ) * field_axis_signs
        error = prediction[0] - corrected
        return error if field_axes is None else error[:, field_axes]

    def residual(state):
        error = field_error(state)
        if field_operator is not None:
            error = field_operator @ error
        return error.ravel()

    if initial_state is None:
        start = perf_counter()
        seeds = choose_seeds(corrected, seed_grid, max_starts)
        seed_ms = (perf_counter() - start) * 1000.0
    else:
        seeds = initial_state[None, :]
        seed_ms = 0.0

    best = None
    lm_ms = 0.0
    nfev = 0
    for seed in seeds:
        start = perf_counter()
        try:
            fit = least_squares(residual, seed, method="lm", x_scale=[50, 50, 50, 1, 1],
                                max_nfev=max_nfev)
        except ValueError as exc:
            if str(exc) != "A sensor position coincides with a magnet center.":
                raise
            continue
        finally:
            lm_ms += (perf_counter() - start) * 1000.0
        nfev += fit.nfev
        if not np.isfinite(fit.cost) or not np.isfinite(fit.x).all():
            continue
        if best is None or (not fit.success, fit.cost) < (not best.success, best.cost):
            best = fit

    metrics = {"seed_ms": seed_ms, "optimization_ms": lm_ms, "lm_runs": len(seeds), "nfev": nfev}
    if best is None:
        return np.full(5, np.nan), np.full(3, np.nan), dict(
            metrics, success=False, lm_status=-1, field_rmse_uT=np.nan,
        )
    axis = axis_from_angles(best.x[3:])
    pose = np.r_[best.x[:3], np.degrees(angles_from_axis(axis))]
    field_residual = best.fun if field_operator is None else field_error(best.x)
    return pose, axis, dict(
        metrics, success=bool(best.success), lm_status=int(best.status),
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
