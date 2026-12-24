"""Numeric-only LabVIEW interface to Optimization/localize_5dof_lm.py.

LabVIEW owns file parsing, the sample loop, controls, plots and export.
solve_lm starts from the field. The separate solve_lm_gt entry point is
for offline benchmarks with a known reference pose, as in the original CLI.
"""

from functools import lru_cache
from pathlib import Path
import sys

import numpy as np

ROOT = str(Path(__file__).resolve().parents[1])
if ROOT not in sys.path:
    sys.path.insert(0, ROOT)

from Optimization import localize_5dof_lm as lm


def test_node():
    """No arguments. Use a 1D DBL array as the LabVIEW return type."""
    return [1.0, 2.0, 3.0]


def _ids(ids, label):
    if (not np.isfinite(ids).all() or (np.abs(ids) >= 2**53).any()
            or (ids != np.trunc(ids)).any() or np.unique(ids).size != len(ids)):
        raise ValueError(f"{label}: expected unique integer sample IDs.")


@lru_cache(maxsize=2)
def _model(calibration_bytes, moment, use_grid, sensor_xyz_bytes):
    """Cache the model by parameters and skip the grid with a known pose."""
    c = np.frombuffer(calibration_bytes, dtype=np.float64).reshape(16, 11)
    c = c[np.argsort(c[:, 0])]
    if not np.array_equal(c[:, 0], np.arange(1, 17)):
        raise ValueError("Calibration: expected sensor numbers 1..16.")
    if not np.isin(c[:, 1], [0, 1]).all():
        raise ValueError("Calibration: convert calibrated True/False to 1/0 in LabVIEW.")
    if sensor_xyz_bytes is not None:
        # Calibration is now sorted by sensor number. XYZ row 0 belongs to sensor 1.
        c[:, 2:5] = np.frombuffer(sensor_xyz_bytes, dtype=np.float64).reshape(16, 3)
    active = c[:, 1] == 1
    rows = c[active]
    if len(rows) < 3 or not np.isfinite(rows).all() or (rows[:, 8:11] <= 0).any():
        raise ValueError("Need at least 3 active sensors, finite XYZ/offsets and positive gains.")
    if not np.isfinite(moment) or moment <= 0:
        raise ValueError("Moment must be positive and finite in A m^2.")
    positions_m = rows[:, 2:5] / 1000.0
    grid = lm.prepare_seeds(positions_m, moment, lm.SENSOR_AXIS_SIGNS, None) if use_grid else None
    return active, positions_m, rows[:, 5:8], 1.0 / rows[:, 8:11], grid


def solve_lm(hall_row, calibration, moment, starts, max_nfev, sensor_xyz_mm=None):
    """One 49-value row (ID + 16 Bx, 16 By, 16 Bz in mT) -> 14 DBLs.

    Calibration: 16 x 11, sensor ID, active, XYZ mm, offsets mT, gains.
    Output: ID, XYZ mm, pitch/yaw deg, success, converged LM ms, seed ms,
    all LM ms, field residual uT, number of LM runs, nfev, status.
    """
    return _solve(hall_row, calibration, moment, starts, max_nfev, None, sensor_xyz_mm)


def solve_lm_gt(hall_row, calibration, moment, coordinate_row, max_nfev, sensor_xyz_mm=None):
    """Same 14 outputs as solve_lm, with one ground-truth start per sample.

    Input 4 is [ID, x_m, y_m, z_m, pitch_deg, yaw_deg, optional mx,my,mz].
    LabVIEW must pass the row with the same ID as the current Hall sample.
    Input 6 supplies sensor XYZ in mm as 16 x 3, in sensor order 1..16.
    Five-argument callers use the calibration XYZ.
    """
    if coordinate_row is None:
        raise ValueError("Ground-truth initialization requires a coordinate row.")
    return _solve(hall_row, calibration, moment, 1, max_nfev, coordinate_row, sensor_xyz_mm)


def _solve(hall_row, calibration, moment, starts, max_nfev, coordinate_row, sensor_xyz_mm):
    row = np.asarray(hall_row, dtype=np.float64)
    c = np.asarray(calibration, dtype=np.float64)
    if row.shape != (49,) or not np.isfinite(row).all():
        raise ValueError("Hall row must contain one sample ID and 48 finite fields in mT.")
    _ids(row[:1], "Hall")
    if c.shape != (16, 11):
        raise ValueError("Expected 16 x 11 calibration. Remove the header in LabVIEW.")
    if int(starts) != starts or starts < 1 or int(max_nfev) != max_nfev or max_nfev < 1:
        raise ValueError("Starts and max_nfev must be positive integers.")
    moment = float(moment)
    initial = None
    if coordinate_row is not None:
        ref = np.asarray(coordinate_row, dtype=np.float64)
        if ref.shape not in ((6,), (9,)) or ref[0] != row[0]:
            raise ValueError("Expected 6 or 9 coordinate values with the matching Hall sample ID.")
        position, axis = _reference_pose(ref[None, :])
        initial = np.column_stack((position, lm.angles_from_axis(axis)))[0]
    sensor_xyz_bytes = None
    if sensor_xyz_mm is not None:
        positions = np.asarray(sensor_xyz_mm, dtype=np.float64)
        if positions.shape != (16, 3) or not np.isfinite(positions).all():
            raise ValueError("Sensor XYZ: expected 16 x 3 finite values in mm, in sensor order 1..16.")
        sensor_xyz_bytes = positions.tobytes()
    active, xyz, offsets, correction, grid = _model(c.tobytes(), moment, initial is None, sensor_xyz_bytes)
    measured = row[1:].reshape(3, 16).T[active]
    corrected = (measured - offsets) * correction
    pose, _, info = lm.localize_sample(
        corrected, xyz, moment, lm.SENSOR_AXIS_SIGNS, grid, int(starts), int(max_nfev),
        initial_state=initial,
    )
    ok = bool(info["success"])
    if not ok:
        pose = np.full(5, np.nan)
    elapsed = info["optimization_ms"]
    return [float(x) for x in (
        row[0], *pose, ok, elapsed if ok else np.nan, info["seed_ms"], elapsed,
        info["field_rmse_uT"], info["lm_runs"], info["nfev"], info["lm_status"],
    )]


def _results(results):
    a = np.asarray(results, dtype=float)
    if a.ndim != 2 or a.shape[1] != 14 or not len(a):
        raise ValueError("Expected N x 14 results from an auto-indexed solve_lm output.")
    _ids(a[:, 0], "Results")
    if not np.isin(a[:, 6], [0, 1]).all():
        raise ValueError("Success flag must be 0 or 1.")
    ok = a[:, 6] == 1
    if not np.isfinite(a[ok, 1:8]).all() or not np.isfinite(a[:, 8:10]).all():
        raise ValueError("Invalid pose or missing timing values in results.")
    if (a[:, 8:10] < 0).any() or not np.array_equal(a[ok, 7], a[ok, 9]):
        raise ValueError("Inconsistent LM times.")
    return a, ok


def timing_lm(results):
    """Count, converged, %, mean, P95, sum, max, mean seed, all LM sum.

    Mean/P95/sum/max use successful frames only. Times are milliseconds.
    An empty successful set has zero total and undefined mean, P95 and max.
    """
    data, ok = _results(results)
    t = data[ok, 7]
    return [float(x) for x in (
        len(data), len(t), 100.0 * len(t) / len(data),
        t.mean() if t.size else np.nan,
        np.percentile(t, 95) if t.size else np.nan,
        t.sum(), t.max() if t.size else np.nan,
        data[:, 8].mean(), data[:, 9].sum(),
    )]


def _reference_pose(ref):
    if not np.isfinite(ref[:, :4]).all():
        raise ValueError("Reference position must be finite.")
    if ref.shape[1] == 9:
        axes = ref[:, 6:9]
        norms = np.linalg.norm(axes, axis=1, keepdims=True)
        if not np.isfinite(norms).all() or (norms == 0).any():
            raise ValueError("Reference directions must be finite and nonzero.")
        axes = axes / norms
    else:
        if not np.isfinite(ref[:, 4:6]).all():
            raise ValueError("Reference angles must be finite.")
        axes = lm.axis_from_angles(np.deg2rad(ref[:, 4:6]))
    return ref[:, 1:4] * 1000.0, axes


def score_lm(results, coordinates):
    """Return (7 RMSE values, N x 13 reference/error table) as a cluster.

    Coordinates: ID, XYZ in metres, pitch/yaw deg, mx,my,mz. As in the
    source script, prefer the direction vector when the last 3 columns exist.
    A six-column array with angles and no vector is also supported.
    """
    data, ok = _results(results)
    ref = np.asarray(coordinates, dtype=float)
    if ref.ndim != 2 or ref.shape[1] not in (6, 9) or not len(ref):
        raise ValueError("Expected coordinates: ID, x,y,z (m), pitch,yaw (deg), optional mx,my,mz.")
    _ids(ref[:, 0], "Coordinates")
    lookup = {key: i for i, key in enumerate(ref[:, 0])}
    missing = [int(key) for key in data[:, 0] if key not in lookup]
    if missing:
        raise ValueError(f"Coordinates missing sample IDs {missing[:5]}.")
    ref = ref[[lookup[key] for key in data[:, 0]]]
    positions_mm, axes = _reference_pose(ref)
    truth = np.column_stack((positions_mm, np.rad2deg(lm.angles_from_axis(axes))))
    diagnostics = [dict(success=bool(valid), seed_ms=row[8], optimization_ms=row[9])
                   for valid, row in zip(ok, data)]
    table, stats = lm.evaluate(data[:, 0], truth, axes, data[:, 1:6],
                               lm.axis_from_angles(np.deg2rad(data[:, 4:6])), diagnostics)
    metrics = [stats[f"rmse_{name}"] for name in lm.POSE_COLUMNS]
    metrics.extend([stats["rmse_position_3d_mm"], stats["rmse_axis_deg"]])
    columns = [f"error_{name}" for name in lm.POSE_COLUMNS]
    errors = table[columns + ["position_error_mm", "axis_error_deg"]].to_numpy()
    return metrics, np.column_stack((data[:, 0], truth, errors)).tolist()
