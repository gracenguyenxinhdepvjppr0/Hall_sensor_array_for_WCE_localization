"""Compare the original LM loop and the numerical LabVIEW adapter in Python.

Run: python -B LabVIEW/benchmark_lm.py --out LabVIEW/benchmark_results
Use a new output directory. No LabVIEW runtime, UI, file I/O or plotting
is included in per-sample times. Inputs use the current calibration layout.
"""

import argparse
from pathlib import Path
from time import perf_counter

import numpy as np
import pandas as pd

import lm as node

lm = node.lm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--rounds", type=int, default=4)
    parser.add_argument("--sensor-positions", type=Path, help="Fixed sensor XYZ in mm, as in the original CLI.")
    parser.add_argument("--gt-only", action="store_true",
                        help="Compare the two ground-truth entry points only.")
    args = parser.parse_args()
    if args.rounds < 2 or args.rounds % 2:
        parser.error("--rounds should be positive and even to balance call order.")
    if args.out.exists():
        parser.error("Choose a new output directory.")

    params, active, moment = lm.load_calibration(lm.SENSOR_CALIBRATION_CSV, lm.MOMENT_CSV, args.sensor_positions)
    sensor_xyz_mm = None
    if args.sensor_positions:
        positions = lm.order_sensor_rows(pd.read_csv(args.sensor_positions), args.sensor_positions)
        sensor_xyz_mm = lm.numeric_columns(positions, lm.POSITION_COLUMNS, args.sensor_positions).tolist()
    measured, ids = lm.load_sensor_channels(lm.MAGNETIC_CSV)
    ids, truth, directions = lm.load_ground_truth(lm.GROUND_TRUTH_CSV, ids, len(measured))
    signs = lm.SENSOR_AXIS_SIGNS
    xyz, gains, offsets = np.hsplit(params, 3)
    corrected = (measured[:, active] - offsets) * gains
    grid = None if args.gt_only else lm.prepare_seeds(xyz, moment, signs, None)
    known = np.column_stack((truth[:, :3], lm.angles_from_axis(directions)))
    raw = pd.read_csv(lm.SENSOR_CALIBRATION_CSV)
    raw["calibrated"] = raw.calibrated.astype(str).str.lower().map({"true": 1, "false": 0})
    columns = ["sensor_number", "calibrated", *lm.POSITION_COLUMNS,
               *[f"offset_{a}_mT" for a in lm.AXES], *[f"gain_{a}" for a in lm.AXES]]
    calibration = raw[columns].to_numpy(dtype=float).tolist()
    hall = np.column_stack((ids, measured.transpose(0, 2, 1).reshape(len(ids), 48))).tolist()
    reference = pd.read_csv(lm.GROUND_TRUTH_CSV)[
        ["sample_id", "x", "y", "z", "pitch", "yaw", "mx", "my", "mz"]
    ].to_numpy(dtype=float)

    coordinates = pd.DataFrame(reference).set_index(0, drop=False).loc[ids].to_numpy().tolist()

    def run(case, i):
        starts = 1 if case.endswith("1") else 4
        if case == "node_gt":
            start = perf_counter()
            row = node.solve_lm_gt(hall[i], calibration, moment, coordinates[i], 150, sensor_xyz_mm)
            wall = (perf_counter() - start) * 1000
        elif case.startswith("node"):
            start = perf_counter()
            row = node.solve_lm(hall[i], calibration, moment, starts, 150, sensor_xyz_mm)
            wall = (perf_counter() - start) * 1000
        else:
            seed = known[i] if case == "original_gt" else None
            start = perf_counter()
            pose, _, diag = lm.localize_sample(corrected[i], xyz, moment, signs, grid if seed is None else None,
                                               starts, 150, initial_state=seed)
            wall = (perf_counter() - start) * 1000
            ok = diag["success"]
            elapsed = diag["optimization_ms"]
            row = [ids[i], *pose, int(ok), elapsed if ok else np.nan,
                   diag["seed_ms"], elapsed, diag["field_rmse_uT"],
                   diag["lm_runs"], diag["nfev"], diag["lm_status"]]
        return [*row, wall]

    cases = ["original_gt", "node_gt"]
    if not args.gt_only:
        cases.extend(["original_field1", "node_field1", "original_field4", "node_field4"])
    for case in cases:
        run(case, 0)  # Exclude the first call and grid construction on both sides.
    samples = np.empty((len(cases), args.rounds, len(ids), 15))
    for r in range(args.rounds):
        for i in range(len(ids)):
            # Rotate the first case, reversing each pair of rounds for each ID.
            order = np.roll(np.arange(len(cases)), (i + r // 2) % len(cases))
            for j in (order if r % 2 == 0 else order[::-1]):
                samples[j, r, i] = run(cases[j], i)
        print(f"Round {r+1}/{args.rounds} done", flush=True)

    # Check identical poses, success, residuals, actual LM starts and nfev.
    compare_cols = [0, 1, 2, 3, 4, 5, 6, 10, 11, 12, 13]
    np.testing.assert_array_equal(samples[:2, :, :, 11], 1)
    np.testing.assert_array_equal(samples[:2, :, :, 8], 0)
    for j in range(0, len(cases), 2):
        a = samples[j, :, :, compare_cols]
        b = samples[j+1, :, :, compare_cols]
        np.testing.assert_allclose(a, b, atol=1e-9, rtol=0, equal_nan=True)
        print(cases[j], "max abs pose difference",
              np.nanmax(np.abs(samples[j, :, :, 1:6] - samples[j+1, :, :, 1:6])))
    per_id = pd.DataFrame({"sample_id": ids})
    summaries, rounds = [], []
    for case, group in zip(cases, samples):
        rmse, detail = node.score_lm(group[0, :, :14], reference)
        d = np.array(detail)[:, 11]
        per_id[case + "_error_mm"] = d
        per_id[case + "_median_lm_ms"] = np.nanmedian(group[:, :, 7], axis=0)
        per_id[case + "_median_python_ms"] = np.median(group[:, :, 14], axis=0)
        per_id[case + "_nfev"] = group[0, :, 12].astype(int)
        for r, run_data in enumerate(group):
            stats = node.timing_lm(run_data[:, :14])
            rounds.append(dict(case=case, run=r+1, mean_lm_ms=stats[3], p95_lm_ms=stats[4],
                               mean_python_ms=run_data[:, 14].mean()))
        lm_times = group[:, :, 7]
        wall = group[:, :, 14]
        summaries.append(dict(
            case=case, rounds=args.rounds, n_samples=len(ids), n_converged=int(group[0, :, 6].sum()),
            mean_lm_ms=np.nanmean(lm_times), p95_lm_ms=np.nanpercentile(lm_times, 95),
            mean_seed_ms=group[:, :, 8].mean(), mean_python_ms=wall.mean(),
            p95_python_ms=np.percentile(wall, 95), mean_nfev=group[:, :, 12].mean(),
            mean_lm_runs=group[:, :, 11].mean(), rmse_x_mm=rmse[0], rmse_y_mm=rmse[1],
            rmse_z_mm=rmse[2], rmse_pitch_deg=rmse[3], rmse_yaw_deg=rmse[4],
            rmse_3d_mm=rmse[5], rmse_axis_deg=rmse[6], median_error_mm=np.nanmedian(d),
            p95_error_mm=np.nanpercentile(d, 95), max_error_mm=np.nanmax(d)))
    summary = pd.DataFrame(summaries)
    args.out.mkdir(parents=True, exist_ok=False)
    summary.to_csv(args.out / "summary.csv", index=False)
    pd.DataFrame(rounds).to_csv(args.out / "rounds.csv", index=False)
    per_id.to_csv(args.out / "by_sample.csv", index=False)
    print(summary.round(5).to_string(index=False))


if __name__ == "__main__":
    main()
