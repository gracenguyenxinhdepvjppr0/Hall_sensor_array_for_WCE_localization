"""Offline checks. Run python -B -m unittest LabVIEW.test_lm_nodes from Git."""
import unittest

import numpy as np

from LabVIEW import lm as node


class TestLabVIEW(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        lm = node.lm
        params, active, moment = lm.load_calibration(lm.SENSOR_CALIBRATION_CSV, lm.MOMENT_CSV)
        measured, ids = lm.load_sensor_channels(lm.MAGNETIC_CSV)
        cls.hall = np.column_stack([ids[:3], measured[:3].transpose(0, 2, 1).reshape(3, 48)])
        cls.cal = np.zeros((16, 11))
        cls.cal[:, 0] = np.arange(1, 17)
        cls.cal[:, 1] = active
        cls.cal[active, 2:] = np.hstack((params[:, :3] * 1000, params[:, 6:9], 1 / params[:, 3:6]))
        cls.moment = moment
        cls.results = np.array([node.solve_lm(r, cls.cal, moment, 4, 150) for r in cls.hall])
        cls.ref = lm.pd.read_csv(lm.GROUND_TRUTH_CSV).to_numpy(dtype=float)

    def test_original_field_solver(self):
        lm = node.lm
        p, active, m = lm.load_calibration(lm.SENSOR_CALIBRATION_CSV, lm.MOMENT_CSV)
        measured, _ = lm.load_sensor_channels(lm.MAGNETIC_CSV)
        xyz = p[:, :3]
        grid = lm.prepare_seeds(xyz, m, lm.SENSOR_AXIS_SIGNS, None)
        for sample, result in zip(measured[:3], self.results):
            pose, _, info = lm.localize_sample((sample[active] - p[:, 6:9]) * p[:, 3:6],
                                               xyz, m, lm.SENSOR_AXIS_SIGNS, grid, 4, 150)
            self.assertTrue(info["success"])
            np.testing.assert_allclose(result[1:6], pose, atol=0.001)
            self.assertEqual(result[11], info["lm_runs"])
            self.assertGreater(result[7], 0)
            self.assertEqual(result[7], result[9])

    def test_ground_truth_matches_original(self):
        lm = node.lm
        p, active, m = lm.load_calibration(lm.SENSOR_CALIBRATION_CSV, lm.MOMENT_CSV)
        measured, ids = lm.load_sensor_channels(lm.MAGNETIC_CSV)
        _, truth, axes = lm.load_ground_truth(lm.GROUND_TRUTH_CSV, ids, len(measured))
        seeds = np.column_stack((truth[:, :3], lm.angles_from_axis(axes)))
        for i, row in enumerate(self.hall):
            ref = self.ref[self.ref[:, 0] == row[0]][0].copy()
            ref[4:6] = 0  # The direction vector has priority when present.
            out = node.solve_lm_gt(row, self.cal, self.moment, ref, 150)
            pose, _, info = lm.localize_sample(
                (measured[i, active] - p[:, 6:9]) * p[:, 3:6], p[:, :3], m,
                lm.SENSOR_AXIS_SIGNS, None, 4, 150, initial_state=seeds[i])
            np.testing.assert_allclose(out[1:6], pose, atol=1e-5)
            self.assertEqual(out[8], 0)
            self.assertEqual(out[11], 1)
            self.assertEqual(out[12], info["nfev"])

    def test_ground_truth_required_and_aligned(self):
        hall = self.hall[0]
        ref = self.ref[self.ref[:, 0] == hall[0]][0]
        row = node.solve_lm_gt(hall, self.cal, self.moment, ref[:6], 150)
        self.assertEqual(row[11], 1)
        for bad in (None, ref[:5], [hall[0] + 1, *ref[1:]], [*ref[:6], 0, 0, 0]):
            with self.assertRaises(ValueError):
                node.solve_lm_gt(hall, self.cal, self.moment, bad, 150)

    def test_external_sensor_positions(self):
        hall, ref = self.hall[0], self.ref[0]
        cal = self.cal.copy()
        cal[2, 1] = 0
        xyz = cal[:, 2:5].copy()
        xyz[0] += [2., -3., 1.]
        cal[:, 2:5] = xyz
        expected = node.solve_lm_gt(hall, cal, self.moment, ref, 150)
        cal[:, 2:5] = np.nan
        actual = node.solve_lm_gt(hall, cal[::-1], self.moment, ref, 150, xyz)
        np.testing.assert_allclose(actual[:7], expected[:7])
        for invalid in (xyz.T, xyz[:-1], np.full_like(xyz, np.nan)):
            with self.assertRaisesRegex(ValueError, "Sensor XYZ"):
                node.solve_lm_gt(hall, cal, self.moment, ref, 150, invalid)

    def test_timer_excludes_failed_fits(self):
        r = self.results.copy()
        r[:, 9] = [2, 100, 4]
        r[:, 7] = [2, np.nan, 4]
        r[1, 6] = 0
        stats = node.timing_lm(r)
        np.testing.assert_allclose(stats[:7], [3, 2, 200/3, 3, 3.9, 6, 4])
        self.assertEqual(stats[8], 106)
        r[:, 6] = 0
        r[:, 7] = np.nan
        stats = node.timing_lm(r)
        self.assertTrue(np.isnan(stats[3:5]).all())
        self.assertEqual(stats[5], 0)
        self.assertTrue(np.isnan(node.score_lm(r, self.ref)[0]).all())

    def test_real_failure(self):
        r = node.solve_lm(self.hall[0], self.cal, self.moment, 1, 1)
        self.assertEqual(r[6], 0)
        self.assertTrue(np.isnan(r[7]))
        self.assertGreater(r[9], 0)

    def test_reference_order_and_units(self):
        scores, detail = node.score_lm(self.results, self.ref[::-1])
        self.assertEqual(len(scores), 7)
        self.assertEqual(np.shape(detail), (3, 13))
        np.testing.assert_allclose(np.asarray(detail)[:, 1:4], self.ref[:3, 1:4] * 1000)
        np.testing.assert_allclose(scores[5], np.linalg.norm(scores[:3]))
        with self.assertRaisesRegex(ValueError, "missing"):
            node.score_lm(self.results, self.ref[1:])
        with self.assertRaisesRegex(ValueError, "unique"):
            node.score_lm(self.results, np.vstack((self.ref, self.ref[0])))

    def test_input_shapes_and_settings(self):
        self.assertEqual(node.test_node(), [1., 2., 3.])
        for args in [(self.hall[0, 1:], self.cal, self.moment, 4, 150),
                     (self.hall[0], self.cal[1:], self.moment, 4, 150),
                     (self.hall[0], self.cal, 0, 4, 150),
                     (self.hall[0], self.cal, self.moment, 0, 150)]:
            with self.assertRaises(ValueError):
                node.solve_lm(*args)
