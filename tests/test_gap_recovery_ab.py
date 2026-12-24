import math
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gap_recovery_ab import tracking_stats, trajectory_stats, verify_weights


class RecoveryReplayTest(unittest.TestCase):
    def test_requires_an_effective_weight_change_at_the_same_solve(self):
        a = dict(t="123.0", n="12", imu_factors="8", boundary_factors="2", acc_w="0.003", bnd_wa_k="20")
        b = dict(a, bnd_wa_k="1")
        self.assertEqual(verify_weights([a], [b], 123.0, "test"), 123.0)
        with self.assertRaisesRegex(ValueError, "no BA solve"):
            verify_weights([a], [dict(b, t="122.0")], 123.0, "test")
        with self.assertRaisesRegex(ValueError, "no effective restoration"):
            verify_weights([dict(a, boundary_factors="0")], [dict(b, boundary_factors="0")], 123.0, "test")
        self.assertEqual(verify_weights(
            [dict(a, boundary_factors="0"), dict(a, t="124.0")],
            [dict(b, boundary_factors="0"), dict(b, t="124.0")], 123.0, "test"), 124.0)

    def test_unscaled_gt_error_exposes_bad_scale(self):
        t = np.arange(21) * 0.1
        p = np.column_stack((t, t * 0, t * 0))
        q = np.tile([1, 0, 0, 0], (len(t), 1))
        rot = np.tile(np.eye(3), (len(t), 1, 1))
        n, _, (metric, doubled) = trajectory_stats(t[1:-1], (t, p, q, 0.2),
                                                   [(p[1:-1], rot[1:-1]), (2 * p[1:-1], rot[1:-1])])
        self.assertEqual(n, 19)
        self.assertGreater(metric["rpe_pairs"], 0)
        self.assertAlmostEqual(metric["rpe_p90_pct"], 0.0)
        self.assertAlmostEqual(doubled["rpe_p90_pct"], 100.0)
        self.assertAlmostEqual(doubled["gt_to_est_scale"], 2.0)

    def test_no_error_pairs_across_pose_holes(self):
        t = np.arange(21) * 0.1
        p = np.column_stack((t, t * 0, t * 0))
        q = np.tile([1, 0, 0, 0], (len(t), 1))
        rot = np.tile(np.eye(3), (len(t), 1, 1))
        ids = [1, 2, 3, 11, 12, 13]
        _, _, (result,) = trajectory_stats(t[ids], (t, p, q, 0.2), [(p[ids], rot[ids])])
        self.assertEqual(result["rpe_pairs"], 0)
        self.assertTrue(math.isnan(result["rpe_p50_pct"]))

    def test_rejected_ba_does_not_count_as_visual_evidence(self):
        holdout = [dict(n="4", rmse_px="2", within_3px="3", ba_rejected="0"),
                   dict(n="100", rmse_px="0", within_3px="100", ba_rejected="1")]
        stats = tracking_stats([dict(state="1", n_inliers="34"), dict(state="4", n_inliers="0")],
                               [dict(ba_reject="1")], holdout, [5.0])
        self.assertEqual(stats["tracked"], 1)
        self.assertEqual(stats["resets"], 1)
        self.assertEqual(stats["rejects"], 1)
        self.assertEqual(stats["holdout_n"], 4)
        self.assertEqual(stats["holdout_rmse_px"], 2)
        self.assertEqual(stats["holdout_3px_pct"], 75)


if __name__ == "__main__":
    unittest.main()
