import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gap_recovery_probe import Imu, audit, choose, predict, probes


class RecoveryProbeTest(unittest.TestCase):
    def test_prediction_freezes_source_state(self):
        state = dict(px=100, py=200, pz=300, qx=0, qy=0, qz=0, qw=1,
                     vx=1, vy=0, vz=0, bax=0.1, bay=0, baz=0, bgx=0, bgy=0, bgz=0)
        dt = np.full(10, 0.1)
        readings = np.tile([0, 0, 0, 2.1, 0, 9.81], (10, 1))
        dp, dr, excitation = predict(state, (dt, readings))
        np.testing.assert_allclose(dp, [2, 0, 0], atol=1e-12)
        np.testing.assert_allclose(dr, np.eye(3))
        self.assertAlmostEqual(excitation, 0)

    def test_missing_evidence_breaks_streak_and_timer_excludes_deadline(self):
        rows = [dict(end=i, status=status) for i, status in enumerate(
            ["pass", "low_excitation", "pass", "pass"], start=1)]
        self.assertIsNone(choose(rows, 4))
        self.assertEqual(choose(rows, 5), 4)

    def test_frame_cut_does_not_produce_a_prediction(self):
        self.assertEqual(list(probes({0.0: {}, 0.75: {}}, {}, None, [0.5])),
                         [dict(start=0.0, end=0.75, status="frame_cut")])

    def test_audit_uses_the_probe_after_selection(self):
        rows = [dict(start=0, end=1, live_step=1, normal_step=1),
                dict(start=1, end=2, live_step=1, normal_step=1.2)]
        gt = (np.array([0., 1., 2.]), np.array([[0., 0, 0], [1., 0, 0], [2., 0, 0]]),
              np.tile([1., 0, 0, 0], (3, 1)), 1.0)
        self.assertEqual(audit(rows, 1, gt)[0], "fail")

    def test_missing_imu_samples_cannot_be_interpolated_across_gap(self):
        imu = Imu.__new__(Imu)
        imu.t = np.array([0, 0.01, 0.02, 0.20, 0.21])
        imu.values = np.zeros((5, 6))
        imu.max_step = 0.03
        imu.removed = None
        self.assertIsNone(imu.window(0.005, 0.205))
        self.assertIsNotNone(imu.window(0.005, 0.015))

    def test_injected_gap_cannot_reuse_imu_removed_by_replay(self):
        imu = Imu.__new__(Imu)
        imu.t = np.arange(6) * 0.01
        imu.values = np.zeros((6, 6))
        imu.max_step = 0.03
        imu.removed = (0.02, 0.04)
        self.assertIsNone(imu.window(0.01, 0.03))
        self.assertIsNotNone(imu.window(0.04, 0.05))


if __name__ == "__main__":
    unittest.main()
