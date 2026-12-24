import sys
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
from gap_recovery_evidence import bias_sigma, evaluate_stereo, information
from gap_recovery_stereo import Stereo, body_motion


class RecoveryEvidenceTest(unittest.TestCase):
    def test_bias_information_drops_direction_explained_by_nuisance(self):
        bias = np.eye(6, 3)
        nuisance = np.c_[bias[:, 1], np.eye(6)[:, 4]]
        self.assertTrue(np.isinf(bias_sigma(bias, nuisance, np.ones(6))))
        self.assertAlmostEqual(bias_sigma(bias, nuisance[:, 1:], np.full(6, 0.2)), 0.2)

    def test_straight_motion_cannot_disentangle_gravity_and_bias(self):
        state = dict(px=0, py=0, pz=0, qx=0, qy=0, qz=0, qw=1,
                     vx=1, vy=0, vz=0, bax=0, bay=0, baz=0, bgx=0, bgy=0, bgz=0)
        dt = np.full(400, 0.01)
        samples = np.tile([0, 0, 0, 0, 0, 9.81], (len(dt), 1)).astype(float)
        stereo = [(i * 0.5, (i + 1) * 0.5, np.array([0.5, 0, 0]), 1) for i in range(8)]
        self.assertTrue(np.isinf(information(state, (dt, samples), 0, stereo)))
        t = np.cumsum(dt)
        samples[:, :3] = np.c_[np.sin(2*t), np.cos(3*t), np.sin(t)]
        self.assertTrue(np.isfinite(information(state, (dt, samples), 0, stereo)))

    def test_stereo_reports_motion_of_body_not_the_offset_camera(self):
        body_from_camera = np.eye(4)
        body_from_camera[:3, 3] = [1, 0, 0]
        end_body = np.eye(4)
        end_body[:3, :3] = Rotation.from_euler("z", 90, degrees=True).as_matrix()
        end_body[:3, 3] = [0, 2, 0]
        end_from_start_camera = np.linalg.solve(body_from_camera, np.linalg.solve(end_body, body_from_camera))
        p, r = body_motion(body_from_camera, end_from_start_camera)
        np.testing.assert_allclose(p, end_body[:3, 3], atol=1e-12)
        np.testing.assert_allclose(r, end_body[:3, :3], atol=1e-12)

    def test_bad_prediction_is_a_veto_without_enough_bias_information(self):
        state = dict(ok="1", px=0, py=0, pz=0, qx=0, qy=0, qz=0, qw=1,
                     vx=0, vy=0, vz=0, bax=0, bay=0, baz=0, bgx=0, bgy=0, bgz=0)

        class Stereo:
            def measure(self, start, end):
                return np.array([1., 0, 0]), np.eye(3), 30, 1

        class Imu:
            def window(self, start, end):
                return np.full(50, (end - start) / 50), np.tile([0, 0, 0, 0, 0, 9.81], (50, 1))

        inspect = evaluate_stereo(Stereo(), {0: {"normal": state, "live": state}}, Imu(), [])
        row = inspect(0, 0.5)
        self.assertEqual(row["status"], "prediction_disagrees")
        self.assertTrue(np.isinf(row["bias_sigma"]))

    def test_short_stereo_links_use_only_delivered_frames(self):
        stereo = Stereo.__new__(Stereo)
        stereo.delivered = np.array([0., 0.18, 0.36, 0.54])
        stereo.unavailable = [(0.34, 0.40)]
        camera_calls = []

        def measure_pair(a, b):
            camera_calls.append((a, b))
            return None

        stereo.measure_pair = measure_pair
        self.assertIsNone(stereo.measure(0., 0.54))
        self.assertIn((0., 0.18), camera_calls)
        self.assertNotIn(0.36, [t for pair in camera_calls for t in pair])


if __name__ == "__main__":
    unittest.main()
