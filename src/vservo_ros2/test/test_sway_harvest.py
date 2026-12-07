"""Pure geometry and one-shot readiness; no ROS, SDK or physical movement."""
import unittest
import numpy as np
from vservo_ros2.sway_filter import SwayFilter
from vservo_ros2.harvest import blind_endpoint, BlindTrajectory, HoverReadiness, TCP_Z_M


class SwayHarvestTests(unittest.TestCase):
    def test_sway_can_track_without_being_cut_ready(self):
        f = SwayFilter()
        raw, smooth = [], []
        for i in range(41):
            p = np.array([.009*np.sin(i*np.pi/2), 0, .5])
            q = f.push(i*.05, p)
            raw.append(p[0])
            if q is not None: smooth.append(q[0])
        self.assertTrue(f.status(2.)['tracking_ready'])
        self.assertFalse(f.status(2.)['visual_still'])
        self.assertLess(np.std(smooth), np.std(raw)*.6)

    def test_stillness_uses_raw_points_not_flattened_filter(self):
        f = SwayFilter(tau=20.)
        for i in range(21): f.push(i*.05, [.009*(-1)**i, 0, .5])
        self.assertFalse(f.status(1.)['visual_still'])
        self.assertGreater(f.status(1.)['span_mm'], 5.)

    def test_stable_then_loss_invalidates_both_tracking_and_readiness(self):
        f = SwayFilter()
        for i in range(21): f.push(i*.05, [.0002*(-1)**i, 0, .5])
        self.assertTrue(f.status(1.)['visual_still'])
        self.assertFalse(f.status(1.31)['tracking_ready'])
        f.invalidate(1.)
        self.assertFalse(f.status(1.01)['visual_still'])
        self.assertIsNone(f.push(1.1, [0, 0, .5]))

    def test_duplicate_and_large_jump_do_not_produce_new_filtered_point(self):
        f = SwayFilter()
        for i in range(3): f.push(i*.1, [0, 0, .5])
        with self.assertRaises(ValueError): f.push(.2, [0, 0, .5])
        with self.assertRaises(ValueError): f.push(.3, [.2, 0, .5])
        self.assertFalse(f.status(.3)['tracking_ready'])

    def test_tcp_geometry_closes_at_cut_after_100mm_blind_approach(self):
        hover = np.eye(4)
        point = np.array([.1, .2, .7])
        hover[:3, 3] = point-.30*hover[:3, 2]
        end = blind_endpoint(hover)
        np.testing.assert_allclose(end[:3, 3]-hover[:3, 3], [.0, .0, .10])
        np.testing.assert_allclose(end[:3, 3]+TCP_Z_M*end[:3, 2], point)

    def test_blind_reference_cannot_run_ahead_or_exceed_100mm(self):
        start, end = np.eye(4), np.eye(4)
        end[2, 3] = .1
        joints = np.linspace(np.zeros(6), np.full(6, .1), 51)
        path = BlindTrajectory(joints, start, end)
        for _ in range(100): path.advance(.01, start, .1)
        self.assertLessEqual(path.progress, .005+1e-10)
        actual = start.copy()
        for _ in range(101):
            actual[2, 3] = path.progress
            goal = path.advance(.01, actual, .1)
        self.assertAlmostEqual(path.progress, .1)
        np.testing.assert_allclose(goal, joints[-1])
        with self.assertRaises(ValueError): path.advance(.01, actual, .2)

    def test_cut_readiness_requires_fresh_distinct_hover_frames_and_source_dwell(self):
        gate = HoverReadiness()
        for _ in range(30): self.assertFalse(gate.update('eth', 1., True, True))
        self.assertFalse(gate.update('eth', 1.1, True, True))
        self.assertTrue(gate.update('eth', 1.31, True, True))
        self.assertFalse(gate.update('eih', 1.4, True, True))
        self.assertFalse(gate.update('eih', 1.8, False, True))
        self.assertFalse(gate.update('eih', 1.9, True, False))


if __name__ == '__main__': unittest.main()
