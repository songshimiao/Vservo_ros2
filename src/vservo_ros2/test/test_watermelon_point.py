"""Pure geometry/identity policy tests; no ROS, model, SDK or motion."""
import unittest
import numpy as np
from vservo_ros2.point_target import PointApproach, PointIdentity, xyz


class PointPolicyTests(unittest.TestCase):
    def test_positive_z_standoff_and_rotation(self):
        current = np.eye(4)
        current[:3, 3] = [.1, -.2, .3]
        point = np.array([.25, .10, .65])
        goal = PointApproach(.3).desired(point, current)
        self.assertAlmostEqual(np.linalg.norm(point-goal[:3, 3]), .3)
        np.testing.assert_allclose(point-goal[:3, 3], .3*goal[:3, 2])
        np.testing.assert_allclose(goal[:3, :3].T@goal[:3, :3], np.eye(3), atol=1e-12)
        self.assertAlmostEqual(np.linalg.det(goal[:3, :3]), 1.)
        np.testing.assert_allclose(goal[:3, 2], (point-current[:3, 3])/np.linalg.norm(point-current[:3, 3]))

    def test_camera_handoff_and_home_do_not_change_ray_or_roll(self):
        policy = PointApproach()
        goal = policy.desired([0, 0, .5], np.eye(4))
        policy.accept(goal)
        home = np.eye(4)
        home[:3, :3] = np.diag([1., -1., -1.])
        home[:3, 3] = [.3, .1, .4]
        after = policy.desired([.01, -.01, .5], home)
        np.testing.assert_allclose(goal[:3, :3], after[:3, :3])
        np.testing.assert_allclose(after[:3, 3], [.01, -.01, .2])

    def test_hover_deadband_does_not_average_or_accumulate_small_steps(self):
        policy = PointApproach()
        first = policy.desired([0, 0, .5], np.eye(4))
        policy.accept(first)
        for offset in [.001, .002, .0029]:
            new = policy.desired([offset, 0, .5], np.eye(4))
            np.testing.assert_allclose(new, first)
            policy.accept(new)
        moved = policy.desired([.004, 0, .5], np.eye(4))
        self.assertAlmostEqual(moved[0, 3], .004)

    def test_rejected_workspace_goal_does_not_latch(self):
        policy = PointApproach()
        policy.desired([.6, 0, .5], np.eye(4))
        self.assertIsNone(policy.rotation)
        goal = policy.desired([0, 0, .5], np.eye(4))
        np.testing.assert_allclose(goal[:3, :3], np.eye(3))

    def test_singular_roll_uses_current_y(self):
        goal = PointApproach().desired([.5, 0, 0], np.eye(4))
        np.testing.assert_allclose(goal[:3, :3].T@goal[:3, :3], np.eye(3))
        self.assertAlmostEqual(np.linalg.det(goal[:3, :3]), 1.)

    def test_invalid_points_distance_and_near_target(self):
        for p in [[float('nan'), 0, .5], [1, 2], [1, 2, float('inf')]]:
            with self.assertRaises(ValueError):
                xyz(p)
        with self.assertRaises(ValueError):
            PointApproach().desired([0, 0, .01], np.eye(4))
        for distance in [0, -.2, float('nan'), .8]:
            with self.assertRaises(ValueError):
                PointApproach(distance)

    def test_identity_rejects_other_fruit_after_occlusion(self):
        identity = PointIdentity()
        identity.accept([0, 0, .5], 1.)
        identity.check([.01, 0, .5])
        with self.assertRaises(ValueError):
            identity.check([.2, 0, .5])
        # Passage of time does not silently release to another fruit.
        with self.assertRaises(ValueError):
            identity.accept([.2, 0, .5], 100.)
        np.testing.assert_allclose(identity.anchor, [0, 0, .5])

    def test_delayed_sample_cannot_move_anchor(self):
        identity = PointIdentity()
        identity.accept([0, 0, .5], 2.)
        identity.accept([.01, 0, .5], 1.)
        np.testing.assert_allclose(identity.anchor, [0, 0, .5])


class RawDepthTests(unittest.TestCase):
    def test_vendor_scale_is_mm_not_metres(self):
        from vservo_ros2.rgbd_geometry import aligned_depth_m
        raw = np.full((10, 12), 5000, np.uint16)
        metric = aligned_depth_m(raw, .1, (10, 12, 3))
        np.testing.assert_allclose(metric, .5)
        self.assertEqual(metric.dtype, np.float32)
        self.assertEqual(raw[0, 0], 5000)

    def test_wrong_dimensions_dtype_or_scale_rejected(self):
        from vservo_ros2.rgbd_geometry import aligned_depth_m
        for raw, scale in [(np.ones((10, 11), np.uint16), 1),
                           (np.ones((10, 12), np.float32), 1),
                           (np.ones((10, 12), np.uint16), float('nan')),
                           (np.ones((10, 12), np.uint16), 0)]:
            with self.assertRaises(ValueError):
                aligned_depth_m(raw, scale, (10, 12, 3))

    def test_no_hole_filling_or_replacing_centre_pixel(self):
        from vservo_ros2.rgbd_geometry import depth_sample
        depth = np.full((20, 20), .5, np.float32)
        self.assertEqual(depth_sample(depth, 10, 10), .5)
        for z in [0, float('nan'), float('inf'), .1, 2.]:
            depth[10, 10] = z
            self.assertIsNone(depth_sample(depth, 10, 10))

    def test_neighbour_spread_and_mask_support(self):
        from vservo_ros2.rgbd_geometry import depth_sample
        depth = np.full((20, 20), .5, np.float32)
        depth[9, 9] = .52
        self.assertIsNone(depth_sample(depth, 10, 10))
        depth[9, 9] = .5
        mask = np.zeros((20, 20), bool)
        mask[10, 10] = True
        self.assertIsNone(depth_sample(depth, 10, 10, mask))
        mask[9:12, 9:12] = True
        self.assertEqual(depth_sample(depth, 10, 10, mask), .5)


if __name__ == '__main__':
    unittest.main()
