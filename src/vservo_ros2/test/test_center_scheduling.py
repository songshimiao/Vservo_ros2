"""Surface-centre depth and control scheduling: no ROS, camera or SDK needed."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest
import numpy as np
from vservo_ros2.rgbd_geometry import box_center_pixel, measured_box_center, mean_depth_7x7
from vservo_ros2.scheduling import next_control_deadline


class CentreSchedulingTests(unittest.TestCase):
    def test_centre_uses_neighbourhood_depth_when_centre_is_missing(self):
        depth = np.full((100, 120), .6, np.float32)
        pixel, z = measured_box_center(depth, [20, 10, 100, 90])
        self.assertEqual(pixel, [60, 50])
        self.assertAlmostEqual(z, .6)
        depth[50, 60] = 0
        self.assertAlmostEqual(measured_box_center(depth, [20, 10, 100, 90])[1], .6)
        depth[47:54, 57:64] = 0
        with self.assertRaises(ValueError): measured_box_center(depth, [20, 10, 100, 90])

    def test_mean_uses_all_7x7_pixels_and_not_the_old_5x5_gate(self):
        depth = np.full((100, 120), 1.2, np.float32)
        depth[47:54, 57:64] = .7
        depth[48:53, 58:63] = .5
        original = depth.copy()
        _, z = measured_box_center(depth, [20, 10, 100, 90])
        self.assertAlmostEqual(z, (24*.7+25*.5)/49)
        np.testing.assert_array_equal(depth, original)

    def test_invalid_values_excluded_from_denominator(self):
        depth = np.zeros((7, 7), np.float32)
        depth[0, :5] = [float('nan'), float('inf'), -.2, .1, 2.]
        depth[1, :3] = [.4, .6, .8]
        self.assertAlmostEqual(mean_depth_7x7(depth, 3, 3), .6)
        depth[1, :3] = 0
        self.assertIsNone(mean_depth_7x7(depth, 3, 3))
        depth[6, 6] = .7
        self.assertAlmostEqual(mean_depth_7x7(depth, 3, 3), .7)

    def test_window_clipped_to_image_boundaries(self):
        depth = np.full((9, 9), 1.2, np.float32)
        depth[:4, :4] = np.arange(16, dtype=np.float32).reshape(4, 4)*.01+.3
        expected = float(np.mean(depth[:4, :4], dtype=np.float64))
        self.assertAlmostEqual(mean_depth_7x7(depth, 0, 0), expected)
        self.assertIsNone(mean_depth_7x7(depth, -1, 0))
        self.assertIsNone(mean_depth_7x7(depth, 9, 8))

    def test_fractional_centres_boundaries_and_invalid_boxes(self):
        self.assertEqual(box_center_pixel([100.2, 50.3, 119.8, 89.8], 120, 100), [110, 70])
        for b in [[-1, 0, 20, 20], [1, 1, 121, 20], [0, 0, 0, 20], [0, 0, float('nan'), 20]]:
            with self.assertRaises(ValueError): box_center_pixel(b, 120, 100)
        with self.assertRaises(ValueError): measured_box_center(np.ones((100, 120), np.uint16), [20, 10, 100, 90])

    def test_production_loop_only_waits_for_unused_time(self):
        # Execute the actual control_loop method with a virtual SDK work clock.
        source = Path(__file__).resolve().parents[1]/'vservo_ros2/robot_node.py'
        cls = next(n for n in ast.parse(source.read_text()).body if isinstance(n, ast.ClassDef) and n.name == 'RobotNode')
        method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'control_loop')
        for work, expected in [(.005, [0., .01, .02]), (.018, [0., .018, .036]), (.04, [0., .04, .08])]:
            clock = [0.]; starts = []
            stop = SimpleNamespace(is_set=lambda: len(starts) >= 3,
                                   wait=lambda delay: clock.__setitem__(0, clock[0]+delay))
            def tick():
                starts.append(clock[0]); clock[0] += work
            node = SimpleNamespace(tick=tick, control_stop=stop, disarm=lambda: None)
            env = dict(time=SimpleNamespace(monotonic=lambda: clock[0]), CONTROL_PERIOD_S=.01,
                       next_control_deadline=next_control_deadline)
            exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), env)
            env['control_loop'](node)
            np.testing.assert_allclose(starts, expected, atol=1e-12)


if __name__ == '__main__': unittest.main()
