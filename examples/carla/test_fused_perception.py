"""Deterministic tests for RGB/LiDAR fusion geometry and measurement boundaries."""
import unittest
import cv2
import numpy as np

from fused_perception import Fusion, mount_matrix


class StubDetector:
    def __init__(self):
        self.boxes = []
        self.center = np.array([160., 160.])

    def detect(self, _):
        return self.boxes

    def lanes(self, _):
        return self.center, np.array([120., 75.]), np.array([200., 245.])


class FusionTest(unittest.TestCase):
    def setUp(self):
        self.detector = StubDetector()
        self.fusion = Fusion(self.detector, 320, 180)
        self.image = np.empty((180, 320, 3), np.uint8)
        self.image[:85] = (250, 130, 50)
        self.image[85:] = (65, 68, 71)
        cv2.line(self.image, (110, 108), (40, 178), (240, 240, 240), 3)
        cv2.line(self.image, (210, 108), (280, 178), (240, 240, 240), 3)
        gx, gy = np.meshgrid(np.linspace(4, 16, 12), np.linspace(-5, 5, 9))
        self.ground = np.column_stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)]).astype(np.float32)

    def lidar(self, ego):
        return np.column_stack([ego - self.fusion.lidar_xyz, np.ones(len(ego))])

    def test_camera_calibration_pitch(self):
        yaw = mount_matrix(0, 0, 90)
        np.testing.assert_allclose(yaw @ [1, 0, 0], [0, 1, 0], atol=1e-6)
        optical_axis = self.fusion.camera_xyz + 10 * self.fusion.camera_mount[:, 0]
        uv, visible = self.fusion.project(np.asarray([optical_axis, [-1, 0, 0]]))
        self.assertTrue(visible[0])
        self.assertFalse(visible[1])
        np.testing.assert_allclose(uv[0], [160, 90], atol=1e-5)

    def test_front_object_and_unclassified_surroundings(self):
        points = np.array([[10.0, -.1, .7], [10.2, .2, .9], [10.1, 0., 1.1],
                           [18.0, 0., 1.1], [18.3, .2, 1.3], [-4., 2., .8],
                           [-4.2, 2.1, .75], [-4.1, 2.12, 1.2]], dtype=np.float32)
        uv, _ = self.fusion.project(points[:3])
        uv_min, uv_max = np.min(uv, 0) - 12., np.max(uv, 0) + 12.
        self.detector.boxes = [(tuple(np.r_[uv_min, uv_max - uv_min]), 2, .9),
                               ((5, 12, 18, 22), 0, .7)]
        result = self.fusion.process(self.image, self.lidar(np.vstack([self.ground, points])))
        matched, unmatched = result.objects
        self.assertEqual(matched.source, "rgb_lidar")
        self.assertAlmostEqual(matched.x, 10.1, places=4)
        self.assertAlmostEqual(matched.y, 0., places=4)
        self.assertEqual(unmatched.source, "rgb")
        self.assertIsNone(unmatched.range_m)

        def occupied(x, y):
            ox, oy = result.origin_xy
            size = result.grid_resolution
            return result.occupancy[int((y-oy)/size), int((x-ox)/size)]

        self.assertTrue(occupied(-4., 2.))
        self.assertTrue(result.lidar_valid)
        self.assertEqual(len(result.lidar_objects), 1)
        self.assertEqual(result.lidar_objects[0].label, -1)
        self.assertAlmostEqual(result.lidar_objects[0].x, -4.1, places=4)
        self.assertTrue(occupied(10.2, .2))
        self.assertFalse(occupied(5.0, 0.))
        # Distinct pixel roles and no obstacle-marked pixels in the corridor.
        self.assertGreater(np.count_nonzero(result.ground_mask), 1000)
        self.assertGreater(np.count_nonzero(result.lane_mask), 100)
        self.assertGreater(np.count_nonzero(result.drivable_mask), 1000)
        self.assertFalse(np.any(result.drivable_mask & ~result.ground_mask))
        u, v = np.rint(uv[1]).astype(int)
        self.assertEqual(result.drivable_mask[v, u], 0)

    def test_missing_lidar_and_lane_fail_closed_for_metric_targets(self):
        self.detector.boxes = [((130, 100, 40, 60), 1, .85)]
        self.detector.center = None
        result = self.fusion.process(self.image, None)
        self.assertIsNone(result.objects[0].x)
        self.assertFalse(result.drivable_mask.any())
        self.assertFalse(result.occupancy.any())
        self.assertFalse(result.lidar_valid)
        result = self.fusion.process(self.image, None, run_detection=False)
        self.assertFalse(result.objects)
        with self.assertRaises(ValueError):
            self.fusion.process(self.image, np.empty((1, 3)))


if __name__ == "__main__":
    unittest.main()
