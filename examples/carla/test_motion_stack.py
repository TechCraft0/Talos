"""Synthetic acceptance tests for the metric motion stack."""
import unittest

import numpy as np

from motion_stack import Corridor, MotionStack, Observation


def road(left=-1.8, right=1.8):
    return [Corridor(float(x), left, right) for x in range(2, 22, 2)]


class MotionStackTest(unittest.TestCase):
    def test_free_road_accelerates_without_steering(self):
        decision = MotionStack().step(0., 0., [], road())
        self.assertGreater(decision.throttle, 0.)
        self.assertEqual(decision.brake, 0.)
        self.assertEqual(decision.steer, 0.)
        self.assertEqual(decision.target_speed, 4.)
        self.assertGreater(len(decision.path), 10)

    def test_blind_or_too_narrow_brakes(self):
        for corridor in ([], road(-1., 1.), [Corridor(8., -2., 2.), Corridor(10., -2., 2.)]):
            decision = MotionStack().step(0., 2.5, [], corridor)
            self.assertEqual(decision.brake, 1.)
            self.assertEqual(decision.target_speed, 0.)
            self.assertEqual(decision.path, ())

    def test_grid_only_obstacle_stops(self):
        grid = np.zeros((100, 40), bool)
        grid[12, 20] = True
        decision = MotionStack().step(0., 3., [], road(), grid, grid_origin=(0., -5.))
        self.assertEqual(decision.status, "obstacle_stop")
        self.assertEqual(decision.brake, 1.)

    def test_mixed_classes_track_with_ego_motion_and_predict(self):
        motion = MotionStack()
        tracks = motion.step(0., 1., [Observation(9., 0., "vehicle"),
                                      Observation(5., 2., "pedestrian"),
                                      Observation(8., -2., "bicycle")], road()).tracks
        ids = {track.label: track.id for track in tracks}
        tracks = motion.step(.10, 1., [Observation(8-.1+1., 0., "vehicle"),
                                        Observation(4.9, 1.75, "pedestrian"),
                                        Observation(7.9, -1.75, "bicycle")], road(),
                             ego_delta=(.1, 0., 0.)).tracks
        self.assertEqual({track.label: track.id for track in tracks}, ids)
        walker = next(track for track in tracks if track.label == "pedestrian")
        self.assertLess(walker.vy, -.5)
        self.assertLess(walker.predicted[-1][2], walker.y)
        vehicle = next(track for track in tracks if track.label == "vehicle")
        self.assertAlmostEqual(vehicle.vx, 0., places=5)

    def test_predict_crossing_slows_before_actor_enters_path(self):
        motion = MotionStack()
        motion.step(0., 4., [Observation(5.0, 2.4, 0, radius=.28)], road())
        decision = motion.step(.10, 4., [Observation(5.0, 2.15, 0, radius=.28)], road())
        self.assertLess(decision.target_speed, 3.)
        self.assertGreater(decision.brake, 0.)

    def test_curve_stays_inside_observed_drivable_corridor(self):
        corridor = [Corridor(float(x), .15*x - 2., .15*x + 2.) for x in range(2, 22, 2)]
        decision = MotionStack().step(0., 2.0, [], corridor)
        self.assertGreater(decision.steer, 0.)
        self.assertGreater(len(decision.path), 10)
        for x, y in decision.path:
            if x >= 2.:
                self.assertLessEqual(abs(y - .15*x), .86)

    def test_metric_occupancy_with_wide_corridor_selects_an_offset(self):
        points = np.array([[7., .05], [7., .15], [7., -.05]])
        decision = MotionStack().step(0., 2., [], road(-4., 4.), points)
        x, y = zip(*decision.path)
        self.assertGreater(abs(np.interp(7., x, y)), 1.25)
        self.assertGreater(decision.target_speed, 3.2)

    def test_stale_tracks_expire(self):
        motion = MotionStack()
        self.assertTrue(motion.step(0., 1., [Observation(7., 0., 2)], road()).tracks)
        self.assertFalse(motion.step(.61, 1., [], road()).tracks)


if __name__ == "__main__":
    unittest.main()
