import math
import unittest

from trajectory_predictor import EgoPredictionHistory, TrajectorySample, predict_trajectory


class TrajectoryPredictionTest(unittest.TestCase):
    def test_turning_retains_straight_alternative(self):
        turn = .50
        radius = 6.
        history = [TrajectorySample(t := i * .05, radius * math.sin(turn * t),
                                    radius * (1. - math.cos(turn * t))) for i in range(20)]
        modes = {h.mode: h for h in predict_trajectory(history, horizon=2.)}
        self.assertIn("measured_dynamics", modes)
        self.assertIn("constant_velocity", modes)
        turn_end = modes["measured_dynamics"].points[-1]
        linear_end = modes["constant_velocity"].points[-1]
        self.assertGreater(turn_end.y - linear_end.y, 1.)
        self.assertLess(abs(turn_end.y - radius * (1 - math.cos(turn * 2.95))), .65)

    def test_detected_braking_hypothesis_stops_without_reversing(self):
        history = [TrajectorySample(t := i * .05, 4. * t - 1.5 * t**2, 0.) for i in range(20)]
        modes = {h.mode: h for h in predict_trajectory(history)}
        braking = modes["braking"].points
        self.assertGreater(braking[-1].x, history[-1].x)
        self.assertAlmostEqual(braking[-1].x, braking[-2].x)
        self.assertLess(braking[-1].x, modes["constant_velocity"].points[-1].x)
        self.assertTrue(all(a.x <= b.x for a, b in zip(braking[:-1], braking[1:])))

    def test_stationary_and_input_validation(self):
        modes = predict_trajectory([TrajectorySample(0., 3., -2.)], horizon=1., step=.3)
        self.assertEqual(modes[0].mode, "stationary")
        self.assertEqual(modes[0].points[-1].dt, 1.)
        self.assertEqual((modes[0].points[-1].x,modes[0].points[-1].y), (3., -2.))
        self.assertGreater(modes[0].points[-1].sigma,modes[0].points[0].sigma)
        self.assertEqual(predict_trajectory([]), ())
        with self.assertRaises(ValueError):
            predict_trajectory([TrajectorySample(0., 0., 0.), TrajectorySample(0., 1., 1.)])

    def test_ego_history_subtracts_translation_and_yaw(self):
        history = EgoPredictionHistory()
        history.update(0., [(7, 5., 0.)])
        history.update(.1, [(7, 4., 0.)], (1., 0., 0.))
        out = history.update(.2, [(7, 0., -4.)], (0., 0., math.pi / 2))
        self.assertEqual(out[7][0].mode, "stationary")
        self.assertEqual(out[7][0].points[-1].y, -4.)
        with self.assertRaises(ValueError):
            history.update(.25, [(7, 1., 1.), (7, 2., 2.)])

    def test_gap_resets_old_motion(self):
        modes = predict_trajectory([TrajectorySample(0.,0.,0.), TrajectorySample(1.,10.,0.)])
        self.assertEqual(modes[0].mode, "stationary")
        self.assertEqual(modes[0].points[-1].x,10.)


if __name__ == "__main__":
    unittest.main()
