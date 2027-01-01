import unittest
import numpy as np
from carla_dynamic_clearance import clearance


class ClearanceTest(unittest.TestCase):
    def test_footprint_clearance_not_center_distance(self):
        square=np.array([[0.,0.],[2.,0.],[2.,2.],[0.,2.]],np.float32)
        self.assertAlmostEqual(clearance(square,square+np.float32([3,0])),1.)

    def test_overlapping_vehicle_footprints(self):
        a=np.array([[0.,0.],[2.,0.],[2.,2.],[0.,2.]],np.float32)
        self.assertEqual(clearance(a,a+np.float32([1,1])),0.)
