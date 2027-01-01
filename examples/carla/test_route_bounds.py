import unittest
from route_bounds import constrained_bounds

class Bounds(unittest.TestCase):
    def test_clipped_curve(self):
        for sign in [-1,1]:
            lo,hi=sorted((sign*-2.,sign*2.5))
            a,b=constrained_bounds(lo,hi,sign*1.997)
            self.assertGreaterEqual(b-a,2.549)
            self.assertTrue(lo<=a<b<=hi)
    def test_narrow_and_disjoint(self):
        self.assertEqual(constrained_bounds(-1,1,0),(-1,1))
        a,b=constrained_bounds(4,8,0)
        self.assertGreater(a,b)
    def test_aligned(self):
        self.assertEqual(constrained_bounds(-4,4,0),(-1.75,1.75))
