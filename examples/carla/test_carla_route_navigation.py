import math
import unittest
from carla_route_navigation import RouteNavigator


class NavigationTest(unittest.TestCase):
    def setUp(self):
        points=[dict(x=i*2.,y=0.,junction=i>=6) for i in range(30)]
        self.route=RouteNavigator(points,dict(origin=[40.,-70.],
            x100=[40.,-69.999],y100=[39.999,-70.]))

    def test_eastbound_gnss_and_compass(self):
        path,junction=self.route.project(40.,-69.99994,math.pi/2)
        self.assertEqual(self.route.index,3)
        self.assertTrue(junction)
        self.assertGreater(len(path),1)
        self.assertTrue((abs(path[:,1])<1e-8).all())

    def test_off_route_is_no_intent(self):
        self.assertEqual(self.route.project(40.1,-70.,math.pi/2),(None,False))
