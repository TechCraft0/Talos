import unittest
from types import SimpleNamespace
import numpy as np
from lattice_control import LatticePlanner, LqrPid, _intersects_swept_box

def corridor(width=2):
    return [SimpleNamespace(x=x,left=-width,right=width) for x in range(3,16)]

class StackTest(unittest.TestCase):
    def test_straight_route_and_positive_throttle(self):
        plan=LatticePlanner().plan(corridor(),[],[],0)
        self.assertGreater(len(plan.path),10)
        self.assertTrue(all(y==0 for _,y in plan.path))
        self.assertGreater(LqrPid().step(plan,0,.05)[1],0)

    def test_blocked_route_full_brake(self):
        pts=[(2,y) for y in np.arange(-2,2.1,.25)]
        plan=LatticePlanner().plan(corridor(),pts,[],2)
        self.assertEqual(plan.speed,0)
        self.assertEqual(LqrPid().step(plan,2,.05),(0.,0.,1.))

    def test_wide_corridor_lattice_moves_around_partial_block(self):
        pts=[(x,y) for x in (7,7.5,8) for y in (-.5,0,.5)]
        plan=LatticePlanner().plan(corridor(4),pts,[],1)
        self.assertGreater(plan.path[-1][0],10)
        self.assertGreater(max(abs(y) for x,y in plan.path if 6<=x<=9),1.5)

    def test_predicted_crossing_precaution(self):
        track=SimpleNamespace(radius=.45,predicted=[(0,3,2),(.5,3,0),(1,3,0),(2,3,0)])
        clear=LatticePlanner().plan(corridor(),[],[],2)
        caution=LatticePlanner().plan(corridor(),[],[track],2)
        self.assertLess(caution.speed,clear.speed)

    def test_static_and_forecast_rejection_witnesses(self):
        planner = LatticePlanner()
        obstacle = [(2.,0.)]
        target = SimpleNamespace(radius=.45,predicted=[(0,2,0),(1,2,0),(2,2,0)])
        self.assertEqual(planner.plan(corridor(),obstacle,[],1).status,"lattice_blocked")
        first = planner.last_diagnostics["layers"][0]
        self.assertGreater(first["static_occupancy"],0)
        self.assertEqual(first["forecast"],0)
        self.assertEqual(first["static_witness"]["x"],2.)
        self.assertEqual(planner.plan(corridor(),[],[target],1).status,"lattice_blocked")
        first = planner.last_diagnostics["layers"][0]
        self.assertGreater(first["forecast"],0)
        self.assertEqual(first["static_occupancy"],0)
        self.assertEqual(first["forecast_witness"]["x"],2.)
        self.assertEqual(planner.last_diagnostics["terminal_x"],0.)
        self.assertEqual(planner.last_diagnostics["first_unreachable_x"],1.)

    def test_swept_footprint_does_not_inflate_diagonal_to_a_square(self):
        # Each axis separately overlaps an inflated box. The exact corner
        # distance, however, is greater than the object radius.
        self.assertFalse(_intersects_swept_box(4.0,2.5,2.5,1.75,1.75,1.15,.9))
        # Endpoint-only checks would miss this crossing through the sweep.
        self.assertTrue(_intersects_swept_box(3.,0.,-3.,0.,1.75,1.15,.5))

    def test_early_exit_resets_diagnostics(self):
        planner = LatticePlanner()
        plan = planner.plan(corridor(.5),[],[],1)
        self.assertEqual(plan.status,"lattice_blocked")
        self.assertEqual(planner.last_diagnostics["layers"][0]["boundary"],3)
        plan = planner.plan([],[],[],1)
        self.assertEqual(plan.status,"no_drivable_corridor")
        self.assertEqual(planner.last_diagnostics["layers"],[])

    def test_route_is_preference_not_permission_to_leave_corridor(self):
        planner = LatticePlanner()
        route = np.array([(1.,0.),(8.,5.),(15.,5.)])
        sections = corridor(2)
        plan = planner.plan(sections,[],[],1.,route=route)
        self.assertTrue(plan.path)
        self.assertTrue(all(-.9 <= y <= .9 for x,y in plan.path if x >= 3.))

if __name__=='__main__':
    unittest.main()
