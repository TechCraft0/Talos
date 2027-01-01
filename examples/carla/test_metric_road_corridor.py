import unittest
from types import SimpleNamespace
import numpy as np

from metric_road_corridor import MetricRoadCorridor


class Orthographic:
    width=40
    height=40

    def project(self, points):
        px=(points[:,1]+5)*4-.5
        py=points[:,0]*4-.5
        return np.column_stack((px,py)),np.ones(len(points),bool)


class RoadCorridorTests(unittest.TestCase):
    def setUp(self):
        self.metric = MetricRoadCorridor(x_limits=(2,9),y_limits=(-3,3))
        self.fusion = Orthographic()
        self.sem = np.ones((40,40),np.uint8)
        self.sem[:,13:27]=0
        self.occ = np.zeros((40,48),bool)
        self.origin=(0.,-6.)
        self.shadow = (slice(18,20),slice(19,21))
        self.hit = [[4.625,-.125],[4.625,.125],[4.875,-.125],[4.875,.125]]
        self.center = (slice(10,12),slice(11,13))

    def build(self, points=None, lane=None, **kwargs):
        return self.metric.build(self.fusion,self.sem,lane,points,self.occ,self.origin,.25,**kwargs)

    def test_current_ground_repairs_bounded_shadow(self):
        self.sem[self.shadow]=255
        unknown=self.build()
        fixed=self.build(self.hit)
        self.assertTrue(unknown.unknown[self.center].all())
        self.assertTrue(fixed.repaired[self.center].all())
        self.assertEqual(fixed.repaired.sum(),4)
        self.assertGreater(len(fixed.sections),len(unknown.sections)-1)

    def test_semantic_sidewalk_and_lane_bounds_are_hard_exclusions(self):
        self.sem[self.shadow]=1
        fixed=self.build(self.hit)
        self.assertTrue(fixed.excluded[self.center].all())
        self.assertFalse(fixed.repaired.any())
        lane=np.ones_like(self.sem)
        lane[:,20:]=0
        clipped=self.build(self.hit,lane)
        self.assertTrue(clipped.excluded[:,12:].all())

    def test_occupied_cell_is_never_filled_even_with_ground_return(self):
        self.sem[self.shadow]=255
        self.occ[23,18]=1
        result=self.build(self.hit)
        self.assertTrue(result.obstacle[10,11])
        self.assertFalse(result.free[10,11])
        self.assertFalse(result.repaired[10,11])
        self.assertFalse(result.unknown[10,11])

    def test_curb_sample_overrides_positive_road_segmentation(self):
        result=self.build(curb_xy=[[4.625,-.125]])
        self.assertTrue(result.obstacle[10,11])
        self.assertFalse(result.free[10,11])

    def test_full_occlusion_does_not_bridge_corridor_or_reset_after_gap(self):
        self.sem[18:22,13:27]=255
        dense_ground=np.array([[x,y] for x in np.arange(4.4,5.6,.1)
                               for y in np.arange(-1.8,1.8,.1)])
        result=self.build(dense_ground)
        self.assertFalse(result.repaired.any())
        self.assertLess(result.sections[-1].x,4.5)

    def test_interior_fine_occupancy_cell_is_not_missed(self):
        occ=np.zeros((240,180),bool)
        # This tile intersects one coarse cell but is neither its center nor corner.
        occ[118,92]=1
        result=self.metric.build(self.fusion,self.sem,None,None,occ,self.origin,.05)
        self.assertTrue(result.obstacle[10,11])
        self.assertFalse(result.free[10,11])


if __name__ == "__main__":
    unittest.main()
