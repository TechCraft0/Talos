import unittest
import numpy as np
from road_mask_refinement import RoadMaskRefiner


class RoadMaskTest(unittest.TestCase):
    def setUp(self):
        self.road=np.zeros((85,110),np.uint8)
        self.road[15:70,22:86]=255
        self.road[39:49,47:57]=0
        self.corridor=np.zeros_like(self.road)
        self.corridor[11:76,24:85]=255
        self.ground=np.zeros_like(self.road)
        self.ground[44,52]=255
        self.obstacle=np.zeros_like(self.road)

    def test_supported_hole_and_road_edge(self):
        road,add=RoadMaskRefiner().apply(self.road,self.corridor,self.ground,self.obstacle)
        self.assertGreater(np.count_nonzero(add),25)
        self.assertTrue(road[44,52])
        self.assertFalse(road[44,90])

    def test_no_ground_evidence_means_no_fill(self):
        road,add=RoadMaskRefiner().apply(self.road,self.corridor,np.zeros_like(self.ground),self.obstacle)
        self.assertFalse(add.any())
        self.assertFalse(road[44,52])

    def test_occupied_hole_stays_out(self):
        self.obstacle[42:47,50:55]=255
        road,add=RoadMaskRefiner().apply(self.road,self.corridor,self.ground,self.obstacle)
        self.assertFalse(np.any(add[self.obstacle>0]))
        self.assertFalse(road[44,52])

    def test_absent_model_mask_produces_no_road(self):
        road,add=RoadMaskRefiner().apply(np.zeros_like(self.road),self.corridor,self.ground,self.obstacle)
        self.assertFalse(road.any())
        self.assertFalse(add.any())
