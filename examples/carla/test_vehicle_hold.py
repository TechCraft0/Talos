import unittest
from types import SimpleNamespace
import numpy as np
from deploy_motion import DeployMotion

class VehicleHold(unittest.TestCase):
    def test_dropout_and_departure(self):
        m=DeployMotion()
        obj=SimpleNamespace(label=2,x=9.,y=1.4,vx=.1)
        self.assertTrue(m.vehicle_hold(1.,[obj],None,[(9.,.8)]))
        self.assertTrue(m.vehicle_hold(1.45,[],None,[(9.,.8)]))
        obj.vx=2.
        self.assertFalse(m.vehicle_hold(1.6,[obj],None,[(9.,.8)]))

    def test_lane_relative(self):
        m=DeployMotion()
        obj=SimpleNamespace(label=2,x=8.,y=3.,vx=.1)
        self.assertFalse(m.vehicle_hold(1.,[obj],None,[(9.,.8)]))
        self.assertTrue(m.vehicle_hold(2.,[obj],np.array([[0.,0.],[8.,2.]]),[(8.,1.3)]))

    def test_roadside_detection_without_swept_occupancy(self):
        m=DeployMotion()
        obj=SimpleNamespace(label=5,x=6.9,y=2.95,vx=.1)
        route=np.array([[0.,0.],[7.,1.5]])
        self.assertFalse(m.vehicle_hold(1.,[obj],route,[(6.9,2.7),(18.,0.)]))
