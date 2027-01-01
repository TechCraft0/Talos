import unittest
from types import SimpleNamespace
import numpy as np
from deploy_motion import DeployMotion

class VehicleHold(unittest.TestCase):
    def test_dropout_and_departure(self):
        m=DeployMotion()
        obj=SimpleNamespace(label=2,x=9.,y=1.4,vx=.1)
        self.assertTrue(m.vehicle_hold(1.,[obj],None))
        self.assertTrue(m.vehicle_hold(1.45,[],None))
        obj.vx=2.
        self.assertFalse(m.vehicle_hold(1.6,[obj],None))

    def test_lane_relative(self):
        m=DeployMotion()
        obj=SimpleNamespace(label=2,x=8.,y=3.,vx=.1)
        self.assertFalse(m.vehicle_hold(1.,[obj],None))
        self.assertTrue(m.vehicle_hold(2.,[obj],np.array([[0.,0.],[8.,2.]])))
