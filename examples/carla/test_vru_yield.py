import unittest
from types import SimpleNamespace
from vru_yield import VruYield
from trajectory_predictor import Hypothesis, PredictionPoint


class YieldTest(unittest.TestCase):
    def test_pedestrian_and_dropout_hold(self):
        y=VruYield()
        tr=SimpleNamespace(id=2,label=0,x=6,y=1.,vy=1.)
        f=SimpleNamespace(hypotheses=())
        self.assertEqual(y.check(1,2,(),[tr],[f]),(True,(2,)))
        self.assertTrue(y.check(1.4,0,(),[],[])[0])
        self.assertFalse(y.check(1.8,0,(),[],[])[0])

    def test_parallel_bike_not_counted_as_crossing(self):
        y=VruYield()
        tr=SimpleNamespace(id=4,label=1,x=7,y=-2.5,vy=0.)
        self.assertFalse(y.check(1,2,(),[tr],[SimpleNamespace(hypotheses=())])[0])

    def test_predicted_crossing(self):
        y=VruYield()
        tr=SimpleNamespace(id=4,label=1,x=7,y=-2.5,vy=1.2)
        hyp=Hypothesis("motion",.5,(PredictionPoint(1,7,-1.2,.4),))
        self.assertTrue(y.check(1,2,(),[tr],[SimpleNamespace(hypotheses=(hyp,))])[0])

    def test_speed_drop_does_not_release_crossing_pedestrian(self):
        y=VruYield()
        tr=SimpleNamespace(id=7,label=0,x=8.5,y=.8,vy=-1.)
        f=SimpleNamespace(hypotheses=())
        self.assertTrue(y.check(0,2.4,(),[tr],[f])[0])
        tr.y=-1.7
        for t in (.5,1.,1.5):
            self.assertTrue(y.check(t,0,(),[tr],[f])[0])
        tr.y=-3.
        self.assertFalse(y.check(2.3,0,(),[tr],[f])[0])
