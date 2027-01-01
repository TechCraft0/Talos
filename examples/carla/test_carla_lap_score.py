import json
import math
from pathlib import Path
import tempfile
import unittest
from carla_lap_score import LapScore


class LapScoreTest(unittest.TestCase):
    def setUp(self):
        store=tempfile.TemporaryDirectory()
        self.addCleanup(store.cleanup)
        self.points=[dict(x=12*math.cos(i*math.pi/4),y=12*math.sin(i*math.pi/4),yaw=0)
                     for i in range(9)]
        self.path=Path(store.name)/"lap.json"
        self.path.write_text(json.dumps(dict(map="test",checkpoints=self.points,length_m=75.)))

    def test_return_to_start_cannot_skip_route(self):
        score=LapScore(self.path)
        first=self.points[0]
        for _ in range(20):
            score.update(first["x"],first["y"],0)
        self.assertEqual(score.next,1)
        self.assertFalse(score.report([],0)["complete"])

    def test_ordered_checkpoints_and_gates(self):
        score=LapScore(self.path)
        for point in self.points:
            score.update(point["x"],point["y"],0)
        self.assertTrue(score.report([],0)["complete"])
        self.assertFalse(score.report([42],0)["complete"])
        self.assertFalse(score.report([],1)["complete"])

    def test_strict_finish_checks_forward_side_of_finish_plane(self):
        mission=json.loads(self.path.read_text())
        mission["require_finish_line"]=True
        self.path.write_text(json.dumps(mission))
        score=LapScore(self.path)
        for point in self.points[:-1]:
            score.update(point["x"],point["y"],0)
        end=self.points[-1]
        score.update(end["x"]-1,end["y"],0)
        self.assertFalse(score.report([],0)["complete"])
        score.update(end["x"]+.1,end["y"],0)
        self.assertTrue(score.report([],0)["complete"])
