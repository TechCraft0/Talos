"""Combine a semantic road candidate with the existing learned lane head."""
from dataclasses import dataclass
import importlib
import numpy as np

from road_segmentation import RoadSegmentation


@dataclass(frozen=True)
class CandidateMasks:
    drivable: np.ndarray
    lane: np.ndarray
    semantic: np.ndarray


class SemanticRoadAndLane:
    def __init__(self, engine, module, options=None):
        module_name,_,class_name=module.partition(":")
        cls=getattr(importlib.import_module(module_name),class_name or "Candidate")
        self.candidate=cls(**(options or {}))
        self.lane=RoadSegmentation(engine)
        self.name=getattr(self.candidate,"name",module)

    def infer(self, bgr):
        lane=self.lane.infer(bgr).lane
        semantic=self.candidate.predict(bgr)
        if semantic.shape!=bgr.shape[:2] or semantic.dtype!=np.uint8:
            raise ValueError("Road semantic output must be a camera-sized uint8 mask")
        return CandidateMasks((semantic==0).astype(np.uint8)*255,lane,semantic)

    def close(self):
        self.lane.close()
        if hasattr(self.candidate,"close"):
            self.candidate.close()
