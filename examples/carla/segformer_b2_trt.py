"""SegFormer B2 using the same preprocessing and decoder as its CPU baseline."""
from pathlib import Path
from segformer_candidate import prepare,decode
from trt_detector_backend import TensorRTHeads


class Candidate:
    name="SegFormer-B2 Cityscapes (TensorRT FP16)"
    def __init__(self,engine=None):
        root=Path(__file__).resolve().parents[1]
        self.net=TensorRTHeads(engine or root/"work/segformer/b2-sm89-fp16.engine",(1,3,512,512))

    def predict(self,bgr):
        self.net.setInput(prepare(bgr,(512,512)))
        logits,=self.net.forward(("logits",))
        return decode(logits,bgr.shape[:2])

    def close(self):
        self.net.close()
