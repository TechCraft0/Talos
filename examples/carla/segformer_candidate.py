"""Pinned SegFormer-B0 Cityscapes ONNX inference for the Talos benchmark.

The NVIDIA checkpoint is distributed as an ONNX conversion by Xenova:
https://huggingface.co/Xenova/segformer-b0-finetuned-cityscapes-512-1024
Revision 498e4add74041c22a9908388f600d836d57f06ea.
Cityscapes labels contain road, sidewalk and terrain, but no separate curb or
shoulder class. Do not interpret class 1 as the physical curb itself.
"""
from pathlib import Path

import cv2
import numpy as np


LABELS = (
    "road", "sidewalk", "building", "wall", "fence", "pole", "traffic light",
    "traffic sign", "vegetation", "terrain", "sky", "person", "rider", "car",
    "truck", "bus", "train", "motorcycle", "bicycle",
)
DEFAULT_MODEL = Path(__file__).resolve().parents[1] / "work/segformer/b0-cityscapes.onnx"
MEAN = np.array((.485,.456,.406),dtype=np.float32)[:,None,None]
STD = np.array((.229,.224,.225),dtype=np.float32)[:,None,None]


def prepare(bgr, input_size):
    """Use the exported processor contract: RGB, resize and normalize."""
    if bgr.ndim != 3 or bgr.shape[2] != 3 or bgr.dtype != np.uint8 or not bgr.size:
        raise ValueError("Expected nonempty HxWx3 uint8 BGR")
    resized = cv2.resize(bgr,input_size,interpolation=cv2.INTER_LINEAR)
    rgb = resized[:,:,::-1].transpose(2,0,1).astype(np.float32) / np.float32(255.)
    return np.ascontiguousarray(((rgb-MEAN)/STD)[None])


def decode(logits, shape):
    """Resize logits before selecting the best semantic class."""
    logits = np.asarray(logits)
    if logits.ndim != 4 or logits.shape[:2] != (1,len(LABELS)):
        raise ValueError(f"Expected [1,{len(LABELS)},H,W], got {logits.shape}")
    height,width = shape
    resized = cv2.resize(logits[0].transpose(1,2,0),(width,height),
                         interpolation=cv2.INTER_LINEAR)
    return resized.argmax(axis=2).astype(np.uint8)


class Candidate:
    name = "SegFormer-B0 Cityscapes (ONNX FP32)"
    road_id = 0
    sidewalk_id = 1
    terrain_id = 9

    def __init__(self, model=DEFAULT_MODEL, *, input_size=(512,512), threads=4):
        import onnxruntime as ort
        if len(input_size)!=2 or any(not isinstance(v,int) or v<32 or v%32 for v in input_size):
            raise ValueError("Input width and height must be positive multiples of 32")
        self.input_size=input_size
        options=ort.SessionOptions()
        options.intra_op_num_threads=threads
        options.inter_op_num_threads=1
        self.session=ort.InferenceSession(str(model),options,providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name

    def predict(self,bgr):
        logits, = self.session.run(["logits"],{self.input_name:prepare(bgr,self.input_size)})
        return decode(logits,bgr.shape[:2])


class CandidateWide(Candidate):
    """Preserve more of the original camera aspect ratio and spatial detail."""
    name = "SegFormer-B0 Cityscapes wide (ONNX FP32)"

    def __init__(self):
        super().__init__(input_size=(1024,576))


class CandidateB2(Candidate):
    """Higher capacity checkpoint with the official 512-square processor."""
    name = "SegFormer-B2 Cityscapes (ONNX FP32)"

    def __init__(self):
        super().__init__(DEFAULT_MODEL.with_name("b2-cityscapes.onnx"))
