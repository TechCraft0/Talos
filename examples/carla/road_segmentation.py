"""YOLOP pretrained BDD100K drivable-area and lane-line TensorRT heads."""

from dataclasses import dataclass

import cv2
import numpy as np

OUTPUTS = ("drive_area_seg", "lane_line_seg")
MEAN = np.asarray((.485, .456, .406), dtype=np.float32)[None, :, None, None]
STD = np.asarray((.229, .224, .225), dtype=np.float32)[None, :, None, None]


@dataclass(frozen=True)
class RoadMasks:
    drivable: np.ndarray
    lane: np.ndarray


def prepare(bgr, size=640):
    if bgr.dtype != np.uint8 or bgr.ndim != 3 or bgr.shape[2] != 3 or not bgr.size:
        raise ValueError("YOLOP requires a non-empty HWC BGR uint8 image")
    h, w = bgr.shape[:2]
    scale = min(size / w, size / h)
    width, height = max(1, round(w * scale)), max(1, round(h * scale))
    x, y = (size - width) // 2, (size - height) // 2
    canvas = np.full((size, size, 3), 114, np.uint8)
    canvas[y:y + height, x:x + width] = cv2.resize(bgr, (width, height), interpolation=cv2.INTER_AREA)
    rgb = cv2.dnn.blobFromImage(canvas, 1 / 255, swapRB=True)
    return (rgb - MEAN) / STD, (x, y, width, height)


def restore(logits, box, shape):
    x, y, w, h = box
    if logits.ndim != 4 or logits.shape[:2] != (1, 2):
        raise ValueError(f"Expected a YOLOP segmentation output of shape [1, 2, H, W], got {logits.shape}")
    _, _, output_h, output_w = logits.shape
    if y+h > output_h or x+w > output_w:
        raise ValueError("YOLOP output resolution differs from its input resolution")
    mask = np.asarray(logits[0, 1, y:y+h, x:x+w] > logits[0, 0, y:y+h, x:x+w], np.uint8) * 255
    return cv2.resize(mask, (shape[1], shape[0]), interpolation=cv2.INTER_NEAREST)


class RoadSegmentation:
    """Run exported YOLOP semantic heads on this host's TensorRT engine."""

    def __init__(self, engine):
        from trt_detector_backend import TensorRTHeads

        self.backend = TensorRTHeads(engine)
        if not set(OUTPUTS).issubset(self.backend.names):
            self.close()
            raise ValueError("TensorRT engine is missing named YOLOP segmentation outputs")
        input_array, _ = self.backend.buffers[self.backend.input_name]
        if input_array.shape != (1, 3, 640, 640):
            self.close()
            raise ValueError(f"Expected YOLOP 640x640, got {input_array.shape}")

    def infer(self, bgr):
        tensor, box = prepare(bgr)
        self.backend.setInput(tensor)
        road, lane = self.backend.forward(OUTPUTS)
        return RoadMasks(restore(road, box, bgr.shape), restore(lane, box, bgr.shape))

    def close(self):
        self.backend.close()
