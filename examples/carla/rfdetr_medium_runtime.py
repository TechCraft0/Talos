"""RF-DETR Medium TensorRT inference for the local 576x576 COCO export."""
import cv2
import numpy as np

from rgb_perception import Perception
from trt_detector_backend import TensorRTHeads

COCO_IDS = {1: 0, 2: 1, 3: 2, 4: 3, 6: 5, 8: 7}
MEAN = np.array([.485,.456,.406],np.float32).reshape(1,3,1,1)
STD = np.array([.229,.224,.225],np.float32).reshape(1,3,1,1)


def prepare(image):
    resized = cv2.resize(image,(576,576),interpolation=cv2.INTER_LINEAR)
    rgb = cv2.dnn.blobFromImage(resized,1/255,swapRB=True)
    return (rgb-MEAN)/STD


def decode(boxes, logits, width, height, threshold=.35):
    boxes = np.asarray(boxes)[0]
    logits = np.asarray(logits,dtype=np.float32)[0]
    if boxes.shape != (300,4) or logits.shape != (300,91):
        raise ValueError(f"Unexpected RF-DETR export outputs {boxes.shape}, {logits.shape}")
    labels = np.argmax(logits,axis=1)
    conf = 1/(1+np.exp(-np.clip(logits[np.arange(len(labels)),labels],-60,60)))
    detections = []
    for i in np.argsort(conf)[::-1][:100]:
        if conf[i]<threshold:
            break
        if int(labels[i]) not in COCO_IDS:
            continue
        x,y,w,h = boxes[i]
        x1,x2=np.clip([x-w/2,x+w/2],0,1)*width
        y1,y2=np.clip([y-h/2,y+h/2],0,1)*height
        if x2>x1 and y2>y1:
            detections.append(([float(x1),float(y1),float(x2-x1),float(y2-y1)],
                               COCO_IDS[int(labels[i])],float(conf[i])))
    return detections


class RfDetrMedium(Perception):
    def __init__(self,engine,threshold=.35):
        self.net = TensorRTHeads(engine)
        self.threshold = threshold
        self.lane = None
        self.missing = 0

    def detect(self,image):
        self.net.setInput(prepare(image))
        boxes, logits = self.net.forward(("dets","labels"))
        return decode(boxes,logits,image.shape[1],image.shape[0],self.threshold)
