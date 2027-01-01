"""CPU RGB detection and painted-lane tracking. No simulator dependencies."""
import cv2
import numpy as np

cv2.setNumThreads(3)


class Perception:
    def __init__(self, model):
        if str(model).endswith(".engine"):
            from trt_detector_backend import TensorRTHeads
            self.net = TensorRTHeads(model)
        else:
            self.net = cv2.dnn.readNetFromONNX(str(model))
        self.heads = [f"/model.24/m.{i}/Conv_output_0" for i in range(3)]
        self.anchors = [[(10,13),(16,30),(33,23)],[(30,61),(62,45),(59,119)],
                        [(116,90),(156,198),(373,326)]]
        self.lane = None
        self.missing = 0

    def detect(self, image):
        h, w = image.shape[:2]
        scale = min(640 / w, 640 / h)
        resized = cv2.resize(image, (round(w * scale), round(h * scale)))
        canvas = np.full((640, 640, 3), 114, np.uint8)
        canvas[:resized.shape[0], :resized.shape[1]] = resized
        blob = cv2.dnn.blobFromImage(canvas, 1 / 255, swapRB=True)
        self.net.setInput(blob)
        decoded = []
        for head, anchors, stride in zip(self.net.forward(self.heads),self.anchors,(8,16,32)):
            size = head.shape[-1]
            logits = head.reshape(3,85,size,size).transpose(0,2,3,1)
            anchor,y,x = np.where(logits[...,4] >= -1.3863)
            values = 1/(1+np.exp(-np.clip(logits[anchor,y,x],-60,60)))
            values[:,:2] = (2*values[:,:2]-.5+np.stack((x,y),axis=1))*stride
            values[:,2:4] = (2*values[:,2:4])**2*np.asarray(anchors)[anchor]
            decoded.append(values)
        rows = np.concatenate(decoded)
        labels = rows[:, 5:].argmax(axis=1)
        scores = rows[:, 4] * rows[np.arange(len(rows)), labels + 5]
        keep = (scores >= .23) & np.isin(labels, [0, 1, 2, 3, 5, 7])
        rows, labels, scores = rows[keep], labels[keep], scores[keep]
        boxes = (rows[:, :4] / scale).copy()
        boxes[:, :2] -= boxes[:, 2:] / 2
        indices = cv2.dnn.NMSBoxes(boxes.tolist(), scores.tolist(), .23, .45)
        return [(boxes[i].tolist(), int(labels[i]), float(scores[i])) for i in np.asarray(indices, dtype=int).flatten()]

    def lanes(self, image):
        h, w = image.shape[:2]
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        local = cv2.morphologyEx(hsv[...,2], cv2.MORPH_TOPHAT,
                                  cv2.getStructuringElement(cv2.MORPH_RECT,(13,9)))
        mask = cv2.inRange(hsv, (0, 0, 100), (180, 90, 255))
        mask &= cv2.inRange(local, 13, 255)
        mask |= cv2.inRange(hsv, (12, 85, 115), (41, 255, 255))
        roi = np.zeros_like(mask)
        cv2.fillConvexPoly(roi, np.array([[0,h-4],[int(.32*w),int(.47*h)],
                                         [int(.68*w),int(.47*h)],[w-1,h-4]]), 255)
        mask &= roi
        lines = cv2.HoughLinesP(mask, 1, np.pi/180, 13, minLineLength=15, maxLineGap=27)
        candidates = [[], []]
        if lines is not None:
            for x1,y1,x2,y2 in lines[:,0]:
                dy, dx = int(y2)-int(y1), int(x2)-int(x1)
                if abs(dy) < 10 or abs(dx/dy) > 2.6:
                    continue
                slope = dx/dy
                far = x1 + slope*(.65*h-y1)
                near = x1 + slope*(.88*h-y1)
                if slope < -.12 and -.10*w < near < .56*w:
                    candidates[0].append((far,near))
                if slope > .12 and .44*w < near < 1.10*w:
                    candidates[1].append((far,near))
        left,right = [np.median(side,axis=0) if side else None for side in candidates]
        center = None
        if left is not None and right is not None and right[1]-left[1] > .14*w:
            center = (left+right)/2
        elif left is not None:
            center = left + np.array([.115*w,.24*w])
        elif right is not None:
            center = right - np.array([.115*w,.24*w])
        if center is None:
            self.missing += 1
        else:
            self.missing = 0
            self.lane = center if self.lane is None else self.lane*.66 + center*.34
        return self.lane if self.missing <= 5 else None, left, right
