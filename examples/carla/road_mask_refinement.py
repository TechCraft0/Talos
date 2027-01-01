"""LiDAR-supported, bounded repairs for the ego-lane road segmentation mask."""
import cv2
import numpy as np


class RoadMaskRefiner:
    def __init__(self):
        self.close_kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(25,9))
        self.support_kernel=cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(13,9))
        self.vertical_kernel=cv2.getStructuringElement(cv2.MORPH_RECT,(1,21))

    def apply(self,road,corridor,ground_hits,obstacle_mask):
        road=np.asarray(road!=0,np.uint8)
        corridor=np.asarray(corridor!=0,np.uint8)
        ground=np.asarray(ground_hits!=0,np.uint8)
        obstacle=np.asarray(obstacle_mask!=0,np.uint8)
        if not (road.shape==corridor.shape==ground.shape==obstacle.shape) or road.ndim!=2:
            raise ValueError("Masks must be two-dimensional with identical dimensions")
        seed=road & corridor
        # Require a locally bounded gap in both directions. A gap that opens
        # into the edge of a lane is left to segmentation or later evidence.
        horizontal=cv2.morphologyEx(seed,cv2.MORPH_CLOSE,self.close_kernel)
        vertical=cv2.morphologyEx(seed,cv2.MORPH_CLOSE,self.vertical_kernel)
        support=cv2.dilate(ground,self.support_kernel)
        add=(horizontal & vertical) & support & corridor & (1-seed) & (1-obstacle)
        return np.uint8((seed | add)*255),np.uint8(add*255)
