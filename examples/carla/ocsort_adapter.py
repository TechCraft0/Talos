"""Class-separated official OC-SORT, attaching only current metric observations."""
from dataclasses import dataclass
import math
import numpy as np
from scipy.optimize import linear_sum_assignment

from motion_stack import Track
from vendor.ocsort.ocsort import KalmanBoxTracker, OCSort


@dataclass
class Metric:
    track_id: int
    position: np.ndarray
    velocity: np.ndarray
    time: float


class MetricOcSort:
    def __init__(self, width, height, detection_threshold=.30):
        self.shape = (height, width)
        self.detection_threshold = detection_threshold
        self.trackers = {}
        self.metric = {}
        self.next_id = 1

    def update(self, t, objects, ego_delta=(0.,0.,0.)):
        dx,dy,yaw=ego_delta
        c,s=math.cos(yaw),math.sin(yaw)
        rotation=np.array([[c,s],[-s,c]])
        self.metric={k:m for k,m in self.metric.items() if t-m.time<=1.0}
        for state in self.metric.values():
            state.position=rotation@(state.position-[dx,dy])
            state.velocity=rotation@state.velocity
        groups={}
        for obj in objects:
            groups.setdefault(int(obj.label),[]).append(obj)
        current=[]
        for cls in sorted(self.trackers.keys() | groups.keys()):
            if cls not in self.trackers:
                # Upstream resets a shared class counter on construction. Preserve
                # the global allocator when a new class appears during a run.
                next_box_id = KalmanBoxTracker.count
                self.trackers[cls]=OCSort(det_thresh=self.detection_threshold,max_age=15,min_hits=1,
                                           iou_threshold=.20,delta_t=3,use_byte=True)
                KalmanBoxTracker.count = next_box_id
            group=groups.get(cls,[])
            xyxy=[]
            for o in group:
                x,y,w,h=o.bbox_xywh
                xyxy.append((x,y,x+w,y+h,o.confidence))
            detections=np.asarray(xyxy,dtype=float).reshape(-1,5)
            tracked=self.trackers[cls].update(detections.copy(),self.shape,self.shape)
            if not len(tracked) or not len(group):
                continue
            a,b=tracked[:,None,:4],detections[None,:,:4]
            overlap=np.maximum(np.minimum(a[...,2:],b[...,2:])-np.maximum(a[...,:2],b[...,:2]),0).prod(axis=-1)
            union=np.maximum(1e-6,(a[...,2:]-a[...,:2]).prod(axis=-1)+(b[...,2:]-b[...,:2]).prod(axis=-1)-overlap)
            iou=overlap/union
            rows,cols=linear_sum_assignment(1-iou)
            for row,col in zip(rows,cols):
                obj=group[col]
                if iou[row,col]<.25 or obj.x is None or obj.y is None:
                    continue
                key=(cls,int(tracked[row,4]))
                position=np.array([obj.x,obj.y],float)
                if not np.isfinite(position).all():
                    continue
                previous=self.metric.get(key)
                if previous is None:
                    previous=Metric(self.next_id,position,np.zeros(2),t)
                    self.next_id+=1
                elif t>previous.time:
                    change=np.clip((position-previous.position)/(t-previous.time),-12.,12.)
                    previous.velocity=.72*previous.velocity+.28*change
                    previous.position=position
                    previous.time=t
                self.metric[key]=previous
                radius=.45 if cls in (0,1,3) else 1.05
                prediction=tuple((d,*(position+d*previous.velocity)) for d in (0.,.5,1.,1.5,2.))
                current.append(Track(previous.track_id,*position,*previous.velocity,cls,obj.confidence,radius,prediction))
        return tuple(current)
