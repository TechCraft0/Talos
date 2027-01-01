"""Low-speed vulnerable-user right-of-way based only on fused tracks."""
import math
import numpy as np


class VruYield:
    def __init__(self):
        self.until=-math.inf
        self.active_ids=()

    def check(self,t,speed,path,tracks,forecasts):
        corridor=np.asarray(path,dtype=float)
        def center(x):
            if len(corridor):
                return float(np.interp(x,corridor[:,0],corridor[:,1]))
            return 0.
        distance=max(8.0,min(14.0,4.0+1.3*speed+speed*speed/2.4))
        hits=[]
        for track,forecast in zip(tracks,forecasts):
            if str(track.label) not in {"0","1","3","person","pedestrian","cyclist","bicycle"}:
                continue
            # Do not shrink the stopping envelope underneath a crossing
            # pedestrian as the car decelerates.
            holding=t<=self.until and track.id in self.active_ids
            limit=max(11.,distance) if holding else distance
            width=2.15 if holding and str(track.label) in {"0","person","pedestrian"} else 1.6
            inside_now=(0.8<track.x<=limit and abs(track.y-center(track.x))<=width)
            predictive=False
            if 1.5<track.x<distance+1 and abs(track.y-center(track.x))<3.5 and abs(track.vy)>.28:
                for hypothesis in forecast.hypotheses:
                    if hypothesis.confidence<.15:
                        continue
                    if any(.15<=p.dt<=1.25 and .8<p.x<=distance and abs(p.y-center(p.x))<1.45
                           for p in hypothesis.points):
                        predictive=True
                        break
            if inside_now or predictive:
                hits.append(track.id)
        if hits:
            self.until=t+.65
            self.active_ids=tuple(hits)
        return t<=self.until,self.active_ids if t<=self.until else ()
