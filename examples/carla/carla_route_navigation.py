"""Route intent from GNSS and IMU compass; no simulator pose in control."""
import math
import numpy as np


class RouteNavigator:
    def __init__(self,points,georeference,junction_lookahead=8):
        self.xy=np.asarray([(p["x"],p["y"]) for p in points])
        self.junction=np.asarray([p["junction"] for p in points],bool)
        self.origin=np.asarray(georeference["origin"])
        self.degrees_per_m=np.column_stack([
            (np.asarray(georeference["x100"])-self.origin)/100,
            (np.asarray(georeference["y100"])-self.origin)/100])
        self.inverse=np.linalg.inv(self.degrees_per_m)
        self.index=0
        self.junction_lookahead=junction_lookahead

    def project(self,lat,lon,compass):
        if not all(math.isfinite(v) for v in (lat,lon,compass)):
            return None,False
        xy=self.inverse@(np.asarray([lat,lon])-self.origin)
        end=min(self.index+10,len(self.xy))
        section=self.xy[self.index:end]
        nearest=int(np.argmin(np.linalg.norm(section-xy,axis=1)))
        if np.linalg.norm(section[nearest]-xy)>8.:
            return None,False
        self.index+=nearest
        ahead=self.xy[max(0,self.index-1):self.index+15]
        if self.index >= len(self.xy)-5:
            # Keep intent available until the finish plane is crossed.
            # The planner still has to observe road and reject obstacles.
            tangent=self.xy[-1]-self.xy[-2]
            distance=float(np.linalg.norm(tangent))
            if distance>0:
                ahead=np.vstack((ahead,self.xy[-1]+tangent/distance*np.array([[2.],[4.],[6.]])))
        local=ahead-xy
        yaw=compass-math.pi/2
        c,s=math.cos(yaw),math.sin(yaw)
        local=local@np.asarray([[c,-s],[s,c]])
        local=local[(local[:,0]>0)&(local[:,0]<21)]
        if len(local)<2:
            return None,False
        # Only use the first forward portion of the mission in the x-monotone planner.
        end=np.flatnonzero(np.diff(local[:,0])<=0)
        if end.size:
            local=local[:end[0]+1]
        junction=bool(self.junction[self.index:self.index+self.junction_lookahead].any())
        return (local if len(local)>1 else None),junction
