"""Ordered checkpoint monitor for a closed-loop CARLA navigation mission."""
import json
import math
from pathlib import Path


class LapScore:
    def __init__(self,path,capture_radius=2.5):
        mission=json.loads(Path(path).read_text())
        self.map=mission["map"]
        self.points=mission["checkpoints"]
        if len(self.points)<8:
            raise ValueError("Closed-loop mission is too short")
        a,b=self.points[0],self.points[-1]
        if math.hypot(a["x"]-b["x"],a["y"]-b["y"])>5.0:
            raise ValueError("Mission must end near its start")
        self.total=float(mission["length_m"])
        self.radius=capture_radius
        self.require_finish_line=mission.get("require_finish_line",False)
        self.next=0
        self.progress_m=0.

    def update(self,x,y,yaw):
        while self.next<len(self.points):
            p=self.points[self.next]
            heading=(yaw-p["yaw"]+180)%360-180
            if math.hypot(x-p["x"],y-p["y"])>self.radius or abs(heading)>65:
                break
            if self.require_finish_line and self.next == len(self.points)-1:
                angle=math.radians(p["yaw"])
                if (x-p["x"])*math.cos(angle)+(y-p["y"])*math.sin(angle) < 0.:
                    break
            if self.next:
                q=self.points[self.next-1]
                self.progress_m+=math.hypot(p["x"]-q["x"],p["y"]-q["y"])
            self.next+=1

    def report(self,collisions,interventions):
        return dict(length_m=self.total,reached_m=self.progress_m,visited=self.next,
                    checkpoints=len(self.points),complete=(self.next==len(self.points)
                    and not collisions and interventions==0),collisions=len(collisions),
                    interventions=interventions)
