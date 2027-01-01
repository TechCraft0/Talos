"""Adapter from metric tracks to lattice planning and lateral/longitudinal control."""
from dataclasses import dataclass
import numpy as np
from lattice_control import LatticePlanner, LqrPid
from motion_stack import MotionResult, MotionStack
from vru_yield import VruYield


@dataclass(frozen=True)
class ForecastTrack:
    radius: float
    predicted: tuple
    hypotheses: tuple


class DeployMotion:
    def __init__(self, max_speed=2.4):
        self.fallback = MotionStack(max_speed=max_speed)
        self.planner = LatticePlanner(max_speed=max_speed)
        self.control = LqrPid()
        self.vru_yield=VruYield()
        self.yield_ids=()
        self.blocked_until = -np.inf
        self.last = None
        self.history = {}

    def vehicle_hold(self,t,tracks,route,points):
        # At low speed a stopped vehicle overlapping the intended lane
        # takes priority over steering around a transient gap in the mask.
        for obj in tracks:
            if str(obj.label) not in {"2","5","7","car","truck","bus"}:
                continue
            if not 0.5 < obj.x <= 9.5 or abs(obj.vx) > .6:
                continue
            center = float(np.interp(obj.x,route[:,0],route[:,1])) if route is not None and len(route) else 0.
            # A roadside detection can overlap the projected route at a
            # bend. Require matching range returns inside the ego sweep.
            if abs(obj.y-center) < 1.95 and any(
                    abs(x-obj.x)<1.5 and abs(y)<1.4 for x,y in points):
                self.blocked_until=t+.55
                break
        return t <= self.blocked_until

    def step(self,t,speed,observations,corridors,occupancy=None,ego_delta=(0.,0.,0.),
             grid_origin=(0.,0.),grid_resolution=.25,external_tracks=None,route=None,speed_cap=None):
        delta=.05 if self.last is None else t-self.last
        if delta<=0:
            raise ValueError("Motion time must increase")
        self.last=t
        tracks=tuple(external_tracks) if external_tracks is not None else self.fallback._track(
            t,min(delta,.5),observations,ego_delta)
        points=MotionStack._occupancy_points(occupancy,grid_origin,grid_resolution)
        try:
            from trajectory_predictor import TrajectorySample, predict_trajectory
        except ImportError:
            TrajectorySample=predict_trajectory=None
        forecasts=[]
        dx,dy,angle=ego_delta
        c,s=np.cos(angle),np.sin(angle)
        ids={track.id for track in tracks}
        self.history={key:value for key,value in self.history.items() if key in ids}
        for track in tracks:
            samples=[(ts,c*(x-dx)+s*(y-dy),-s*(x-dx)+c*(y-dy))
                     for ts,x,y in self.history.get(track.id,[]) if t-ts<=1.8]
            samples.append((t,track.x,track.y))
            self.history[track.id]=samples
            modes=predict_trajectory([TrajectorySample(*row) for row in samples],horizon=2.,step=.2) if predict_trajectory else ()
            forecasts.append(ForecastTrack(track.radius,track.predicted,tuple(modes)))
        plan=self.planner.plan(corridors,points,forecasts,speed,route=route)
        if speed_cap is not None:
            from dataclasses import replace
            plan=replace(plan,speed=min(plan.speed,speed_cap))
        yielding,self.yield_ids=self.vru_yield.check(t,speed,plan.path,tracks,forecasts)
        if self.vehicle_hold(t,tracks,route,points):
            from dataclasses import replace
            plan=replace(plan,speed=0.,status="vehicle_hold")
        if yielding:
            from dataclasses import replace
            plan=replace(plan,speed=0.,status="vru_yield")
        steer,throttle,brake=self.control.step(plan,speed,delta)
        return MotionResult(steer,throttle,brake,plan.speed,plan.path,tracks,plan.status)
