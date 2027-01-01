"""Low-speed local lattice A* and bicycle-model LQR/PID for CARLA."""
from dataclasses import dataclass
import heapq
import itertools
import math
import numpy as np


@dataclass(frozen=True)
class Plan:
    path: tuple
    speed: float
    status: str



def _intersects_swept_box(x0, y0, x1, y1, half_length, half_width, radius):
    """Check a point moving linearly in the ego-relative rectangular footprint."""
    dx, dy = x1-x0, y1-y0
    cuts = [0., 1.]
    for origin, delta, extent in ((x0,dx,half_length),(y0,dy,half_width)):
        if delta:
            cuts.extend(t for t in ((-extent-origin)/delta,(extent-origin)/delta) if 0.<t<1.)
    cuts = sorted(cuts)
    radius_sq = radius*radius
    for lo, hi in zip(cuts,cuts[1:]):
        pivot = (lo+hi)/2
        x,y=x0+dx*pivot,y0+dy*pivot
        ax,bx = (x0-math.copysign(half_length,x),dx) if abs(x)>half_length else (0.,0.)
        ay,by = (y0-math.copysign(half_width,y),dy) if abs(y)>half_width else (0.,0.)
        slope_sq = bx*bx+by*by
        t = min(hi,max(lo,-(ax*bx+ay*by)/slope_sq)) if slope_sq else lo
        if (ax+bx*t)**2+(ay+by*t)**2<=radius_sq:
            return True
    return False

class LatticePlanner:
    def __init__(self, step=1., spacing=.25, half_width=1.15, max_speed=2.4):
        self.dx = step
        self.dy = spacing
        self.margin = half_width
        self.speed = max_speed
        self.last_diagnostics = {}

    def plan(self, corridors, occupied, tracks, current_speed, route=None):
        rows = sorted((r.x,r.left,r.right) for r in corridors)
        rows = [r for r in rows if all(math.isfinite(v) for v in r) and r[0] > 0]
        self.last_diagnostics = {
            "corridor_sections": len(rows),
            "near_corridor_x": float(rows[0][0]) if rows else None,
            "far_corridor_x": float(rows[-1][0]) if rows else None,
            "horizon_x": 0.,
            "terminal_x": 0.,
            "first_unreachable_x": None,
            "layers": [],
        }
        if len(rows) < 2 or rows[0][0] > 6 or rows[-1][0] < 5:
            return self._result((), 0., "no_drivable_corridor")
        rx,lo,hi = np.asarray(rows).T
        horizon = min(20.,float(rx[-1]))
        bad = np.flatnonzero(np.diff(rx) > 2.0)
        if bad.size:
            horizon = min(horizon,float(rx[bad[0]]))
        n = int(horizon/self.dx)
        self.last_diagnostics["horizon_x"] = float(n * self.dx)
        self.last_diagnostics["corridor_gap_after_x"] = float(rx[bad[0]]) if bad.size else None
        if n < 5:
            return self._result((), 0., "incomplete_corridor")
        obs = np.asarray(occupied,dtype=float).reshape(-1,2)
        static_by_layer = [[] for _ in range(n+1)]
        forecast_by_layer = [[] for _ in range(n+1)]
        layers = self.last_diagnostics["layers"]
        for k in range(1, n+1):
            layers.append(dict(x=float(k*self.dx), expanded=0, heading=0, boundary=0,
                               static_occupancy=0, forecast=0, static_and_forecast=0,
                               clear=0, queued=0))
        nominal = max(1.,min(self.speed,current_speed+.4))
        forecast_modes = []
        for tr in tracks:
            modes = [(h.mode, np.asarray([(p.dt,p.x,p.y,p.sigma) for p in h.points],float))
                     for h in getattr(tr,"hypotheses",()) if h.confidence >= .12 and h.points]
            if not modes and tr.predicted:
                modes = [("fallback", np.asarray([(d,x,y,.20*d) for d,x,y in tr.predicted],float))]
            forecast_modes.extend((tr.radius, name, mode) for name,mode in modes)
        for k in range(1,n+1):
            x = k*self.dx
            if len(obs):
                neighbors = obs[np.abs(obs[:,0]-x)<1.75]
                static_by_layer[k].extend((float(px),float(y),self.margin+.13)
                                          for px,y in neighbors)
            secs = min(2.,x/nominal)
            previous_secs = min(2.,(x-self.dx)/nominal)
            for radius,name,mode in forecast_modes:
                times,tx,ty,sigma = mode.T
                px0,px = np.interp((previous_secs,secs),times,tx)
                py0,py = np.interp((previous_secs,secs),times,ty)
                uncertainty = min(2.,max(0.,*np.interp((previous_secs,secs),times,sigma)))
                dx0,dx1 = float(px0)-(x-self.dx), float(px)-x
                extent = 1.75 + radius + uncertainty
                if min(dx0,dx1) <= extent and max(dx0,dx1) >= -extent:
                    forecast_by_layer[k].append((float(px),float(py),radius+uncertainty,
                                                 float(tx[0]),float(ty[0]),secs,name,uncertainty,
                                                 dx0,dx1,float(py0)))
            layers[k-1]["static_candidates"] = len(static_by_layer[k])
            layers[k-1]["forecast_candidates"] = len(forecast_by_layer[k])
        root = (0,0,0)
        count = itertools.count()
        open_set = [(n,next(count),root)]
        parent = {}
        best_cost = {root:0.}
        terminal = root
        while open_set:
            _,_,node = heapq.heappop(open_set)
            k,j,slope = node
            if k > terminal[0] or (k == terminal[0] and best_cost[node]<best_cost[terminal]):
                terminal=node
            if k==n:
                terminal=node
                break
            layer = layers[k]
            layer["expanded"] += 1
            x = (k+1)*self.dx
            left = float(np.interp(x,rx,lo))+self.margin
            right = float(np.interp(x,rx,hi))-self.margin
            if left>right:
                layer["boundary"] += 3
                continue
            center=(left+right)/2
            if route is not None and route[0,0] <= x <= route[-1,0]:
                center=.2*center+.8*float(np.clip(np.interp(x,route[:,0],route[:,1]),left,right))
            for turn in (-1,0,1):
                direct=slope+turn
                if abs(direct)>2:
                    layer["heading"] += 1
                    continue
                col=j+direct
                y=col*self.dy
                if x >= rx[0] and not left <= y <= right:
                    layer["boundary"] += 1
                    continue
                # Sweep midpoint as well as the endpoint against footprint-inflated occupancy.
                mid=(j+col)*self.dy/2
                static_hit = next((obj for obj in static_by_layer[k+1]
                                   if min(abs(y-obj[1]),abs(mid-obj[1]))<obj[2]), None)
                forecast_hit = next((obj for obj in forecast_by_layer[k+1]
                                     if _intersects_swept_box(obj[8],obj[10]-j*self.dy,
                                                              obj[9],obj[1]-y,
                                                              1.75,self.margin,obj[2])), None)
                if static_hit:
                    layer["static_occupancy"] += 1
                    layer.setdefault("static_witness", dict(x=static_hit[0],y=static_hit[1],
                                                             radius=static_hit[2],candidate_y=y))
                if forecast_hit:
                    layer["forecast"] += 1
                    layer.setdefault("forecast_witness", dict(x=forecast_hit[0],y=forecast_hit[1],
                                                               radius=forecast_hit[2],ego_half_width=self.margin,candidate_y=y,
                                                               observed_x=forecast_hit[3],observed_y=forecast_hit[4],
                                                               dt=forecast_hit[5],mode=forecast_hit[6],
                                                               uncertainty=forecast_hit[7]))
                if static_hit and forecast_hit:
                    layer["static_and_forecast"] += 1
                if static_hit or forecast_hit:
                    continue
                layer["clear"] += 1
                state=(k+1,col,direct)
                cost=best_cost[node]+1.+.13*abs(y-center)+.32*abs(turn)+.07*abs(direct)
                if cost >= best_cost.get(state,math.inf):
                    continue
                layer["queued"] += 1
                parent[state]=node
                best_cost[state]=cost
                heapq.heappush(open_set,(cost+n-(k+1),next(count),state))
        k=terminal[0]
        self.last_diagnostics["terminal_x"] = float(k * self.dx)
        if k < n:
            self.last_diagnostics["first_unreachable_x"] = layers[k]["x"]
        if k < 3:
            return self._result((), 0., "lattice_blocked")
        path=[]
        while terminal != root:
            i,j,_=terminal
            path.append((float(i*self.dx),float(j*self.dy)))
            terminal=parent[terminal]
        path.append((0.,0.))
        path.reverse()
        remaining=k*self.dx
        speed=min(self.speed, math.sqrt(2*1.35*max(0.,remaining-2.5-.30*current_speed)))
        return self._result(tuple(path), speed, "lattice_tracking" if k==n else "lattice_speed_limited")

    def _result(self, path, speed, status):
        self.last_diagnostics["status"] = status
        return Plan(path, speed, status)


class LqrPid:
    def __init__(self,wheelbase=2.85,max_steer=.60):
        self.wheelbase=wheelbase
        self.max_steer=max_steer
        self.steer=0.
        self.integral=0.
        self._gain_cache={}

    def gain(self,speed,dt):
        key=(round(max(.6,speed)*4)/4,round(dt,2))
        if key not in self._gain_cache:
            v,dt=key
            a=np.array([[1.,v*dt],[0.,1.]])
            b=np.array([[0.],[v*dt/self.wheelbase]])
            q=np.diag([2.,4.])
            p=q.copy()
            for _ in range(120):
                k=np.linalg.solve(2.+b.T@p@b,b.T@p@a)
                update=q+a.T@p@(a-b@k)
                if np.max(np.abs(update-p))<1e-5:
                    p=update
                    break
                p=update
            self._gain_cache[key]=np.linalg.solve(2.+b.T@p@b,b.T@p@a)[0]
        return self._gain_cache[key]

    def step(self,plan,current_speed,dt):
        dt=float(np.clip(dt,.02,.12))
        if not plan.path or plan.speed<.15:
            self.integral=0.
            self.steer=0.
            return 0.,0.,1.
        path=np.asarray(plan.path,float)
        look=float(np.clip(2.+.6*current_speed,2.,path[-1,0]))
        x,y=path.T
        near=float(np.interp(look,x,y))
        before=float(np.interp(look-.5,x,y))
        after=float(np.interp(look+.5,x,y))
        slope=(after-before)/1.
        heading=math.atan(slope)
        curvature=(after+before-2*near)/(.25*(1+slope*slope)**1.5)
        error=np.array([-near+look*slope,-heading])
        requested=(math.atan(self.wheelbase*curvature)-self.gain(current_speed,dt)@error)/self.max_steer
        self.steer += float(np.clip(np.clip(requested,-1.,1.)-self.steer,-2.*dt,2.*dt))
        ev=plan.speed-current_speed
        u=.45*ev+.12*self.integral
        if (-1.<u<.55) or (u>=.55 and ev<0) or (u<=-1. and ev>0):
            self.integral=float(np.clip(self.integral+ev*dt,-1.5,1.5))
        return self.steer, float(np.clip(u,0.,.55)),float(np.clip(-u,0.,1.))
