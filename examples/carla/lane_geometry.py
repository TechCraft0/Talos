"""Ego-lane fitting from a learned binary lane mask, in image coordinates.

No scene truth or intensity thresholds are used. Coordinates refer to the
original (unletterboxed) camera image at the two canonical rows 0.65H, 0.88H.
"""
from dataclasses import dataclass
import math
import cv2
import numpy as np


@dataclass(frozen=True)
class LaneFit:
    left: np.ndarray | None
    right: np.ndarray | None
    center: np.ndarray | None
    observed_sides: int
    confidence: float


class LaneGeometry:
    _anchor = np.array([.65, .88])
    _default_width = np.array([.23, .48])

    def __init__(self):
        self._priors = [None, None]
        self._width = self._default_width.copy()
        self._missed = 0

    @staticmethod
    def _interp(values, y):
        return values[0] + (y-.65)*(values[1]-values[0])/.23

    def _row_candidates(self, mask):
        h, w = mask.shape
        stride = max(3,round(h*.025))
        rows = []
        for y in range(round(.95*h),round(.53*h),-stride):
            hits = mask[max(0,y-stride//2):y+stride//2+1].sum(axis=0)
            strong = hits >= max(1,stride//5)
            boundaries = np.flatnonzero(np.diff(np.pad(strong,(1,1)).astype(np.int8)))
            centers = []
            for lo,hi in boundaries.reshape(-1,2):
                if hi-lo>max(20,.11*w):
                    continue
                strength = float(hits[lo:hi].sum())
                if strength<2:
                    continue
                x = (hits[lo:hi]@np.arange(lo,hi))/strength/w
                centers.append((x,min(strength,4.*stride)))
            rows.append((y/h,centers))
        return rows

    def _side(self, rows, side):
        prior = self._priors[side]
        nominal = np.full(2,.5) + (-.5 if side==0 else .5)*self._width
        expectation = nominal if prior is None else .80*prior+.20*nominal
        points = []
        last = None
        for y,centers in rows:
            expected = self._interp(expectation,y)
            center = .5 if all(p is None for p in self._priors) else np.mean([
                self._interp(self._priors[i], y) if self._priors[i] is not None
                else self._interp(np.full(2,.5)+(-.5 if i==0 else .5)*self._width,y)
                for i in (0,1)
            ])
            if last is not None:
                old_y,x = last
                drift = self._interp(expectation,y)-self._interp(expectation,old_y)
                expected = .62*(x+drift)+.38*expected
            width = max(.12,self._interp(self._width,y))
            # Half-plane gate prevents fitting the same lane marking for both sides.
            gate = min(.22,max(.065,.55*width))
            viable = [(abs(x-expected)+.015/(.2+weight/10),x,weight)
                      for x,weight in centers
                      if abs(x-expected)<gate
                      and ((x<center-.025) if side==0 else (x>center+.025))]
            if viable:
                _,x,weight=min(viable)
                points.append((y,x,weight))
                last=(y,x)
        if len(points)<4:
            return None,0.
        ys,xs,ws=np.asarray(points).T
        if np.ptp(ys)<.09 or ys.min()>.79 or ys.max()<.79:
            return None,0.
        t=(ys-.76)/.20
        poly=np.column_stack((np.ones(len(t)),t,t*t))
        active=np.ones(len(t),dtype=bool)
        coef=None
        for _ in range(3):
            if active.sum()<4:
                return None,0.
            weight=np.sqrt(ws[active]/ws.max())
            # Slight curvature regularization prevents unstable extrapolation over dashed gaps.
            matrix=np.vstack((poly[active]*weight[:,None],np.array([[0.,0.,.40]])))
            rhs=np.r_[xs[active]*weight,0.]
            coef=np.linalg.lstsq(matrix,rhs,rcond=None)[0]
            residual=np.abs(poly@coef-xs)
            active=residual<=max(.019,2.8*np.median(residual))
        if active.sum()<4 or np.ptp(ys[active])<.09:
            return None,0.
        anchors=(self._anchor-.76)/.20
        fit=coef[0]+coef[1]*anchors+coef[2]*anchors**2
        if np.any(fit<-.12) or np.any(fit>1.12):
            return None,0.
        score=min(1.,float(active.sum())/10)*min(1.,float(np.ptp(ys[active]))/.25)
        return fit,score

    def fit(self,lane_mask,road_mask=None):
        lane=np.asarray(lane_mask)
        if lane.ndim!=2 or min(lane.shape)<32:
            raise ValueError("Lane mask must be an HxW image (minimum 32 px per axis)")
        mask=np.uint8(lane>0)
        if road_mask is not None:
            road=np.asarray(road_mask)
            if road.shape!=lane.shape:
                raise ValueError("Road and lane masks must have the same shape")
            # Marking predictions on the shoulder can be valid lane boundaries.
            # Use a broad support band rather than forcing road/line exact overlap.
            kernel=max(3,round(min(mask.shape)*.043))|1
            support=cv2.dilate(np.uint8(road>0),np.ones((kernel,kernel),np.uint8))
            mask &= support
        rows=self._row_candidates(mask)
        fits=[self._side(rows,i) for i in (0,1)]
        left,right=[pair[0] for pair in fits]
        cl,cr=[pair[1] for pair in fits]
        if left is not None and right is not None:
            width=right-left
            valid=np.all(width>=.56*self._width)&np.all(width<=1.46*self._width)&(width[1]>width[0]+.025)
            if valid:
                self._width=.88*self._width+.12*width
            elif cl>=cr:
                right=None
            else:
                left=None
        if left is not None and right is not None:
            center=(left+right)*.5
            sides,confidence=2,math.sqrt(cl*cr)
        elif left is not None:
            center=left+self._width*.5
            sides,confidence=1,.62*cl
        elif right is not None:
            center=right-self._width*.5
            sides,confidence=1,.62*cr
        else:
            self._missed+=1
            if self._missed>=3:
                self._priors=[None,None]
            return LaneFit(None,None,None,0,0.)
        if np.any(center<.12) or np.any(center>.88):
            self._missed+=1
            return LaneFit(None,None,None,0,0.)
        self._missed=0
        for i,fit in enumerate((left,right)):
            if fit is not None:
                prior=self._priors[i]
                self._priors[i]=fit.copy() if prior is None else .46*prior+.54*fit
        w=mask.shape[1]
        return LaneFit(None if left is None else left*w,None if right is None else right*w,
                       center*w,sides,float(confidence))
