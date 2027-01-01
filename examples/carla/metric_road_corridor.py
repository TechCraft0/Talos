"""Vehicle-local metric corridor extraction from camera and current LiDAR.

The masks are observations of a horizontal slice, not a map. A road pixel
supports surface geometry only. An obstacle always wins over camera road.
Repair is restricted to small, enclosed gaps with current ground returns.
"""
from dataclasses import dataclass

import cv2
import numpy as np

from motion_stack import Corridor


@dataclass(frozen=True)
class CorridorResult:
    sections: tuple[Corridor, ...]
    free: np.ndarray
    unknown: np.ndarray
    obstacle: np.ndarray
    repaired: np.ndarray
    excluded: np.ndarray
    origin_xy: tuple[float, float]
    resolution: float


def _bracketed_gaps(road, blocked, axis, max_width):
    """Nonroad runs bounded by road samples in one scan direction."""
    fill = np.zeros_like(road)
    rows, barriers = (road, blocked) if axis == 1 else (road.T, blocked.T)
    out = fill if axis == 1 else fill.T
    for i, (row, barrier) in enumerate(zip(rows, barriers)):
        anchors = np.flatnonzero(row)
        lengths = np.diff(anchors)
        for k in np.flatnonzero((lengths>1)&(lengths<=max_width+1)):
            lo,hi = anchors[k:k+2]
            if not barrier[lo+1:hi].any():
                out[i,lo+1:hi] = True
    return fill


class MetricRoadCorridor:
    """Build adjacent metric cross sections without skipping unknown rows."""

    def __init__(self, grid_resolution=.25, x_limits=(3.5,20.5), y_limits=(-5.,5.),
                 max_repair_x=1.0, max_repair_y=.75, ground_support_radius=.4,
                 min_width=.9, section_step=.5):
        limits = [grid_resolution, *x_limits, *y_limits, max_repair_x, max_repair_y,
                  ground_support_radius, min_width, section_step]
        if not np.isfinite(limits).all() or min(grid_resolution,max_repair_x,max_repair_y,
                                                 ground_support_radius,min_width,section_step) <= 0:
            raise ValueError("Grid, repair distances, support and width must be finite and positive")
        if not 0 <= x_limits[0] < x_limits[1] or not y_limits[0] < y_limits[1]:
            raise ValueError("Invalid grid limits")
        self.resolution = float(grid_resolution)
        self.origin_xy = float(x_limits[0]), float(y_limits[0])
        self.xs = np.arange(*x_limits, grid_resolution) + .5*grid_resolution
        self.ys = np.arange(*y_limits, grid_resolution) + .5*grid_resolution
        if len(self.xs)<2 or len(self.ys)<2:
            raise ValueError("Grid must have multiple samples on both axes")
        self.max_repair_x = int(max_repair_x / grid_resolution)
        self.max_repair_y = int(max_repair_y / grid_resolution)
        radius = int(np.ceil(ground_support_radius/grid_resolution))
        k = np.arange(-radius,radius+1)*grid_resolution
        self.ground_kernel = np.uint8(k[:,None]**2+k[None,:]**2 <= ground_support_radius**2)
        self.min_width = float(min_width)
        self.section_stride = max(1,round(section_step/grid_resolution))
        gx,gy = np.meshgrid(self.xs,self.ys,indexing="ij")
        self.shape = gx.shape
        self.points = np.column_stack((gx.ravel(),gy.ravel(),np.zeros(gx.size)))

    def _ground_evidence(self, points):
        support = np.zeros(self.shape,np.uint8)
        if points is None:
            return support.astype(bool)
        points = np.asarray(points)
        if points.ndim!=2 or points.shape[1] not in (2,3):
            raise ValueError("Ground points must be Nx2 or Nx3")
        points = points[np.isfinite(points).all(axis=1),:2]
        indices = np.floor((points-self.origin_xy)/self.resolution).astype(np.int64)
        x,y = indices.T
        ok = (x>=0)&(x<self.shape[0])&(y>=0)&(y<self.shape[1])
        support[x[ok],y[ok]]=1
        return cv2.dilate(support,self.ground_kernel).astype(bool)

    def _occupancy(self, occupancy, origin_xy, resolution):
        occupancy = np.asarray(occupancy,dtype=bool)
        if occupancy.ndim!=2 or not np.isfinite([*origin_xy,resolution]).all() or resolution<=0:
            raise ValueError("Occupancy needs metric origin and positive resolution")
        # Sum all intersecting source tiles. Corner/center sampling can miss
        # an occupied source tile when the source grid is substantially finer.
        relative=(self.points[:,:2]-origin_xy)/resolution
        half=self.resolution/(2*resolution)
        x0,y0=np.floor(relative-half+1e-9).astype(np.int64).T
        x1,y1=np.ceil(relative+half-1e-9).astype(np.int64).T
        h,w=occupancy.shape
        within=(x0>=0)&(y0>=0)&(x1<=w)&(y1<=h)
        x0,x1=np.clip(x0,0,w),np.clip(x1,0,w)
        y0,y1=np.clip(y0,0,h),np.clip(y1,0,h)
        sums=cv2.integral(occupancy.astype(np.uint8))
        hit=sums[y1,x1]-sums[y0,x1]-sums[y1,x0]+sums[y0,x0]
        return (hit>0).reshape(self.shape),within.reshape(self.shape)

    def _sections(self, free, ego_center_y):
        sections = []
        previous = None
        for i,row in enumerate(free):
            bounds = np.flatnonzero(np.diff(np.pad(row,(1,1)).astype(np.int8))).reshape(-1,2)
            spans = [(a,b) for a,b in bounds if (b-a)*self.resolution >= self.min_width]
            if previous is not None:
                # A real gap truncates the connected corridor. The caller may
                # replan next frame when more of the road is observed.
                spans = [(a,b) for a,b in spans if max(a,previous[0])<min(b,previous[1])]
                if not spans:
                    break
                center = (self.ys[previous[0]]+self.ys[previous[1]-1])/2
            elif not spans:
                continue
            else:
                center = ego_center_y
            containing = [(a,b) for a,b in spans
                          if self.ys[a]-self.resolution/2 <= center <= self.ys[b-1]+self.resolution/2]
            if previous is None and not containing:
                # Do not start in the far side of an occupied ego lane.
                continue
            choices = containing or spans
            a,b = max(choices,key=lambda x:(x[1]-x[0],-abs((self.ys[x[0]]+self.ys[x[1]-1])/2-center)))
            previous = a,b
            if not sections or i % self.section_stride==0:
                sections.append(Corridor(float(self.xs[i]),
                                         float(self.ys[a]-self.resolution/2),
                                         float(self.ys[b-1]+self.resolution/2)))
        return tuple(sections)

    def build(self, fusion, semantic, lane_mask, ground_xy, occupancy, origin_xy, resolution,
              ego_center_y=0., ground_plane=None, curb_xy=None):
        """Map projected semantic and current LiDAR evidence into metric sections.

        Semantic road is 0, unknown is 255, and all other IDs deny repair.
        Lane mask is a filled allowed region, not a painted-marking image.
        Occupancy input is indexed [y,x]; returned masks are indexed [x,y].
        Ground plane optionally supplies z = ax+by+c from the current LiDAR.
        Curb samples optionally give metric forbidden cells, independent of
        semantic classifications. An empty scan must disable this controller.
        """
        semantic=np.asarray(semantic)
        if semantic.ndim!=2 or semantic.shape!=(fusion.height,fusion.width):
            raise ValueError("Semantic mask must match calibrated image shape")
        if lane_mask is not None and np.asarray(lane_mask).shape!=semantic.shape:
            raise ValueError("Lane mask must match semantic shape")
        points=self.points
        if ground_plane is not None:
            plane=np.asarray(ground_plane,dtype=float)
            if plane.shape!=(3,) or not np.isfinite(plane).all():
                raise ValueError("Expected finite three-value ground plane")
            points=points.copy()
            points[:,2]=points[:,:2]@plane[:2]+plane[2]
        uv,visible=fusion.project(points)
        visible=np.asarray(visible,bool)&np.isfinite(uv).all(axis=1)
        cols,rows=np.rint(np.nan_to_num(uv,nan=-1.,posinf=-1.,neginf=-1.)).astype(np.int64).T
        visible &= (cols>=0)&(cols<fusion.width)&(rows>=0)&(rows<fusion.height)
        seen_label=np.full(len(points),255,dtype=np.uint8)
        seen_label[visible]=semantic[rows[visible],cols[visible]]
        allowed=visible.copy()
        if lane_mask is not None:
            allowed[visible] &= np.asarray(lane_mask)[rows[visible],cols[visible]]!=0
        allowed=allowed.reshape(self.shape)
        seen_label=seen_label.reshape(self.shape)
        obstacle,grid_extent=self._occupancy(occupancy,origin_xy,resolution)
        if curb_xy is not None:
            obstacle |= self._ground_evidence(curb_xy)
        eligible=allowed & grid_extent
        excluded=~eligible | ((seen_label!=0)&(seen_label!=255))
        road=(seen_label==0)&~excluded&~obstacle
        blocked=excluded|obstacle
        bounded = _bracketed_gaps(road,blocked,1,self.max_repair_y)
        bounded &= _bracketed_gaps(road,blocked,0,self.max_repair_x)
        repaired=bounded & ~blocked & self._ground_evidence(ground_xy)
        free=road|repaired
        unknown=~free&~obstacle&~excluded
        sections=self._sections(free,ego_center_y)
        return CorridorResult(sections,free,unknown,obstacle,repaired,excluded,self.origin_xy,self.resolution)
