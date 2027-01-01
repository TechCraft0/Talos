"""Camera/LiDAR perception with a vehicle-local x-forward, y-right, z-up frame."""
from dataclasses import dataclass
import math

import cv2
import numpy as np


@dataclass
class FusedObject:
    label: int
    confidence: float | None
    bbox_xywh: tuple[float, float, float, float] | None
    x: float | None
    y: float | None
    range_m: float | None
    source: str


@dataclass
class FusionResult:
    objects: list[FusedObject]
    ground_mask: np.ndarray
    lane_mask: np.ndarray
    drivable_mask: np.ndarray
    lane_center: np.ndarray | None
    occupancy: np.ndarray
    origin_xy: tuple[float, float]
    grid_resolution: float
    lidar_objects: list[FusedObject]
    lidar_valid: bool
    planning_mask: np.ndarray | None = None
    learned_lane_sides: int | None = None
    raw_corridor_mask: np.ndarray | None = None
    repaired_pixels: int = 0
    metric_corridor: object | None = None
    road_only_corridor: object | None = None


def mount_matrix(roll, pitch, yaw):
    r, p, y = np.deg2rad([roll, pitch, yaw])
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    # CARLA local +x rotates toward +z with positive pitch and toward +y with positive yaw.
    return np.array([[cp * cy, cy * sp * sr - sy * cr, -cy * sp * cr - sy * sr],
                     [cp * sy, sy * sp * sr + cy * cr, -sy * sp * cr + cy * sr],
                     [sp, -cp * sr, cp * cr]], dtype=np.float32)


class Fusion:
    """Fuse simultaneous sensors. Calls with run_detection=False do not reuse stale boxes."""

    def __init__(self, detector, width, height, fov_deg=80,
                 camera_xyz=(2.6, 0., 1.5), camera_pitch_deg=-3.,
                 lidar_xyz=(0., 0., 2.2), lidar_mount_rpy_deg=(0., 0., 0.), segmentation=None, repair_road=False, metric_road=False, route_recovery=False):
        if width <= 0 or height <= 0 or not 1 < fov_deg < 179:
            raise ValueError("Invalid camera dimensions or field of view")
        self.detector = detector
        self.segmentation = segmentation
        if segmentation is not None:
            from lane_geometry import LaneGeometry
            self.lane_geometry = LaneGeometry()
        self.metric_road = None
        self.route_recovery = route_recovery
        if metric_road:
            from metric_road_corridor import MetricRoadCorridor
            self.metric_road = MetricRoadCorridor()
        self.road_refiner = None
        if segmentation is not None and repair_road:
            from road_mask_refinement import RoadMaskRefiner
            self.road_refiner = RoadMaskRefiner()
        self.width, self.height = width, height
        self.focal = width / (2 * math.tan(math.radians(fov_deg / 2)))
        self.camera_xyz = np.asarray(camera_xyz, np.float32)
        self.camera_mount = mount_matrix(0, camera_pitch_deg, 0)
        self.lidar_xyz = np.asarray(lidar_xyz, np.float32)
        self.lidar_mount = mount_matrix(*lidar_mount_rpy_deg)
        self.origin_xy = (-24., -25.)
        self.grid_resolution = .25
        self.grid_shape = (200, 320)
        self._top_hat = cv2.getStructuringElement(cv2.MORPH_RECT, (13, 9))
        self._close = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7))

    def project(self, ego_xyz):
        pc = (ego_xyz - self.camera_xyz) @ self.camera_mount
        valid = pc[:, 0] > .2
        uv = np.full((len(pc), 2), np.nan, np.float32)
        uv[valid, 0] = self.width / 2 + self.focal * pc[valid, 1] / pc[valid, 0]
        uv[valid, 1] = self.height / 2 - self.focal * pc[valid, 2] / pc[valid, 0]
        return uv, valid

    def classify_ground(self, points, return_plane=False):
        x, y, z = points.T
        radius = np.hypot(x, y)
        # Low returns from the near field fit a locally planar road. The estimate
        # can fall back to the vehicle reference plane when the road is obscured.
        low = (radius > 2.0) & (radius < 25.0) & (np.abs(y) < 12.) & (np.abs(z) < .55)
        plane = np.zeros(3, np.float32)
        if np.count_nonzero(low) >= 16:
            rows = points[low]
            seed = np.quantile(rows[:, 2], .35)
            plane[2] = seed
            if len(rows) > 1500:
                rows = rows[::math.ceil(len(rows) / 1500)]
            basis = np.column_stack([rows[:, :2], np.ones(len(rows))])
            selected = np.abs(rows[:, 2] - seed) < .25
            for _ in range(2):
                if np.count_nonzero(selected) < 12:
                    break
                chosen = basis[selected]
                if np.linalg.matrix_rank(chosen) < 3:
                    break
                fit = np.linalg.lstsq(chosen, rows[selected, 2], rcond=None)[0]
                if np.linalg.norm(fit[:2]) > .20 or abs(fit[2]) > .6:
                    break
                plane = fit
                selected = np.abs(rows[:, 2] - basis @ plane) < .16
        relative_height = z - (x * plane[0] + y * plane[1] + plane[2])
        ground = np.abs(relative_height) < .17
        return (ground, relative_height, plane) if return_plane else (ground, relative_height)

    def occupancy(self, obstacle_points):
        coords = (obstacle_points[:, :2] - self.origin_xy) / self.grid_resolution
        ix, iy = np.floor(coords).astype(np.int32).T
        rows, cols = self.grid_shape
        inside = (ix >= 0) & (ix < cols) & (iy >= 0) & (iy < rows)
        occupied = np.zeros(self.grid_shape, dtype=bool)
        occupied[iy[inside], ix[inside]] = True
        return occupied

    def cluster_surroundings(self, obstacle_points, occupied, associated):
        """Cluster short obstacle components, including objects outside the image."""
        if not np.any(occupied):
            return []
        # Dilation bridges gaps between adjacent LiDAR rings. Read original
        # occupied-cell labels back before estimating object dimensions.
        vicinity = cv2.dilate(np.uint8(occupied), np.ones((3, 3), np.uint8))
        _, labels = cv2.connectedComponents(vicinity, connectivity=8)
        coords = np.floor((obstacle_points[:, :2] - self.origin_xy) / self.grid_resolution).astype(np.int32)
        ix, iy = coords.T
        rows, cols = occupied.shape
        inside = (ix >= 0) & (ix < cols) & (iy >= 0) & (iy < rows)
        points = obstacle_points[inside, :2]
        groups = labels[iy[inside], ix[inside]]
        known = np.array([(o.x, o.y) for o in associated if o.x is not None], np.float32).reshape(-1, 2)
        out = []
        if len(points) < 3:
            return out
        order = np.argsort(groups)
        cuts = np.flatnonzero(np.diff(groups[order])) + 1
        for indices in np.split(order, cuts):
            if len(indices) < 3:
                continue
            cloud = points[indices]
            dims = np.ptp(cloud, axis=0)
            if np.any(dims > 8.0):
                continue  # Buildings and long walls remain represented in occupied.
            centroid = np.median(cloud, axis=0)
            if len(known) and np.any(np.linalg.norm(known-centroid, axis=1) < 1.7):
                continue
            x, y = map(float, centroid)
            out.append(FusedObject(-1, None, None, x, y, math.hypot(x, y), "lidar"))
        return out

    def classify_image(self, bgr, lane_center, left, right, ground_uv, obstacle_uv):
        h, w = bgr.shape[:2]
        # Classify asphalt by local colour/texture, then retain the connected
        # component(s) with either near-road or metric LiDAR ground support.
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        local = cv2.morphologyEx(hsv[..., 2], cv2.MORPH_TOPHAT, self._top_hat)
        white = cv2.inRange(hsv, (0, 0, 100), (180, 90, 255))
        white &= cv2.inRange(local, 13, 255)
        yellow = cv2.inRange(hsv, (12, 85, 115), (41, 255, 255))
        markings = white | yellow
        roi = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(roi, np.array([[0, h-1], [int(.24*w), int(.48*h)],
                                         [int(.76*w), int(.48*h)], [w-1, h-1]]), 255)
        markings &= roi

        seed = bgr[int(.86*h):int(.98*h), int(.40*w):int(.60*w)]
        median = np.median(seed.reshape(-1, 3), axis=0) if seed.size else np.array([85, 85, 85])
        distance = np.abs(bgr.astype(np.int16) - median.astype(np.int16)).max(axis=2)
        asphalt = np.uint8((distance < 58) & (hsv[..., 1] < 105) & (hsv[..., 2] < 210)) * 255
        candidates = cv2.morphologyEx((asphalt | markings) & roi, cv2.MORPH_CLOSE, self._close)

        ground_hits = self.rasterize(ground_uv)
        obstacle_hits = cv2.dilate(self.rasterize(obstacle_uv), self._close)
        if obstacle_hits.any():
            candidates[obstacle_hits != 0] = 0
        count, components, stats, _ = cv2.connectedComponentsWithStats(candidates, connectivity=8)
        if count > 1:
            supported = np.bincount(components[ground_hits != 0], minlength=count) >= 2
            near = components[int(.89*h):int(.98*h), int(.42*w):int(.58*w)]
            supported[np.unique(near)] = True
            supported &= stats[:, cv2.CC_STAT_AREA] >= 50
            supported[0] = False
            ground = np.uint8(supported[components]) * 255
        else:
            ground = np.zeros((h, w), np.uint8)
        lane = markings & cv2.dilate(ground, self._close)
        if lane_center is None:
            return ground, lane, np.zeros_like(ground)
        # This masks the ego corridor, not all physically reachable asphalt.
        l = left if left is not None else lane_center - np.array([.115*w, .24*w])
        r = right if right is not None else lane_center + np.array([.115*w, .24*w])
        if np.any(r - l < .05*w):
            return ground, lane, np.zeros_like(ground)
        corridor = np.zeros_like(ground)
        bottom_l, bottom_r = l[1] + .52*(l[1]-l[0]), r[1] + .52*(r[1]-r[0])
        polygon = np.rint([[l[0], .65*h], [r[0], .65*h], [bottom_r, h-1], [bottom_l, h-1]]).astype(np.int32)
        cv2.fillConvexPoly(corridor, polygon, 255)
        return ground, lane, (ground & corridor) & (~obstacle_hits)

    def rasterize(self, uv):
        pixels = np.zeros((self.height, self.width), np.uint8)
        if len(uv):
            x, y = np.rint(uv).astype(np.int32).T
            inside = (x >= 0) & (x < self.width) & (y >= 0) & (y < self.height)
            pixels[y[inside], x[inside]] = 255
        return pixels

    def associate(self, detections, obstacle_points, obstacle_uv):
        out = []
        for box, label, confidence in detections:
            u, v, w, h = box
            if not np.isfinite(box).all() or w <= 0 or h <= 0:
                continue
            # Prefer the interior and a coherent range group to prevent points
            # behind the image detection from dominating its range.
            candidate = ((obstacle_uv[:, 0] >= u + .07*w) & (obstacle_uv[:, 0] <= u + .93*w) &
                         (obstacle_uv[:, 1] >= v + .07*h) & (obstacle_uv[:, 1] <= v + .96*h))
            matches = obstacle_points[candidate]
            pos = None
            if len(matches) >= 2:
                matches = matches[np.argsort(matches[:, 0])]
                ranges = matches[:, 0]
                split = np.flatnonzero(np.diff(ranges) > np.maximum(1.0, ranges[:-1] * .055)) + 1
                for cluster in np.split(matches, split):
                    if len(cluster) >= max(2, int(.07*len(matches))):
                        pos = np.median(cluster[:, :2], axis=0)
                        break
            if pos is None:
                out.append(FusedObject(int(label), float(confidence), tuple(map(float, box)), None, None, None, "rgb"))
            else:
                x, y = map(float, pos)
                out.append(FusedObject(int(label), float(confidence), tuple(map(float, box)), x, y, math.hypot(x, y), "rgb_lidar"))
        return out

    def process(self, bgr, lidar_xyzi, *, run_detection=True, junction_road=False):
        if bgr.shape != (self.height, self.width, 3) or bgr.dtype != np.uint8:
            raise ValueError("Expected calibrated BGR uint8 HxWx3")
        if lidar_xyzi is None:
            lidar_xyzi = np.empty((0, 4), np.float32)
        lidar = np.asarray(lidar_xyzi, dtype=np.float32)
        if lidar.ndim != 2 or lidar.shape[1] != 4:
            raise ValueError("Expected an Nx4 LiDAR XYZ-intensity array")
        xyz = lidar[:, :3]
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        ego = xyz @ self.lidar_mount.T + self.lidar_xyz
        ground_points, height, ground_plane = self.classify_ground(ego,return_plane=True)
        obstacles = (height > .19) & (height < 2.9) & (np.hypot(ego[:, 0], ego[:, 1]) > 2.6)
        uv, visible = self.project(ego)
        visible &= ((uv[:, 0] >= 0) & (uv[:, 0] < self.width) &
                    (uv[:, 1] >= 0) & (uv[:, 1] < self.height))
        detections = self.detector.detect(bgr) if run_detection else []
        owned = visible & obstacles
        objects = self.associate(detections, ego[owned], uv[owned])
        planning_mask = None
        learned_lane_sides = None
        raw_corridor_mask = None
        repaired_pixels = 0
        semantic = corridor = metric_corridor = road_only = None
        if self.segmentation is None:
            lane_center, left, right = self.detector.lanes(bgr)
            ground, lane, drivable = self.classify_image(bgr, lane_center, left, right,
                                                        uv[visible & ground_points], uv[owned])
        else:
            masks = self.segmentation.infer(bgr)
            ground, lane = masks.drivable, masks.lane
            semantic = getattr(masks,"semantic",None)
            fit = self.lane_geometry.fit(lane,ground)
            lane_center = fit.center
            learned_lane_sides = fit.observed_sides
            # Keep lane geometry and ego-corridor separate from obstacle occupancy.
            # Surveyed occupied cells remain hard obstacles in the motion planner.
            planning_mask = np.zeros_like(ground)
            if lane_center is not None:
                h,w = ground.shape
                nominal = np.array([.115*w,.24*w])
                left = fit.left if fit.left is not None else lane_center-nominal
                right = fit.right if fit.right is not None else lane_center+nominal
                if np.all(right-left > .05*w):
                    bottom_l,bottom_r = left[1]+.52*(left[1]-left[0]),right[1]+.52*(right[1]-right[0])
                    polygon = np.rint([[left[0],.65*h],[right[0],.65*h],
                                       [bottom_r,h-1],[bottom_l,h-1]]).astype(np.int32)
                    cv2.fillConvexPoly(planning_mask,polygon,255)
            obstacle_mask = cv2.dilate(self.rasterize(uv[owned]), self._close)
            corridor = planning_mask
            raw_corridor_mask = corridor & ground
            if self.road_refiner is None:
                planning_mask = raw_corridor_mask
            else:
                ground_hits = self.rasterize(uv[visible & ground_points])
                planning_mask, added = self.road_refiner.apply(ground,corridor,ground_hits,obstacle_mask)
                repaired_pixels = int(np.count_nonzero(added))
            drivable = planning_mask & (~obstacle_mask)
        obstacle_cloud = ego[obstacles]
        occupancy = self.occupancy(obstacle_cloud)
        if self.metric_road is not None:
            if semantic is None and corridor is not None:
                semantic = np.where(ground>0,0,255).astype(np.uint8)
            if semantic is not None and corridor is not None:
                sidewalk = np.asarray(semantic==1,np.uint8)
                road_edge = (semantic==0) & (cv2.dilate(sidewalk,self._close)>0)
                positive_height = (height>.10) & (height<.29) & visible
                indices = np.flatnonzero(positive_height)
                cursor = np.rint(uv[indices]).astype(int)
                if len(cursor):
                    inside = (cursor[:,0]>=0)&(cursor[:,0]<self.width)&(cursor[:,1]>=0)&(cursor[:,1]<self.height)
                    ids = indices[inside]
                    coords = cursor[inside]
                    curb_xy = ego[ids[road_edge[coords[:,1],coords[:,0]]],:2]
                else:
                    curb_xy = None
                metric_corridor = self.metric_road.build(self,semantic,None if junction_road else corridor,ego[ground_points,:2],
                    occupancy,self.origin_xy,self.grid_resolution,ground_plane=ground_plane,curb_xy=curb_xy)
                near = metric_corridor.sections[:3]
                if (self.route_recovery and not junction_road
                    and (not near or near[0].x > 6 or min(r.right-r.left for r in near)<2.30)):
                    road_only = self.metric_road.build(self,semantic,None,ego[ground_points,:2],
                        occupancy,self.origin_xy,self.grid_resolution,ground_plane=ground_plane,curb_xy=curb_xy)
        return FusionResult(objects, ground, lane, drivable, lane_center,
                            occupancy, self.origin_xy, self.grid_resolution,
                            self.cluster_surroundings(obstacle_cloud, occupancy, objects),
                            len(ego) >= 32, planning_mask, learned_lane_sides, raw_corridor_mask, repaired_pixels, metric_corridor, road_only)
