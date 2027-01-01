#!/usr/bin/env python3
"""Visible CARLA mixed-traffic runner with frame-matched Talos sensor topics."""
import argparse
from collections import deque
from contextlib import ExitStack
import json
import math
from pathlib import Path
import queue
import struct
import time

import carla
import cv2
import numpy as np
import talos
from fused_perception import Fusion
from mixed_traffic_eval import MixedEvaluator, boxes_for_snapshot

CAMERA_XYZ = (2.6, 0., 1.5)
CAMERA_PITCH = -3.
from rgb_perception import Perception
from talos_carla_rgb import COMMAND, IMAGE, STEP, WIDTH, HEIGHT, publish, receive, topic, scenario_spawn


class FrameMatcher:
    def __init__(self):
        self.rgb = {}
        self.lidar = {}
        self.last = -1
        self.unpaired = 0

    def update(self, images, scans):
        for stream, cache in [(images, self.rgb), (scans, self.lidar)]:
            while True:
                try:
                    packet = stream.get_nowait()
                except queue.Empty:
                    break
                if packet.frame > self.last:
                    cache[packet.frame] = packet
        common = self.rgb.keys() & self.lidar.keys()
        result = None
        if common:
            frame = max(common)
            result = self.rgb[frame], self.lidar[frame]
            self.last = frame
        for cache in (self.rgb, self.lidar):
            while cache:
                oldest = min(cache)
                if oldest > self.last and len(cache) <= 10:
                    break
                self.unpaired += oldest not in common
                del cache[oldest]
        return result


def push_latest(stream, packet):
    try:
        stream.put_nowait(packet)
    except queue.Full:
        try:
            stream.get_nowait()
        except queue.Empty:
            pass
        stream.put_nowait(packet)


def read_sensor(channel, packet):
    publish(channel[0], IMAGE, (packet.frame, packet.timestamp), packet.raw_data)
    sample = receive(channel[1])
    if IMAGE.unpack_from(sample.payload)[0] != packet.frame:
        sample.close()
        raise RuntimeError("Talos returned a stale sensor frame")
    return sample


def new_sensor(world, ego, actors, blueprint, transform, attributes, stream):
    bp = world.get_blueprint_library().find(blueprint)
    for name, value in attributes.items():
        bp.set_attribute(name, str(value))
    sensor = world.spawn_actor(bp, transform, attach_to=ego)
    actors.append(sensor)
    sensor.listen(lambda packet: push_latest(stream, packet))
    return sensor


def mask_overlay(image, result):
    overlay = image.copy()
    overlay[result.drivable_mask > 0] = (70, 150, 65)
    overlay[result.lane_mask > 0] = (30, 230, 220)
    overlay = cv2.addWeighted(image, .75, overlay, .25, 0)
    labels = {0: "person", 1: "bicycle", 2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}
    for obj in result.objects:
        x, y, w, h = map(int, obj.bbox_xywh)
        cv2.rectangle(overlay,(x,y),(x+w,y+h),(255,215,70),2)
        name = labels.get(obj.label,str(obj.label))
        label = name if obj.range_m is None else f"{name} {obj.range_m:.1f}m"
        cv2.putText(overlay,label,(x,max(12,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.45,(255,215,70),1)
    return overlay


def ground_corridor(fusion, result, Corridor):
    if result.metric_corridor is not None:
        return list(result.metric_corridor.sections)
    if result.lane_center is None:
        return []
    xs = np.arange(3.5, 17.1, .5)
    ys = np.linspace(-4., 4., 81)
    grid = np.column_stack((np.repeat(xs,len(ys)),np.tile(ys,len(xs)),np.zeros(len(xs)*len(ys))))
    uv, visible = fusion.project(grid)
    ix = np.rint(np.nan_to_num(uv[:,0],nan=-1)).astype(int)
    iy = np.rint(np.nan_to_num(uv[:,1],nan=-1)).astype(int)
    visible &= (ix >= 0) & (ix < WIDTH) & (iy >= 0) & (iy < HEIGHT)
    free = np.zeros(len(grid),bool)
    mask = result.planning_mask if result.planning_mask is not None else result.drivable_mask
    free[visible] = mask[iy[visible],ix[visible]] != 0
    corridors = []
    for x,row in zip(xs, free.reshape(len(xs),len(ys))):
        indices = np.flatnonzero(row)
        if indices.size >= 9:
            components = np.split(indices, np.flatnonzero(np.diff(indices) > 3) + 1)
            main = max(components,key=len)
            if len(main) >= 9:
                corridors.append(Corridor(float(x),float(ys[main[0]]),float(ys[main[-1]])))
    return corridors


def trim_near_sampling_fringe(corridors):
    # The first visible scanline can be clipped at the image floor even
    # with two valid lane boundaries. Only shift one band into two
    # consecutive confirmed wide bands; the planner always checks LiDAR
    # occupancy along the prefix.
    if (len(corridors)>=3 and corridors[0].x<=6.
        and 0<corridors[1].x-corridors[0].x<=.51
        and 0<corridors[2].x-corridors[1].x<=.51
        and corridors[0].right-corridors[0].left<2.30
        and all(s.right-s.left>=2.30 for s in corridors[1:3])):
        return corridors[1:]
    return corridors


def compute_control(motion, fusion, frame, source_time, speed, ego_delta, tracker=None, route=None, junction=False):
    from motion_stack import Corridor, Observation
    objects = [Observation(float(o.x),float(o.y),str(o.label),float(o.confidence),
                           0.45 if o.label in (0,1,3) else 1.05)
               for o in frame.objects if o.x is not None and o.y is not None]
    corridors = ground_corridor(fusion,frame,Corridor)
    recovery = route is not None and frame.road_only_corridor is not None
    if recovery:
        corridors=list(frame.road_only_corridor.sections)
    if (junction or recovery) and route is not None:
        from route_bounds import constrained_bounds
        corridors = [Corridor(section.x,*constrained_bounds(section.left,section.right,
                              float(np.interp(section.x,route[:,0],route[:,1]))))
                     for section in corridors if section.x <= route[-1,0]+1.]
    tracking = {"external_tracks":tracker.update(source_time,frame.objects,ego_delta)} if tracker else {}
    if route is not None:
        tracking["route"] = route
    if route is not None:
        corridors=trim_near_sampling_fringe(corridors)
    if recovery:
        tracking["speed_cap"] = 1.35
    move = motion.step(source_time,speed,objects,corridors,occupancy=frame.occupancy.T,
                       grid_origin=frame.origin_xy,grid_resolution=frame.grid_resolution,
                       ego_delta=ego_delta,**tracking)
    iy,ix = np.nonzero(frame.occupancy)
    gx = frame.origin_xy[0] + (ix + .5)*frame.grid_resolution
    gy = frame.origin_xy[1] + (iy + .5)*frame.grid_resolution
    near = gx[(gx>0)&(np.abs(gy)<1.4)]
    stats = dict(route_recovery=recovery,yield_ids=getattr(motion,"yield_ids",()),nearest_center_occupancy=float(near.min()) if len(near) else None,
                 unclassified_lidar_clusters=len(frame.lidar_objects),
                 horizon_m=float(move.path[-1][0]) if move.path else 0.,
                 tracks=len(move.tracks), path_points=len(move.path), status=str(move.status),
                 labels=sorted({int(o.label) for o in frame.objects}),
                 fused_labels=sorted({int(o.label) for o in frame.objects if o.x is not None}),
                 road_pixels=int(np.count_nonzero(frame.ground_mask)),
                 learned_lane_sides=frame.learned_lane_sides,
                 repaired_pixels=frame.repaired_pixels,
                 lane_pixels=int(np.count_nonzero(frame.lane_mask)),
                 drivable_pixels=int(np.count_nonzero(frame.drivable_mask)),
                 occupied_cells=int(np.count_nonzero(frame.occupancy)),
                 metric_repaired_cells=int(np.count_nonzero(frame.metric_corridor.repaired)) if frame.metric_corridor else 0,
                 metric_unknown_cells=int(np.count_nonzero(frame.metric_corridor.unknown)) if frame.metric_corridor else 0,
                 corridor_sections=len(corridors), corridor_near=[(c.x,c.left,c.right) for c in corridors[:4]],
                 predicted_tracks=sum(bool(t.predicted) for t in move.tracks),
                 track_states=[dict(id=t.id,label=t.label,x=float(t.x),y=float(t.y),vx=float(t.vx),vy=float(t.vy)) for t in move.tracks])
    if hasattr(motion,"planner") and hasattr(motion.planner,"last_diagnostics"):
        stats["astar"] = motion.planner.last_diagnostics
    return float(move.steer),float(move.throttle),float(move.brake),float(move.target_speed),stats,move.tracks


def run(args):
    from mixed_traffic import MixedTraffic
    if args.tracker == "ocsort" and args.motion != "lattice":
        raise ValueError("OC-SORT requires --motion lattice")
    tracker = None
    if args.tracker == "ocsort":
        from ocsort_adapter import MetricOcSort
        tracker = MetricOcSort(WIDTH,HEIGHT,min(.30,args.det_confidence))
    from motion_stack import MotionStack

    client = carla.Client("127.0.0.1", args.port)
    client.set_timeout(10.0)
    if client.get_server_version() != "1.0":
        raise RuntimeError("Expected CARLA server 1.0")
    world = client.get_world()
    initial = world.get_settings()
    if initial.synchronous_mode:
        raise RuntimeError("A synchronous CARLA client already owns the clock")
    original_view = world.get_spectator().get_transform()
    lap = None
    navigator = None
    if args.lap_mission:
        from carla_lap_score import LapScore
        lap = LapScore(args.lap_mission)
        if args.route_guidance:
            from carla_route_navigation import RouteNavigator
            mission = json.loads(args.lap_mission.read_text())
            navigator = RouteNavigator(mission["checkpoints"],mission["georeference"],
                                       junction_lookahead=11 if args.traffic_profile=="dynamic-lap" else 8)
        if lap.map != world.get_map().name:
            raise ValueError("Lap mission map differs from current CARLA map")
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = STEP
    settings.no_rendering_mode = False
    world.apply_settings(settings)
    actors, collisions, trace = [], [], []
    traffic = None
    images, scans = queue.Queue(maxsize=16), queue.Queue(maxsize=16)
    matcher = FrameMatcher()
    semantic = queue.Queue(maxsize=16)
    gnss_queue,imu_queue = queue.Queue(maxsize=16),queue.Queue(maxsize=16)
    latest_gnss=latest_imu=None
    semantic_frames = {}
    mask_scoring = []
    corpus_frames = 0
    if args.corpus:
        if not args.score_road_mask:
            raise ValueError("--corpus requires --score-road-mask")
        args.corpus.mkdir(parents=True,exist_ok=True)
    preview = None
    best_preview = None
    best_score = -1
    repair_preview = None
    best_repair = 0
    perception_times = deque(maxlen=2000)
    pair_count = 0
    recorder = None
    live_trace = None
    recording_report = None
    spectator_stream=queue.Queue(maxsize=8)
    last_spectator=None
    interventions=[]
    last_progress_step=0
    stalled=False
    visited_checkpoint=lap.next if lap else 0
    last_sent=None
    detector = None
    segmentation = None
    try:
        if args.begin_checkpoint is not None:
            if lap is None or navigator is None or not 0 < args.begin_checkpoint < len(lap.points)-10:
                raise ValueError("A partial diagnostic start requires a valid mission and route guidance")
            checkpoint=lap.points[args.begin_checkpoint]
            loc=carla.Location(x=checkpoint["x"],y=checkpoint["y"])
            start=world.get_map().get_waypoint(loc).transform
            start.location.z+=.6
            navigator.index=lap.next=args.begin_checkpoint
        elif args.spawn_index is None:
            start, _ = scenario_spawn(world, "avoid")
        else:
            start = world.get_map().get_spawn_points()[args.spawn_index]
        ego_bp=world.get_blueprint_library().find("vehicle.tesla.model3")
        if ego_bp.has_attribute("role_name"):
            ego_bp.set_attribute("role_name","talos_ego")
        ego=world.spawn_actor(ego_bp,start)
        actors.append(ego)
        ego.apply_control(carla.VehicleControl(brake=1))
        # The first snapshot after spawn makes get_transform reflect the requested pose.
        world.tick()
        if args.traffic_profile=="dynamic-lap":
            if not args.lap_mission or not args.route_guidance:
                raise ValueError("dynamic-lap requires an ordered mission and route guidance")
            from lap_dynamic_traffic import LapDynamicTraffic
            traffic=LapDynamicTraffic(world,ego,args.lap_mission,seed=args.seed)
        else:
            traffic = MixedTraffic(world, ego, seed=args.seed,profile=args.traffic_profile)
        traffic.spawn()
        if args.detector == "rfdetr-medium":
            from rfdetr_medium_runtime import RfDetrMedium
            detector = RfDetrMedium(args.model,args.det_confidence)
        else:
            detector = Perception(args.model)
        if args.segmentation_engine:
            if args.road_candidate:
                from road_candidate_fusion import SemanticRoadAndLane
                options = json.loads(args.road_candidate_options)
                segmentation = SemanticRoadAndLane(args.segmentation_engine,args.road_candidate,options)
            else:
                from road_segmentation import RoadSegmentation
                segmentation = RoadSegmentation(args.segmentation_engine)
        elif args.road_candidate:
            raise ValueError("--road-candidate requires --segmentation-engine for the lane head")
        fusion = Fusion(detector, WIDTH, HEIGHT, camera_xyz=CAMERA_XYZ,
                        camera_pitch_deg=CAMERA_PITCH,segmentation=segmentation,repair_road=args.repair_road_mask,metric_road=args.metric_road,route_recovery=bool(navigator))
        evaluator = MixedEvaluator(WIDTH,HEIGHT,fusion.focal)
        truth_frames = {}
        if args.motion == "lattice":
            from deploy_motion import DeployMotion
            motion = DeployMotion(max_speed=2.4)
        else:
            motion = MotionStack(max_speed=2.4, near_corridor_limit=6.0)
        new_sensor(world, ego, actors, "sensor.camera.rgb",
                   carla.Transform(carla.Location(*CAMERA_XYZ), carla.Rotation(pitch=CAMERA_PITCH)),
                   {"image_size_x": WIDTH, "image_size_y": HEIGHT, "fov": 80}, images)
        if args.video:
            from lap_recording import LapRecording
            recorder=LapRecording(args.video,fps=10)
            new_sensor(world,ego,actors,"sensor.camera.rgb",
                       carla.Transform(carla.Location(x=-8.,z=4.8),carla.Rotation(pitch=-15.)),
                       {"image_size_x":640,"image_size_y":360,"fov":85,"sensor_tick":.1},spectator_stream)
        if navigator:
            new_sensor(world,ego,actors,"sensor.other.gnss",carla.Transform(),{},gnss_queue)
            new_sensor(world,ego,actors,"sensor.other.imu",carla.Transform(),{},imu_queue)
        if args.score_road_mask:
            new_sensor(world,ego,actors,"sensor.camera.semantic_segmentation",
                       carla.Transform(carla.Location(*CAMERA_XYZ),carla.Rotation(pitch=CAMERA_PITCH)),
                       {"image_size_x":WIDTH,"image_size_y":HEIGHT,"fov":80},semantic)
        new_sensor(world, ego, actors, "sensor.lidar.ray_cast",
                   carla.Transform(carla.Location(z=2.2)),
                   {"channels": args.lidar_channels, "range": 50, "rotation_frequency": 20,
                    "points_per_second": args.lidar_pps, "upper_fov": 12, "lower_fov": -28}, scans)
        collision = world.spawn_actor(world.get_blueprint_library().find("sensor.other.collision"),
                                      carla.Transform(), attach_to=ego)
        actors.append(collision)
        collision.listen(lambda event: collisions.append(event.frame))
        ego.apply_control(carla.VehicleControl(brake=1))
        if args.video:
            live_trace=args.output.with_suffix(".live.ndjson").open("w",buffering=1)
        prefix = f"/talos_mixed_{time.monotonic_ns()}"
        with ExitStack() as stack:
            io = stack.enter_context(talos.Node("mixed_adapter"))
            worker = stack.enter_context(talos.Node("mixed_perception_control"))
            camera = topic(stack, io, worker, prefix + "/rgb", "demo.RgbBGRA.v1", talos.QOS_SENSOR)
            lidar = topic(stack, io, worker, prefix + "/lidar", "demo.LidarXYZI.v1", talos.QOS_SENSOR)
            controls = topic(stack, worker, io, prefix + "/control", "demo.VehicleControl.v1", talos.QOS_COMMAND)
            started = time.monotonic()
            prior, latest = None, None
            previous_source, previous_steer, last_control = None, 0., None
            for step in range(args.ticks):
                traffic.update(step)
                transform = ego.get_transform()
                follow = transform.location - transform.get_forward_vector() * 11
                follow.z += 5
                world.get_spectator().set_transform(carla.Transform(
                    follow, carla.Rotation(pitch=-18, yaw=transform.rotation.yaw)))
                if args.watch:
                    delay = started + step * STEP - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                tick_started=time.perf_counter()
                tick = world.tick()
                sim_tick_ms=1000*(time.perf_counter()-tick_started)
                snapshot = world.get_snapshot()
                transform = snapshot.find(ego.id).get_transform()
                if last_sent is not None:
                    actual=ego.get_control()
                    observed=(actual.throttle,actual.steer,actual.brake)
                    if actual.reverse or actual.manual_gear_shift or actual.hand_brake or max(abs(a-b) for a,b in zip(observed,last_sent))>.025:
                        interventions.append(dict(tick=tick,expected=last_sent,observed=observed))
                if recorder:
                    while True:
                        try:
                            last_spectator=spectator_stream.get_nowait()
                        except queue.Empty:
                            break
                truth_frames[tick]=boxes_for_snapshot(snapshot,traffic.actors)
                for old_tick in list(truth_frames):
                    if old_tick < tick-12:
                        del truth_frames[old_tick]
                velocity = ego.get_velocity()
                speed = math.hypot(velocity.x,velocity.y)
                route,junction=None,False
                if navigator:
                    for stream in (gnss_queue,imu_queue):
                        while True:
                            try:
                                event=stream.get_nowait()
                            except queue.Empty:
                                break
                            if stream is gnss_queue:
                                latest_gnss=event
                            else:
                                latest_imu=event
                    if (latest_gnss is not None and latest_imu is not None
                        and max(tick-latest_gnss.frame,tick-latest_imu.frame)<=4):
                        route,junction=navigator.project(latest_gnss.latitude,latest_gnss.longitude,latest_imu.compass)
                pair = matcher.update(images, scans)
                if args.score_road_mask:
                    while True:
                        try:
                            truth_image = semantic.get_nowait()
                        except queue.Empty:
                            break
                        semantic_frames[truth_image.frame] = truth_image
                    semantic_frames = {f:i for f,i in semantic_frames.items() if f>=tick-12}
                sensor_ipc_ms=None
                planning_ms=None
                if pair:
                    ipc_started=time.perf_counter()
                    rgb_packet, scan_packet = pair
                    rgb_sample = read_sensor(camera, rgb_packet)
                    try:
                        lidar_sample = read_sensor(lidar, scan_packet)
                        sensor_ipc_ms=1000*(time.perf_counter()-ipc_started)
                        try:
                            bgra = np.frombuffer(rgb_sample.payload, np.uint8, offset=IMAGE.size)
                            bgr = cv2.cvtColor(bgra.reshape(HEIGHT, WIDTH, 4), cv2.COLOR_BGRA2BGR)
                            points = np.frombuffer(lidar_sample.payload, "<f4", offset=IMAGE.size).reshape(-1, 4)
                            began = time.monotonic()
                            prior = fusion.process(bgr, points, junction_road=junction and route is not None)
                            latest = tick, rgb_packet.frame, rgb_packet.timestamp
                            pair_count += 1
                            perception_times.append(1000 * (time.monotonic() - began))
                            preview = mask_overlay(bgr, prior)
                            if prior.repaired_pixels > best_repair:
                                best_repair = prior.repaired_pixels
                                raw, patched = bgr.copy(), bgr.copy()
                                raw[prior.raw_corridor_mask != 0] = (65,185,75)
                                patched[prior.planning_mask != 0] = (65,185,75)
                                new = (prior.planning_mask != 0) & (prior.raw_corridor_mask == 0)
                                patched[new] = (30,175,255)
                                panels = [cv2.addWeighted(bgr,.57,img,.43,0) for img in (raw,patched)]
                                for img,text in zip(panels,("Original corridor","Repaired corridor | orange = new")):
                                    cv2.putText(img,text,(12,26),cv2.FONT_HERSHEY_SIMPLEX,.55,(255,255,255),2)
                                repair_preview = np.hstack(panels)
                            score = 4*len({o.label for o in prior.objects}) + len(prior.objects)
                            if score > best_score:
                                best_score, best_preview = score, preview.copy()
                            # Semantic truth is used only for scoring; no result is
                            # passed to the controller, planner, or sensor fusion.
                            if rgb_packet.frame in semantic_frames and prior.raw_corridor_mask is not None:
                                image = semantic_frames[rgb_packet.frame]
                                label = np.frombuffer(image.raw_data,np.uint8).reshape(HEIGHT,WIDTH,4)[...,2]
                                gt = (label==int(carla.CityObjectLabel.Roads)) | (label==int(carla.CityObjectLabel.RoadLines))
                                added = (prior.planning_mask>0)&(prior.raw_corridor_mask==0)
                                raw_road = prior.raw_corridor_mask>0
                                mask_scoring.append(dict(added=int(added.sum()),
                                     added_on_road=int((added & gt).sum()),
                                     original_on_road=int((raw_road & gt).sum()),original=int(raw_road.sum())))
                                if args.corpus and len(mask_scoring) % args.corpus_stride == 0:
                                    np.savez_compressed(args.corpus/f"frame-{corpus_frames:04d}.npz",
                                          bgr=bgr, semantic=label, lidar=points,
                                          step=step,sim_frame=rgb_packet.frame,
                                          road_ids=np.array([int(carla.CityObjectLabel.Roads),int(carla.CityObjectLabel.RoadLines)]),
                                          sidewalk_id=int(carla.CityObjectLabel.Sidewalks))
                                    corpus_frames += 1
                            del bgra, points
                        finally:
                            lidar_sample.close()
                    finally:
                        rgb_sample.close()
                fresh = latest is not None and prior.lidar_valid and 0 <= tick - latest[1] <= 6 and (navigator is None or route is not None)
                steer, throttle, brake, target = 0., 0., 1., 0.
                stats = {}
                if fresh and pair:
                    delta = max(0.,latest[2]-previous_source) if previous_source is not None else 0.
                    dx = speed * delta
                    yaw = dx * math.tan(previous_steer * .55) / 2.875
                    plan_started=time.perf_counter()
                    last_control = compute_control(motion,fusion,prior,latest[2],speed,(dx,0.,yaw),tracker,route,junction)
                    planning_ms=1000*(time.perf_counter()-plan_started)
                    previous_source = latest[2]
                if fresh and last_control:
                    steer, throttle, brake, target, stats, active_tracks = last_control
                previous_steer = steer
                control_ipc_started=time.perf_counter()
                publish(controls[0], COMMAND, (tick, throttle, steer, brake, target))
                command = receive(controls[1])
                control_ipc_ms=1000*(time.perf_counter()-control_ipc_started)
                try:
                    seq, t, s, b, target_speed = COMMAND.unpack_from(command.payload)
                finally:
                    command.close()
                if seq != tick or not all(math.isfinite(n) for n in (t, s, b, target_speed)):
                    raise RuntimeError("Invalid control command")
                ego.apply_control(carla.VehicleControl(throttle=t, steer=s, brake=b))
                last_sent=(t,s,b)
                actors_for_score=[]
                if args.traffic_profile=="dynamic-lap":
                    from carla_dynamic_clearance import actor_samples
                    actors_for_score=actor_samples(snapshot,ego,traffic.actors)
                if recorder and preview is not None and last_spectator is not None and step%2==0:
                    chase = np.frombuffer(last_spectator.raw_data,np.uint8).reshape(last_spectator.height,last_spectator.width,4)
                    chase = cv2.cvtColor(chase,cv2.COLOR_BGRA2BGR)
                    recorder.write(chase,preview,dict(sim_s=round(step*STEP,1),speed_mps=round(speed,2),
                                   target_mps=round(target_speed,2),status=stats.get("status","waiting"),
                                   tracks=stats.get("tracks",0),checkpoint=lap.next if lap else 0,
                                   collisions=len(collisions)))
                if lap:
                    lap.update(transform.location.x,transform.location.y,transform.rotation.yaw)
                    if lap.next>visited_checkpoint:
                        visited_checkpoint=lap.next
                        last_progress_step=step
                    stalled=bool(args.stall_after and (step-last_progress_step)*STEP>=args.stall_after)
                    if step % 400 == 399:
                        print(f"lap progress: {lap.progress_m:.1f}/{lap.total:.1f} m, "
                              f"{lap.next}/{len(lap.points)} checkpoints",flush=True)
                if fresh and pair and latest[1] in truth_frames:
                    evaluator.update(rgb_packet.transform,truth_frames[latest[1]],prior.objects,active_tracks)
                trace.append(dict(tick=tick, simulation_time=step*STEP, speed=speed,
                                  sensor_frame=latest[1] if latest else None, fresh=fresh,
                                  throttle=t, steer=s, brake=b, target_speed=target_speed,
                                  route_index=navigator.index if navigator else None, route_available=route is not None,
                                  junction_intent=junction, actors=actors_for_score,
                                  sim_tick_ms=sim_tick_ms,sensor_ipc_ms=sensor_ipc_ms,
                                  control_ipc_ms=control_ipc_ms,planning_ms=planning_ms,
                                  work_after_tick_ms=1000*(time.perf_counter()-tick_started)-sim_tick_ms,
                                  ego_x=transform.location.x,ego_y=transform.location.y, **stats))
                if live_trace is not None and step%20==0:
                    live_trace.write(json.dumps(dict(row=trace[-1],checkpoints=lap.next if lap else None,
                                events=traffic.events,collisions=len(collisions)))+"\n")
                if preview is not None and args.watch:
                    cv2.imshow("Talos RGB and LiDAR", preview)
                    cv2.waitKey(1)
                if stalled or collisions or interventions or (lap and lap.next==len(lap.points)):
                    break
            elapsed = time.monotonic() - started
        if recorder:
            recording_report=recorder.close()
            recorder=None
        report = dict(detector=args.detector, tracker=args.tracker, motion=args.motion,
                      segmentation=getattr(segmentation,"name","YOLOP TensorRT") if segmentation else "classical",
                      metric_road=args.metric_road, lap=lap.report(collisions,len(interventions)) if lap else None,
                      intervention_log=interventions, recording=recording_report,
                      stopped_for_no_progress=stalled,
                      scenario_events=traffic.events if args.traffic_profile=="dynamic-lap" else [],
                      spawn_index=args.spawn_index, traffic_profile=args.traffic_profile, detection_threshold=args.det_confidence,
                      lidar_channels=args.lidar_channels,lidar_points_per_second=args.lidar_pps,
                      corpus_frames=corpus_frames,
                      repair_road_mask=args.repair_road_mask, frames_repaired=sum(r.get("repaired_pixels",0)>0 for r in trace),
                      road_mask_score=dict(frames=len(mask_scoring), **{
                         key:sum(row[key] for row in mask_scoring)
                         for key in ("added","added_on_road","original_on_road","original")}), map=world.get_map().name, ticks=len(trace), scenario_truth=traffic.truth(),
                      sensor_pairs=pair_count, unpaired=matcher.unpaired,
                      vulnerable_road_users=evaluator.report(),
                      distance_m=sum(r["speed"]*STEP for r in trace),
                      planned_ticks=sum(r.get("path_points",0)>0 for r in trace),
                      positive_throttle_ticks=sum(r["throttle"]>.01 for r in trace),
                      collisions=collisions, peak_speed=max((r["speed"] for r in trace),default=0),
                      ticks_per_second=len(trace)/max(elapsed,.001),
                      fusion_p95_ms=float(np.percentile(perception_times,95)) if perception_times else None)
        if args.begin_checkpoint is not None:
            report["lap"]["partial_start_checkpoint"]=args.begin_checkpoint
            report["lap"]["complete"]=False
        args.output.write_text(json.dumps(dict(summary=report, trace=trace), indent=2))
        if preview is not None:
            cv2.imwrite(str(args.output.with_suffix(".png")), best_preview)
        if repair_preview is not None:
            cv2.imwrite(str(args.output.with_name(args.output.stem+"-repair.png")),repair_preview)
        console={k:v for k,v in report.items() if k!="recording"}
        if recording_report:
            console["video"]=recording_report["video"]
        print(json.dumps(console, indent=2), flush=True)
        return int(bool(collisions or interventions or stalled) or not perception_times
                   or (lap is not None and args.begin_checkpoint is None and not report["lap"]["complete"]))
    finally:
        if live_trace is not None:
            live_trace.close()
        if recorder:
            recorder.close()
        cv2.destroyAllWindows()
        for actor in reversed(actors):
            if isinstance(actor, carla.Sensor):
                actor.stop()
            actor.destroy()
        if traffic is not None:
            traffic.cleanup()
        if segmentation is not None:
            segmentation.close()
        if detector is not None and hasattr(detector.net, "close"):
            detector.net.close()
        world.get_spectator().set_transform(original_view)
        world.apply_settings(initial)


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", type=int, default=2000)
    p.add_argument("--lidar-channels",type=int,default=32)
    p.add_argument("--lidar-pps",type=int,default=100000)
    p.add_argument("--spawn-index",type=int)
    p.add_argument("--traffic-profile",choices=("baseline","vru","lap","dynamic-lap"),default="baseline")
    p.add_argument("--det-confidence",type=float,default=.35)
    p.add_argument("--seed", type=int, default=13)
    p.add_argument("--detector",choices=("yolov5n","rfdetr-medium"),default="yolov5n")
    p.add_argument("--tracker",choices=("baseline","ocsort"),default="baseline")
    p.add_argument("--corpus",type=Path)
    p.add_argument("--corpus-stride",type=int,default=12)
    p.add_argument("--score-road-mask",action="store_true")
    p.add_argument("--repair-road-mask",action="store_true")
    p.add_argument("--video",type=Path)
    p.add_argument("--begin-checkpoint",type=int)
    p.add_argument("--route-guidance",action="store_true")
    p.add_argument("--lap-mission",type=Path)
    p.add_argument("--road-candidate")
    p.add_argument("--road-candidate-options",default="{}")
    p.add_argument("--metric-road",action="store_true")
    p.add_argument("--segmentation-engine",type=Path)
    p.add_argument("--motion", choices=("baseline","lattice"), default="baseline")
    p.add_argument("--stall-after",type=float,default=0.)
    p.add_argument("--ticks", type=int, default=360)
    p.add_argument("--watch", action="store_true")
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--output", type=Path, required=True)
    raise SystemExit(run(p.parse_args()))
