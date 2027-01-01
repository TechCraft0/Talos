#!/usr/bin/env python3
"""CARLA 1.0 RGB perception and Talos command-feedback demonstration."""
import argparse
from contextlib import ExitStack
import json
import math
from pathlib import Path
import queue
import struct
import time

import carla
import cv2
from rgb_perception import Perception
import numpy as np
import talos

IMAGE = struct.Struct("<Qd")
COMMAND = struct.Struct("<Qffff")
WIDTH, HEIGHT = 640, 360
STEP = 0.05


def topic(stack, writer, reader, name, schema, qos):
    pub = stack.enter_context(talos.Publisher(writer, name, schema, talos.fnv1a(schema), qos))
    sub = stack.enter_context(talos.Subscriber(reader, name, qos=qos))
    return pub, sub


def publish(pub, header, values, body=b""):
    sample = pub.loan(header.size + len(body))
    try:
        header.pack_into(sample.payload, 0, *values)
        sample.payload[header.size:] = body
        pub.commit(sample)
    finally:
        sample.close()


def receive(sub):
    sample = sub.take(100)
    if sample is None:
        raise RuntimeError("Talos subscriber did not receive a published frame")
    return sample


def scenario_spawn(world, scenario):
    road = world.get_map()
    for spawn in road.get_spawn_points():
        wp = road.get_waypoint(spawn.location)
        path = wp.next(17 if scenario in ("follow", "traffic") else 22)
        if len(path) != 1 or wp.is_junction or path[0].is_junction:
            continue
        end = path[0].transform
        yaw = (end.rotation.yaw - spawn.rotation.yaw + 180) % 360 - 180
        if scenario == "turn" and 24 < abs(yaw) < 72:
            return spawn, None
        if scenario != "turn" and abs(yaw) < 2 and end.location.distance(spawn.location) > (16 if scenario in ("follow", "traffic") else 21):
            return spawn, carla.Transform(end.location + carla.Location(z=0.4), end.rotation)
    raise RuntimeError("No straight 22 m stretch found")


def run(args):
    perception = Perception(args.model)
    client = carla.Client(args.host, args.port)
    client.set_timeout(10)
    world = client.get_world()
    previous = world.get_settings()
    if previous.synchronous_mode:
        raise RuntimeError("CARLA already has a synchronous tick owner")
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = STEP
    settings.no_rendering_mode = False
    world.apply_settings(settings)
    spectator = world.get_spectator() if args.watch else None
    previous_view = spectator.get_transform() if spectator else None
    actors = []
    frames = queue.Queue(maxsize=8)
    rows = []
    preview = None
    inference_times = []
    try:
        start, obstacle = scenario_spawn(world, args.scenario)
        library = world.get_blueprint_library()
        vehicle = library.find("vehicle.tesla.model3")
        ego = world.spawn_actor(vehicle, start)
        actors.append(ego)
        lead = None
        if obstacle:
            lead = world.spawn_actor(vehicle, obstacle)
            actors.append(lead)
            lead.apply_control(carla.VehicleControl(brake=1, hand_brake=True))
        if args.scenario in ("follow", "traffic"):
            lead.apply_control(carla.VehicleControl())
            lead.enable_constant_velocity(carla.Vector3D(2.1, 0, 0))
        if args.scenario == "traffic":
            road = world.get_map()
            left = road.get_waypoint(start.location).get_left_lane()
            if left and left.lane_type == carla.LaneType.Driving:
                adjacent = left.next(12)
                if adjacent:
                    tr = adjacent[0].transform
                    tr.location.z += .45
                    npc = world.try_spawn_actor(vehicle, tr)
                    if npc:
                        actors.append(npc)
                        npc.enable_constant_velocity(carla.Vector3D(3.4, 0, 0))
        bp = library.find("sensor.camera.rgb")
        for key, value in {"image_size_x": WIDTH, "image_size_y": HEIGHT, "fov": 80}.items():
            bp.set_attribute(key, str(value))
        camera = world.spawn_actor(bp, carla.Transform(carla.Location(x=2.6, z=1.50), carla.Rotation(pitch=-3)), attach_to=ego)
        actors.append(camera)
        contact = []
        collision = world.spawn_actor(library.find("sensor.other.collision"), carla.Transform(), attach_to=ego)
        actors.append(collision)
        collision.listen(lambda event: contact.append(event.frame))

        def on_image(image):
            try:
                frames.put_nowait(image)
            except queue.Full:
                pass

        ego.apply_control(carla.VehicleControl(brake=1))
        camera.listen(on_image)
        for _ in range(12):
            world.tick()
        prefix = "/carla_demo_" + str(time.monotonic_ns())
        with ExitStack() as stack:
            sim = stack.enter_context(talos.Node("carla_adapter"))
            controller = stack.enter_context(talos.Node("depth_controller"))
            images = topic(stack, sim, controller, prefix + "/rgb", "demo.RgbBGRA.v1", talos.QOS_SENSOR)
            controls = topic(stack, controller, sim, prefix + "/control", "demo.VehicleControl.v1", talos.QOS_COMMAND)
            evaluation_map = world.get_map()
            origin_yaw = ego.get_transform().rotation.yaw
            detections = []
            usable_frames = 0
            detected_frames = 0
            followed_ticks = 0
            stopped = 0
            start_time = time.monotonic()
            stopped = 0
            seen = None
            tracked_range = None
            tracked_time = None
            closing = 0.
            for step in range(args.ticks):
                if args.scenario == "traffic" and step == 80:
                    lead.disable_constant_velocity()
                    lead.apply_control(carla.VehicleControl(brake=.55))
                if spectator:
                    view = ego.get_transform()
                    behind = view.location - view.get_forward_vector() * 9.0
                    behind.z += 4.0
                    spectator.set_transform(carla.Transform(
                        behind, carla.Rotation(pitch=-17.0, yaw=view.rotation.yaw)
                    ))
                    delay = start_time + len(rows) * STEP - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                tick = world.tick()
                newest = None
                while True:
                    try:
                        newest = frames.get_nowait()
                    except queue.Empty:
                        break
                speed = ego.get_velocity().length()
                distance = None
                if newest is not None:
                    publish(images[0], IMAGE, (newest.frame, newest.timestamp), newest.raw_data)
                    sample = receive(images[1])
                    try:
                        frame, source_time = IMAGE.unpack_from(sample.payload)
                        pixels = np.frombuffer(sample.payload, dtype=np.uint8, offset=IMAGE.size)
                        rgb = cv2.cvtColor(pixels.reshape(HEIGHT, WIDTH, 4), cv2.COLOR_BGRA2BGR)
                        lane, left, right = perception.lanes(rgb)
                        if usable_frames % 2 == 0:
                            began = time.monotonic()
                            detections = perception.detect(rgb)
                            inference_times.append(1000 * (time.monotonic() - began))
                        usable_frames += 1
                        detected_frames += bool(detections)
                        focal = WIDTH / (2 * math.tan(math.radians(40)))
                        ranges = []
                        for (x, y, w, h), label, confidence in detections:
                            alpha = np.clip(((y+h)/HEIGHT - .65) / .23, 0, 1)
                            center = (WIDTH / 2 if lane is None else lane[0]*(1-alpha)+lane[1]*alpha)
                            if abs(x+w/2-center) < .15*WIDTH and y+h > .49*HEIGHT:
                                ranges.append(focal * {0:.55,1:.7,2:1.8,3:.8,5:2.5,7:2.5}[label] / max(w,1))
                            cv2.rectangle(rgb,(int(x),int(y)),(int(x+w),int(y+h)),(0,220,255),2)
                            cv2.putText(rgb,f"COCO {label} {confidence:.2f}",(int(x),int(y)-4),
                                        cv2.FONT_HERSHEY_SIMPLEX,.46,(0,220,255),1)
                        distance = min(ranges, default=None)
                        for edge in (left,right):
                            if edge is not None:
                                cv2.line(rgb,(int(edge[0]),int(.65*HEIGHT)),(int(edge[1]),int(.88*HEIGHT)),(90,220,90),2)
                        if lane is not None:
                            cv2.line(rgb,(int(lane[0]),int(.65*HEIGHT)),(int(lane[1]),int(.88*HEIGHT)),(0,70,255),2)
                        if preview is None or distance is not None or args.scenario == "turn":
                            preview = rgb
                        if args.watch:
                            cv2.imshow("Talos RGB perception", rgb)
                            cv2.waitKey(1)
                        del pixels
                    finally:
                        sample.close()
                    seen = (frame, source_time, distance, lane)
                fresh = seen is not None and 0 <= tick - seen[0] <= 6 and seen[3] is not None
                distance = seen[2] if fresh else None
                target_speed = (2.7 if args.scenario == "turn" else 3.6) if fresh else 0.0
                if distance is not None:
                    source = seen[1]
                    if tracked_time is None or source - tracked_time > .35:
                        tracked_range, closing = distance, 0.
                    elif source > tracked_time:
                        delta = source - tracked_time
                        estimate = .45 * distance + .55 * tracked_range
                        closing = .80 * closing + .20 * float(np.clip((tracked_range-estimate)/delta,-6,6))
                        tracked_range = estimate
                    tracked_time = source
                    predicted = min(distance, tracked_range) - max(closing, 0.) * .65
                    target_speed = min(target_speed, max(0., (predicted-6.5)*.65))
                else:
                    predicted = None
                steer = 0.0
                if fresh:
                    far, near = seen[3]
                    steer = float(np.clip((far-WIDTH/2)/WIDTH*1.65 +(far-near)/WIDTH*.55,-.45,.45))
                throttle = min(0.45, max(0.0, (target_speed - speed) * 0.32))
                brake = 1.0 if not fresh or target_speed < 0.12 else min(0.8, max(0.0, (speed - target_speed) * 0.4))
                publish(controls[0], COMMAND, (tick, throttle, steer, brake, target_speed))
                command = receive(controls[1])
                try:
                    command_tick, throttle, steer, brake, target_speed = COMMAND.unpack_from(command.payload)
                finally:
                    command.close()
                if command_tick != tick:
                    raise RuntimeError("Stale vehicle control command")
                ego.apply_control(carla.VehicleControl(throttle=throttle, steer=steer, brake=brake))
                yaw_delta = (ego.get_transform().rotation.yaw-origin_yaw+180)%360-180
                gap = ego.get_location().distance(lead.get_location()) if lead else None
                lane_reference = evaluation_map.get_waypoint(ego.get_location())
                lane_error = math.hypot(ego.get_location().x-lane_reference.transform.location.x,
                                        ego.get_location().y-lane_reference.transform.location.y)
                rows.append(dict(tick=tick, sensor_frame=seen[0] if seen else None,
                                 rgb_range_m=distance, predicted_range_m=predicted, closing_mps=closing if distance is not None else None, lane_valid=fresh, steer=steer,
                                 speed_mps=speed, brake=brake, actor_gap_m=gap, yaw_delta_deg=yaw_delta, lane_error_m=lane_error))
                stopped = stopped + 1 if fresh and distance is not None and distance < 9 and speed < .12 else 0
                followed_ticks += bool(distance is not None and speed > 1 and gap is not None and 7 < gap < 23)
                if contact or ((args.scenario == "avoid" or (args.scenario == "traffic" and step > 80)) and stopped >= 8) or (
                    args.scenario == "turn" and abs(yaw_delta) > 20 and speed > 1 and len(rows) >= 65
                ) or (args.scenario == "follow" and followed_ticks >= 100):
                    break
            elapsed = time.monotonic() - start_time
        peak = max(row["speed_mps"] for row in rows)
        passed = (not contact and peak > 1 and max(r["lane_error_m"] for r in rows) < 1.55 and
                  (stopped >= 8 if args.scenario == "avoid" else
                   (stopped >= 8 and followed_ticks >= 35 and len(rows)>90) if args.scenario == "traffic" else
                   (len(rows) >= 65 and abs(rows[-1]["yaw_delta_deg"]) > 20) if args.scenario == "turn" else followed_ticks >= 100))
        result = dict(server=client.get_server_version(), map=world.get_map().name, scenario=args.scenario,
                      dynamic_npcs=(sum(isinstance(actor, carla.Vehicle) for actor in actors)-1) if args.scenario == "traffic" else 0,
                      ticks=len(rows), rgb_frames=usable_frames, commands=len(rows), collisions=contact,
                      detection_frames=detected_frames, following_ticks=followed_ticks,
                      valid_lane_ratio=sum(r["lane_valid"] for r in rows)/len(rows),
                      peak_speed_mps=peak, max_lane_error_m=max(r["lane_error_m"] for r in rows), final=rows[-1], effective_ticks_per_second=len(rows)/elapsed,
                      real_time_factor=len(rows)*STEP/elapsed,
                      inference_p50_ms=float(np.median(inference_times)) if inference_times else None,
                      inference_p95_ms=float(np.percentile(inference_times,95)) if inference_times else None,
                      passed=bool(passed))
        args.output.write_text(json.dumps({"summary": result, "trace": rows}, indent=2))
        if preview is not None:
            cv2.imwrite(str(args.output.with_suffix(".png")), preview)
        print(json.dumps(result, indent=2), flush=True)
        if args.watch:
            until = time.monotonic() + args.hold
            while time.monotonic() < until:
                cv2.waitKey(50)
        return 0 if result["passed"] else 1
    finally:
        if args.watch:
            cv2.destroyAllWindows()
        for actor in reversed(actors):
            if isinstance(actor, carla.Sensor):
                actor.stop()
            actor.destroy()
        if spectator:
            spectator.set_transform(previous_view)
        world.apply_settings(previous)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=2000)
    parser.add_argument("--scenario", choices=["avoid","follow","turn","traffic"], default="avoid")
    parser.add_argument("--model", type=Path, required=True)
    parser.add_argument("--watch", action="store_true", help="follow the ego vehicle at real-time speed")
    parser.add_argument("--hold", type=float, default=8, help="seconds to retain the final scene in watch mode")
    parser.add_argument("--ticks", type=int, default=400)
    parser.add_argument("--output", type=Path, default=Path("talos-carla-run.json"))
    raise SystemExit(run(parser.parse_args()))
