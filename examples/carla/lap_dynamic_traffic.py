"""Deterministic, physically controlled NPC events for the Town10HD lap.

The scenario owns NPCs only. The ego pose is read for event placement, timed
triggering and evaluation. No scenario output is an ego-control input.
"""
import json
import math
from pathlib import Path
import random

import carla


def _clamp(value, lower, upper):
    return max(lower, min(upper, value))


def _local(origin, yaw, point):
    angle = math.radians(yaw)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = point.x - origin.x, point.y - origin.y
    return c * dx + s * dy, -s * dx + c * dy


class LapDynamicTraffic:
    """Spawn and step owned actors; the caller owns the clock and the ego."""

    LEAD_START = 7
    WALKER_POINT = 44
    CYCLE_POINT = 108
    CLEARANCE_POINT = 138

    def __init__(self, world, ego, mission_path, seed=13):
        self.world = world
        self.ego = ego
        self.map = world.get_map()
        mission = json.loads(Path(mission_path).read_text(encoding="utf-8"))
        checkpoints = mission["checkpoints"]
        if mission["map"] != self.map.name or len(checkpoints) < 160:
            raise ValueError("Dynamic lap requires the long Town10HD route used for calibration")
        if math.hypot(checkpoints[0]["x"] - checkpoints[-1]["x"],
                      checkpoints[0]["y"] - checkpoints[-1]["y"]) > 1.0:
            raise ValueError("Dynamic lap requires a closed mission")
        self._route = checkpoints[:-1]
        for k in (self.LEAD_START, self.WALKER_POINT, self.CYCLE_POINT, self.CLEARANCE_POINT):
            if self._route[k]["junction"]:
                raise ValueError(f"NPC event checkpoint {k} must be outside a junction")
        self._rng = random.Random(seed)
        self.actors = {}
        self.events = {}
        self._cursor = {}
        self._picker = world.get_blueprint_library()

    def _xy(self, index, lateral=0., advance=0.):
        p = self._route[index % len(self._route)]
        a = math.radians(p["yaw"])
        return (p["x"] + advance * math.cos(a) - lateral * math.sin(a),
                p["y"] + advance * math.sin(a) + lateral * math.cos(a), p["yaw"])

    def _transform(self, index, lateral=0., advance=0., height=.28, yaw_delta=0.):
        x, y, yaw = self._xy(index, lateral, advance)
        origin_x, origin_y, _ = self._xy(index)
        waypoint = self.map.get_waypoint(carla.Location(x=origin_x, y=origin_y, z=0.2))
        if waypoint is None:
            raise RuntimeError(f"No driving waypoint near NPC checkpoint {index}")
        z = waypoint.transform.location.z
        return carla.Transform(carla.Location(x=x, y=y, z=z+height),
                               carla.Rotation(yaw=yaw+yaw_delta))

    def _spawn(self, role, blueprints, index, lateral, *, walker=False, bike=False):
        if not blueprints:
            raise RuntimeError(f"CARLA blueprint unavailable for {role}")
        height = (.62, .85, 1.10) if walker else (.35, .48) if bike else (.32, .46)
        laterals = (lateral, lateral+.35, lateral-.25) if walker else (lateral,)
        adjustments = (0., 1.0, -1.0) if walker else (0., 2.0, -2.0)
        for dy in laterals:
            for dx in adjustments:
                for dz in height:
                    point = self._transform(index, dy, dx, dz, -90. if walker else 0.)
                    blueprint = self._rng.choice(blueprints)
                    if blueprint.has_attribute("role_name"):
                        blueprint.set_attribute("role_name", "talos_" + role)
                    if walker and blueprint.has_attribute("is_invincible"):
                        blueprint.set_attribute("is_invincible", "false")
                    actor = self.world.try_spawn_actor(blueprint, point)
                    if actor is not None:
                        self.actors[role] = actor
                        self._cursor[role] = index
                        return actor
        raise RuntimeError(f"Could not place {role} at mission checkpoint {index}")

    def spawn(self):
        if self.actors:
            raise RuntimeError("Dynamic NPCs are already spawned")
        vehicles = self._picker.filter("vehicle.tesla.model3")
        bicycles = self._picker.filter("vehicle.bh.crossbike")
        walkers = sorted(self._picker.filter("walker.pedestrian.*"), key=lambda bp: bp.id)
        try:
            lead = self._spawn("lead_car", vehicles, self.LEAD_START, 0.)
            walker = self._spawn("crossing_pedestrian", walkers, self.WALKER_POINT, 3.05, walker=True)
            cyclist = self._spawn("cyclist", bicycles, self.CYCLE_POINT, -2.55, bike=True)
            clearance = self._spawn("clearance_vehicle", vehicles, self.CLEARANCE_POINT, 1.50)
            for actor in (lead, cyclist, clearance):
                actor.apply_control(carla.VehicleControl(brake=1., hand_brake=True))
            walker.apply_control(carla.WalkerControl(speed=0.))
        except BaseException:
            self.cleanup()
            raise
        return self

    def _follow(self, role, target_speed, lateral=0.):
        actor = self.actors[role]
        transform = actor.get_transform()
        velocity = actor.get_velocity().length()
        here = transform.location
        cursor = self._cursor[role]
        count = len(self._route)
        ahead = range(cursor, cursor + 10)

        def distance_sq(index):
            x, y, _ = self._xy(index, lateral)
            return (x-here.x)**2 + (y-here.y)**2

        cursor = min(ahead, key=distance_sq)
        self._cursor[role] = cursor
        # At 2–5 m/s use a four to six metre lead target, also around bends.
        lookahead = _clamp(3.4+.55*velocity, 3.5, 6.2)
        target = None
        for k in range(cursor+1, cursor+8):
            x, y, _ = self._xy(k % count, lateral)
            dx, dy = _local(here, transform.rotation.yaw, carla.Location(x=x,y=y))
            if dx > .25:
                target = dx, dy
                if dx*dx+dy*dy >= lookahead*lookahead:
                    break
        if target is None:
            actor.apply_control(carla.VehicleControl(brake=1., hand_brake=True))
            return
        x, y = target
        radius_inv = 2*y / max(1., x*x+y*y)
        wheelbase = 1.1 if role == "cyclist" else 2.85
        steer = _clamp(math.atan(wheelbase*radius_inv)/.60, -.65, .65)
        target_speed = min(target_speed, math.sqrt(1.6/max(.018, abs(radius_inv))))
        error = target_speed - velocity
        throttle = _clamp(.12+.31*error, 0., .65)
        brake = _clamp(-.36*(error+.15), 0., .7)
        actor.apply_control(carla.VehicleControl(throttle=0. if brake else throttle,
                                                steer=steer, brake=brake))

    def _in_approach(self, index, distance):
        x, y, yaw = self._xy(index)
        ego_transform = self.ego.get_transform()
        forward, lateral = _local(carla.Location(x=x,y=y), yaw, ego_transform.location)
        angle = (ego_transform.rotation.yaw-yaw+180.) % 360. - 180.
        return -distance <= forward <= 1. and abs(lateral) <= 3.0 and abs(angle)<60.

    def _retire(self, role, step, minimum_checkpoint):
        actor = self.actors.get(role)
        if (actor is not None and self._cursor[role] >= minimum_checkpoint
                and actor.get_location().distance(self.ego.get_location()) > 35.
                and actor.destroy()):
            del self.actors[role]
            self.events[role+"_retired"] = step
            return True
        return False

    def _lead(self, step):
        lead = self.actors.get("lead_car")
        if lead is None or self._retire("lead_car", step, len(self._route)-15):
            return
        if step == 0:
            self.events.setdefault("lead_moving", step)
        if step >= 40:
            self.events.setdefault("lead_slowdown", step)
        if step >= 105 and "lead_resume" not in self.events:
            self.events.setdefault("lead_brake", step)
            if lead.get_velocity().length() <= .18:
                self.events.setdefault("lead_stop", step)
            if "lead_stop" in self.events and step-self.events["lead_stop"] >= 170:
                self.events["lead_resume"] = step
            else:
                lead.apply_control(carla.VehicleControl(brake=.72))
                return
        speed = (4.2 if "lead_resume" in self.events else 1.14
                 if "lead_slowdown" in self.events else 1.8)
        # The lead is often already on the back straight before the ego
        # triggers the clearance scene. Keep its NPC-only path left of the
        # parked actor to avoid an unrelated crash that blocks the fixture.
        k = self._cursor["lead_car"] % len(self._route)
        span = min((k-self.CLEARANCE_POINT+7)/4.,(self.CLEARANCE_POINT+7-k)/4.)
        lead_offset = -.85 * _clamp(span,0.,1.) if "clearance_vehicle_depart" not in self.events else 0.
        self._follow("lead_car", speed, lateral=lead_offset)

    def _walker(self, step):
        if "pedestrian_clear" in self.events:
            return
        walker = self.actors["crossing_pedestrian"]
        x, y, yaw = self._xy(self.WALKER_POINT)
        origin = carla.Location(x=x, y=y)
        if "pedestrian_crossing" not in self.events:
            lead = self.actors.get("lead_car")
            lead_x, lead_y = _local(origin, yaw, lead.get_location()) if lead is not None else (math.inf, 0.)
            lead_conflict = -7. <= lead_x <= 4. and abs(lead_y) < 2.2
            if self._in_approach(self.WALKER_POINT, 12.) and not lead_conflict:
                self.events["pedestrian_crossing"] = step
            else:
                return
        _, side = _local(origin, yaw, walker.get_location())
        if side <= -3.35:
            self.events["pedestrian_clear"] = step
            walker.apply_control(carla.WalkerControl(speed=0.))
        else:
            angle = math.radians(yaw-90.)
            walker.apply_control(carla.WalkerControl(
                direction=carla.Vector3D(math.cos(angle),math.sin(angle),0.), speed=1.25))

    def _cyclist(self, step):
        cyclist = self.actors.get("cyclist")
        if cyclist is None:
            return
        if "cyclist_moving" not in self.events:
            if not self._in_approach(self.CYCLE_POINT, 18.5):
                return
            self.events["cyclist_moving"] = step
        if ("cyclist_clear" in self.events and self._retire("cyclist", step,
                                                           len(self._route)-18)):
            return
        x,y,yaw = self._xy(self._cursor["cyclist"])
        center = carla.Location(x=x,y=y)
        pose = cyclist.get_transform()
        ego_pose = self.ego.get_transform()
        bike_x,bike_y = _local(center,yaw,pose.location)
        ego_x,ego_y = _local(center,yaw,ego_pose.location)
        separation = bike_x-ego_x
        ego_speed = self.ego.get_velocity().length()
        min_gap = max(10., 4.+max(0.,ego_speed-1.)*2.+.5*ego_speed**2/1.4)
        yaw_error = (ego_pose.rotation.yaw-yaw+180.)%360.-180.
        if ("cyclist_merge_command" not in self.events and step-self.events["cyclist_moving"] >= 24
            and min_gap <= separation <= 13.5 and abs(ego_y) < 1.35 and abs(yaw_error) < 28.
            and cyclist.get_velocity().length() >= .75):
            self.events["cyclist_merge_command"] = step
        speed,lateral = 1.55,-2.55
        if "cyclist_merge_command" in self.events and "cyclist_merge_aborted" not in self.events:
            elapsed = step-self.events["cyclist_merge_command"]
            if "cyclist_enter" not in self.events and separation < 6. and bike_y <= -1.45:
                self.events["cyclist_merge_aborted"] = step
            else:
                if abs(bike_y) < 1.45:
                    self.events.setdefault("cyclist_enter",step)
                if "cyclist_enter" in self.events and step-self.events["cyclist_enter"] >= 82:
                    self.events.setdefault("cyclist_depart",step)
                if "cyclist_depart" not in self.events:
                    # The target is at the lane center. The physical steering
                    # controller, not a pose update, makes the lateral move.
                    phase = _clamp(elapsed/35.,0.,1.)
                    lateral = -2.55*(1.-phase**2*(3.-2.*phase))
                    speed = 1.28
                else:
                    phase = _clamp((step-self.events["cyclist_depart"])/38.,0.,1.)
                    lateral = -2.55*phase**2*(3.-2.*phase)
                    speed = 1.85
                    if bike_y <= -2.10:
                        self.events.setdefault("cyclist_clear",step)
        if "cyclist_clear" in self.events or "cyclist_merge_aborted" in self.events:
            speed,lateral = 3.15,-2.55
        self._follow("cyclist", speed, lateral=lateral)

    def _clearance(self, step):
        if "clearance_vehicle_active" not in self.events and self._in_approach(self.CLEARANCE_POINT, 14.):
            self.events["clearance_vehicle_active"] = step
        if "clearance_vehicle_active" not in self.events:
            return
        if step-self.events["clearance_vehicle_active"] >= 165:
            self.events.setdefault("clearance_vehicle_depart", step)
            self._follow("clearance_vehicle", 3.5)
            if self._cursor["clearance_vehicle"] >= self.CLEARANCE_POINT+5:
                self.events.setdefault("clearance_vehicle_clear", step)

    def update(self, step):
        if not self.actors:
            raise RuntimeError("Spawn NPCs before updating the scenario")
        self._lead(step)
        self._walker(step)
        self._cyclist(step)
        self._clearance(step)

    def truth(self):
        """Actor states for offline grading only."""
        states = []
        for role, actor in self.actors.items():
            transform = actor.get_transform()
            location = transform.location
            velocity = actor.get_velocity()
            states.append(dict(role=role, id=actor.id, type=actor.type_id,
                               position=[location.x,location.y,location.z], yaw=transform.rotation.yaw,
                               velocity=[velocity.x,velocity.y,velocity.z]))
        return states

    def cleanup(self):
        errors = []
        for role, actor in reversed(tuple(self.actors.items())):
            try:
                actor.destroy()
            except RuntimeError as error:
                errors.append((role,str(error)))
        self.actors.clear()
        return errors
