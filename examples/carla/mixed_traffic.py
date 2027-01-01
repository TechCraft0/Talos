"""Scripted mixed traffic for synchronous CARLA simulation. No tick ownership."""
import math
import random

import carla


class MixedTraffic:
    """Local traffic script. Actor truth is exposed separately for evaluation."""

    def __init__(self, world, ego, seed=7, profile="baseline"):
        self.world = world
        self.ego = ego
        self.rng = random.Random(seed)
        self.actors = {}
        self.library = world.get_blueprint_library()
        self.events = {}
        self.origin = ego.get_transform()
        self.profile = profile

    def _location(self, forward, right, up):
        return self.origin.transform(carla.Location(x=forward, y=right, z=up))

    def _actor(self, role, blueprints, forward, right, yaw=0, up=.3):
        if not blueprints:
            raise RuntimeError(f"CARLA has no blueprint for {role}")
        candidates = [(dx, 0., 0.) for dx in (0., 2., -2.)]
        if role == "crossing_pedestrian":
            candidates = [(dx, dy, dz) for dz in (.6, 1.0, 1.5)
                          for dy in (0., .7, -.7, 1.4)
                          for dx in (0., 2., -2.)]
        for longitudinal_adjustment, lateral_adjustment, height_adjustment in candidates:
            transform = carla.Transform(
                self._location(forward+longitudinal_adjustment, right+lateral_adjustment,
                               up+height_adjustment),
                carla.Rotation(yaw=self.origin.rotation.yaw+yaw),
            )
            bp = self.rng.choice(blueprints)
            if bp.has_attribute("role_name"):
                bp.set_attribute("role_name", "talos_" + role)
            actor = self.world.try_spawn_actor(bp, transform)
            if actor is not None:
                self.actors[role] = actor
                return actor
        raise RuntimeError(f"Cannot spawn mixed-traffic actor {role}")

    def spawn(self):
        """Spawn four owned actors. Failed setups clean up partial spawns."""
        if self.profile == "lap":
            return self
        if self.actors:
            raise RuntimeError("Mixed traffic already spawned")
        vehicles = self.library.filter("vehicle.tesla.model3")
        bicycles = self.library.filter("vehicle.bh.crossbike" if self.profile == "vru" else "vehicle.gazelle.omafiets")
        walkers = sorted(self.library.filter("walker.pedestrian.*"), key=lambda item: item.id)
        try:
            lead = self._actor("lead_car", vehicles, 23., 0.)
            if self.profile == "vru":
                side = self._actor("adjacent_car", vehicles, 28., -3.55)
                bike = self._actor("cyclist", bicycles, 11., -2.6, up=.25)
                walker = self._actor("crossing_pedestrian", walkers, 11., 2.0, yaw=-90, up=.35)
            else:
                side = self._actor("adjacent_car", vehicles, 13., -3.55)
                bike = self._actor("cyclist", bicycles, 20., -3.55, up=.18)
                walker = self._actor("crossing_pedestrian", walkers, 10., 2.7, yaw=-90, up=.05)
            lead.enable_constant_velocity(carla.Vector3D(2.25, 0., 0.))
            side.enable_constant_velocity(carla.Vector3D(2.4, 0., 0.))
            bike.enable_constant_velocity(carla.Vector3D(2.4, 0., 0.))
            walker.apply_control(carla.WalkerControl(speed=0.))
        except BaseException:
            self.cleanup()
            raise
        return self

    def update(self, step):
        """Execute scripted maneuvers. Steps are relative at 20 Hz."""
        if self.profile == "lap":
            return
        if step >= 22 and "pedestrian_crossing" not in self.events:
            angle = math.radians(self.origin.rotation.yaw - 90)
            direction = carla.Vector3D(math.cos(angle), math.sin(angle), 0.)
            self.actors["crossing_pedestrian"].apply_control(
                carla.WalkerControl(direction=direction, speed=1.45)
            )
            self.events["pedestrian_crossing"] = step
        if step >= 110 and "pedestrian_crossing_end" not in self.events:
            self.actors["crossing_pedestrian"].apply_control(carla.WalkerControl(speed=0.))
            self.events["pedestrian_crossing_end"] = step
        if step >= 92 and "lead_braking" not in self.events:
            lead = self.actors["lead_car"]
            lead.disable_constant_velocity()
            lead.apply_control(carla.VehicleControl(brake=.7))
            self.events["lead_braking"] = step

    def truth(self):
        """Actor states for offline evaluation, never for vehicle control."""
        out = []
        for role, actor in self.actors.items():
            location = actor.get_location()
            velocity = actor.get_velocity()
            out.append({"role":role, "id":actor.id, "type":actor.type_id,
                        "position":[location.x,location.y,location.z],
                        "velocity":[velocity.x,velocity.y,velocity.z]})
        return out

    def cleanup(self):
        errors = []
        for role, actor in reversed(tuple(self.actors.items())):
            try:
                actor.destroy()
            except RuntimeError as error:
                errors.append((role, str(error)))
        self.actors.clear()
        return errors
