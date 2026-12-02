"""Deterministic software-in-the-loop core. No GUI imports."""
import copy
from fractions import Fraction
import hashlib
import importlib.util
import math
from pathlib import Path
import tomllib

import pymunk as pm
from control import clamp
from physics import World
from wall_localization import RectangleLocator, WallTracker
from robot_api import MotorCommand, Observation, WheelSpeed, sample_health
from rules import config
from units import counts_to_travel, turns_to_counts
from dynamics import DynamicCar, vehicle_config


REFERENCE = Path(__file__).with_name("v2.toml")
DYNAMIC_REFERENCE = REFERENCE.with_name("v21.toml")
SENSOR_REFERENCE = REFERENCE.with_name("v22.toml")
CONTROL_REFERENCE = REFERENCE.with_name("v231.toml")
VISION_REFERENCE = REFERENCE.with_name('v234.toml')
PUSH_REFERENCE = REFERENCE.with_name('v235.toml')
CONTINUOUS_REFERENCE = REFERENCE.with_name('v236.toml')
CENTER_REFERENCE = REFERENCE.with_name('v234a.toml')
NAVIGATION_REFERENCE = REFERENCE.with_name("v233b.toml")
RECOVERY_REFERENCE = REFERENCE.with_name('v233a.toml')
MOTION_REFERENCE = REFERENCE.with_name("v232.toml")
TASKS = ("motor_hz", "pid_hz", "encoder_hz", "imu_hz", "control_hz",
         "navigation_hz", "scan_rate")


def settings(path=REFERENCE):
    path = Path(path).resolve()
    with path.open("rb") as stream:
        data = tomllib.load(stream)
    with REFERENCE.open("rb") as stream:
        reference = tomllib.load(stream)
    c = reference["assumed"] | config(path)
    # A partial V2 file inherits V2 task rates ahead of the V1 defaults.
    for key, default in reference["assumed"].items():
        if not any(key in data.get(section, {}) for section in ("theoretical","assumed","nominal","measured")):
            c[key] = default
    teams = []
    for name in ("team_a","team_b"):
        team = reference[name] | data.get(name, {})
        base = path.parent if "controller" in data.get(name,{}) else REFERENCE.parent
        team["controller"] = str((base/team["controller"]).resolve())
        if "camera" in team:
            from vision_sensor import DEFAULTS
            team["camera"] = DEFAULTS | team["camera"]
        teams.append(team)
    options = dict(config=c, teams=teams, scene=data.get("scene", {}),
                   fps=data.get("display", {}).get("fps", 60))
    if "dynamics" in data:
        c.setdefault("reviewed_dynamics",True)
        with DYNAMIC_REFERENCE.open("rb") as stream:
            defaults = tomllib.load(stream)["dynamics"]
        dyn = data["dynamics"]
        options["dynamics"] = {k: defaults[k] | dyn.get(k,{}) for k in ("assumed","motor_assumed")}
        sources = dict(data.get("sources",{}))
        for section,label in (("theoretical","理论"),("nominal","厂商标称"),("measured","实测")):
            for key in data.get(section,{}):
                sources["config."+key] = label
                for i,team in enumerate(teams):
                    if key not in team.get("vehicle",{}):
                        sources[f"teams.{i}.vehicle.{key}"] = label
            for group,prefix in (("assumed",""),("motor_assumed","motor_")):
                params = dyn.get(prefix+section,{})
                options["dynamics"][group].update(params)
                for i,team in enumerate(teams):
                    for part in (("left","right") if prefix else ("vehicle",)):
                        for key in params:
                            if key not in team.get(part,{}): sources[f"teams.{i}.{part}.{key}"] = label
        options["sources"] = sources | data.get("sources",{})
    if "sensors" in data:
        from sensor_suite import sensor_options
        options["sensors"] = sensor_options(data["sensors"])
        sources = options.setdefault("sources", {})
        for key in ("gyro_bias_dps", "gyro_noise_dps", "accel_bias_g", "accel_scale", "accel_noise_g"):
            if key not in data["sensors"].get("imu", {}):
                sources.setdefault("sensors.imu." + key, "实测")
        for key in ("gyro_range_dps", "accel_range_g", "dps_per_count", "g_per_count"):
            if key not in data["sensors"].get("imu", {}):
                sources.setdefault("sensors.imu." + key, "厂商标称")
        for key in ("lidar_dense_step_deg", "lidar_noise_mm", "lidar_quantum_mm"):
            if key not in data["sensors"].get("lidar", {}):
                sources.setdefault("sensors.lidar." + key, "实测")
    if "safety" in data:
        options["safety"] = dict(data["safety"])
    for key in ("motion", "motion_test", "navigation", "push", "push_experiment"):
        if key in data:
            options[key] = data[key]
    return options


def configure_push_test(options, team, seed):
    import random
    speed = options.setdefault("push",{"speed":120.})["speed"]
    if not isinstance(speed,(float,int)) or not math.isfinite(speed) or speed <= 0:
        raise ValueError("推送速度须为正数")
    scene = options["scene"]
    if "pieces" not in scene:
        rng = random.Random(seed)
        c = options["config"]
        x,y = (c[axis]/2 + rng.uniform(-c["scatter"]/2,c["scatter"]/2) for axis in ("width","height"))
        scene["pieces"] = [[team,rng.randrange(7),x,y]]
    if (len(scene["pieces"]) != 1 or len(scene["pieces"][0]) != 4
            or scene["pieces"][0][0] != team):
        raise ValueError("推棋实验需要一枚己方棋子")
    if not options["teams"][team].get("camera",{}).get("enabled"):
        raise ValueError("请启用推棋车辆的相机")
    options.pop("motion_test",None)
    options.pop("search_test",None)
    options["push_test"] = team


class Schedule:
    """Integer phase arithmetic for rational frequencies on a fixed time grid."""
    def __init__(self, c):
        self.rate = c["rate"]
        if type(self.rate) is not int or self.rate <= 0:
            raise ValueError("Physics frequency must be a positive integer")
        self.ratios = {}
        for task in TASKS:
            ratio = Fraction(str(c[task])) / self.rate
            if not 0 < ratio <= 1:
                raise ValueError(f"{task} must be positive and <= physics frequency")
            self.ratios[task] = (ratio.numerator, ratio.denominator)

    def due(self, task, tick):
        a,b = self.ratios[task]
        return tick == 0 or tick*a//b != (tick-1)*a//b


class SpeedLoop:
    def __init__(self):
        self.integral = 0.
        self.previous = None

    def update(self, target, measured, dt, c, full_speed=None):
        target = clamp(target, c["speed"])
        error = target - measured
        change = 0 if self.previous is None else (error-self.previous)/dt
        self.previous = error
        limit = c.get("speed_integral_limit", math.inf)
        if math.isnan(limit) or limit < 0:
            raise ValueError("speed_integral_limit must be nonnegative")
        self.integral = clamp(self.integral, limit)
        integral = clamp(self.integral + error*dt, limit)
        raw = (target/(full_speed or c["speed"]) + c["speed_kp"]*error +
               c["speed_ki"]*integral + c["speed_kd"]*change)
        if abs(raw) <= 1 or raw*error < 0:
            self.integral = integral
        return clamp(raw, 1)


class Plant(World):
    def __init__(self, c, seed, scene, vehicles=None, sensors=None, cameras=None):
        self.camera_options = cameras or [{}, {}]
        self.cameras = [None, None]
        self.sensor_config = sensors
        self.vehicles = vehicles
        self.locator = RectangleLocator(c["width"], c["height"])
        self.scene = scene
        for name, size in (("poses",3),("pieces",4),("obstacles",5)):
            for row in scene.get(name, []):
                if len(row) != size or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in row):
                    raise ValueError(f"Invalid scene.{name} entry")
        if "poses" in scene and len(scene["poses"]) != 2:
            raise ValueError("scene.poses requires two vehicle poses")
        self.schedule = Schedule(c)
        super().__init__(c, seed)
        if vehicles:
            self.match.c = c | dict(mass=self.cars[0].body.mass,mass_b=self.cars[1].body.mass)

    def make_car(self,team):
        if self.vehicles:
            c,motors = self.vehicles[team]
            return DynamicCar(self.space,c,team,motors)
        return super().make_car(team)

    def initial_pieces(self):
        if "pieces" in self.scene and self.match.round == 0:
            for team, kind, x, y in self.scene["pieces"]:
                if type(team) is not int or team not in (0,1) or type(kind) is not int or not 0 <= kind < 7:
                    raise ValueError("Invalid scene piece team or kind")
                yield team, kind, (x,y)
        else:
            yield from super().initial_pieces()

    def setup(self):
        self.building_scene = True
        super().setup()
        self.obstacles = []
        for x,y,width,depth,height in self.scene.get("obstacles", []):
            if min(width,depth,height) <= 0:
                raise ValueError("Obstacle dimensions must be positive")
            body = pm.Body(body_type=pm.Body.STATIC)
            body.position = x,y
            shape = pm.Poly.create_box(body, (width,depth))
            shape.friction = self.c["contact_friction"]
            shape.elasticity = self.c["elasticity"]
            self.space.add(body,shape)
            self.heights[shape] = height
            self.obstacles.append(shape)
        self.building_scene = False
        if self.sensor_config is None:
            self.refresh_scans()
        else:
            self.start_sensors()
        if self.scene:
            for shape in self.heights:
                if shape.body == self.space.static_body:
                    continue
                bb = shape.bb
                if bb.left < 0 or bb.bottom < 0 or bb.right > self.c["width"] or bb.top > self.c["height"]:
                    raise ValueError("Scene object outside field")
                for hit in self.space.shape_query(shape):
                    contact = hit.contact_point_set
                    # Chipmunk can report a zero normal for concentric shapes.
                    penetrates = contact.normal.length == 0 or any(p.distance < -1e-7 for p in contact.points)
                    if hit.shape.body != shape.body and penetrates:
                        raise ValueError("Overlapping objects in scene")

    def reset_cars(self):
        self.wall_trackers = [WallTracker(self.locator) for _ in range(2)]
        super().reset_cars()
        poses = self.scene.get("poses")
        if poses is not None:
            for car,estimate,(x,y,h) in zip(self.cars,self.estimates,poses):
                car.body.position = x,y
                car.body.angle = h
                self.space.reindex_shapes_for_body(car.body)
                estimate.pose = (x,y,h)
        self.counts = [(0,0),(0,0)]
        self.measured_speed = [(0.,0.),(0.,0.)]
        self.encoder_tick = self.imu_tick = self.motor_tick = self.elapsed
        self.gyros = [self.c["gyro_bias"]]*2
        # The base reset scans the start boxes before custom scenario poses apply.
        self.wall_trackers = [WallTracker(self.locator) for _ in range(2)]
        self.refresh_scans()
        if self.sensor_config is not None and not self.building_scene:
            self.start_sensors()

    def start_sensors(self):
        from sensor_suite import SensorSuite
        self.suites = [SensorSuite(self, i, self.sensor_config) for i in range(2)]
        self.gyros = [0., 0.]
        self.scans = [(), ()]
        self.scan_tick = -1
        self.scan_poses = [(*car.body.position, car.body.angle) for car in self.cars]
        self.wall_fixes = [None, None]
        for i, suite in enumerate(self.suites):
            suite.update(self, i, 0., initial=True)
        from vision_sensor import Camera
        from piece_map import PieceMap
        self.cameras = [Camera(cfg, self.seed + 17011*i + 3181*self.match.round, self.c["rate"])
                        if cfg and cfg.get("enabled", True) else None
                        for i, cfg in enumerate(self.camera_options)]
        self.piece_maps = [PieceMap(), PieceMap()]
        self.capture_poses = [{}, {}]
        self.update_cameras()

    def update_cameras(self):
        now = self.elapsed/self.c["rate"]
        for i, camera in enumerate(self.cameras):
            if camera is None:
                continue
            captured, delivered = camera.update(self, i, now)
            memory = self.piece_maps[i]
            memory.expire(now)
            if captured:
                obs = self.observation(i)
                self.capture_poses[i][now] = obs.navigation_pose if obs.localization_health == "fresh" else None
            if delivered:
                memory.observe(delivered, self.capture_poses[i].pop(delivered.timestamp), now)

    def advance_drive(self, commands, dt):
        due = self.schedule.due("motor_hz",self.elapsed)
        if due:
            motor_dt = (self.elapsed-self.motor_tick)/self.c["rate"] or 1/self.c["motor_hz"]
            self.motor_tick = self.elapsed
        for car, pwm in zip(self.cars,commands):
            if self.vehicles:
                if due: car.duty = tuple(pwm)
                car.integrate(dt)
                continue
            if due:
                car.update_wheels([value*self.c["speed"] for value in pwm],motor_dt)
            car.apply_traction(dt)

    def update_sensors(self, dt):
        if self.sensor_config is not None:
            for i, suite in enumerate(self.suites):
                suite.update(self, i, dt)
            self.update_cameras()
            return
        c, tick = self.c, self.elapsed
        if self.schedule.due("encoder_hz", tick):
            period = (tick-self.encoder_tick)*dt
            self.encoder_tick = tick
            for i,car in enumerate(self.cars):
                counts = tuple(turns_to_counts(n,car.c["counts"]) for n in car.rotations)
                self.measured_speed[i] = tuple(counts_to_travel(n-old,car.c["wheel"],car.c["counts"])/period
                                               for n,old in zip(counts,self.counts[i]))
                self.counts[i] = counts
        if self.schedule.due("imu_hz", tick):
            self.imu_tick = tick
            self.gyros = [car.body.angular_velocity+c["gyro_bias"] for car in self.cars]
        for i,estimate in enumerate(self.estimates):
            estimate.update(self.counts[i],self.gyros[i],dt)
        if self.schedule.due("scan_rate", tick):
            self.refresh_scans()

    def refresh_scans(self):
        if self.sensor_config is not None:
            return
        super().refresh_scans()
        self.wall_fixes = [tracker.update(beams,self.scan_tick/self.c["rate"],odom.pose)
                           for tracker,beams,odom in zip(self.wall_trackers,self.scans,self.estimates)]

    def observation(self,i):
        rate = self.c["rate"]
        if self.sensor_config is not None:
            suite = self.suites[i]
            scan, imu, encoder = suite.scan, suite.imu_sample, suite.encoder
            now = self.elapsed / rate
            anchor = suite.tracker.anchor
            stamp = anchor[0].time if anchor else None
            age = now - stamp if anchor else None
            lidar_limit = 3 * suite.lidar.period
            fix = self.wall_fixes[i]
            health = ("uninitialized" if not anchor else "stale" if age > lidar_limit else
                      "degraded" if fix is None or fix.pose is None else "fresh")
            if suite.recovery and suite.recovery.started is not None:
                health = "stale" if health == "stale" else "degraded"
            return Observation(self.elapsed/rate, tuple(self.estimates[i].pose), self.scans[i],
                               scan.time if scan else 0., self.gyros[i], imu.time if imu else 0.,
                               self.counts[i], encoder.time if encoder else 0., self.wall_fixes[i],
                               scan, imu, encoder,
                               suite.tracker.predict(suite.tracker.anchor, (suite.nav_odom or self.estimates[i]).pose)
                               if anchor else None,
                               now, stamp, age, health,
                               sample_health(now, imu.time if imu else None, 3/self.c["imu_hz"],
                                             bool(imu and imu.saturated)),
                               sample_health(now, encoder.time if encoder else None, 3/self.c["encoder_hz"]),
                               sample_health(now, scan.time if scan else None, lidar_limit),
                               suite.recovery.status(now) if suite.recovery else None,
                               self.cameras[i].frame if self.cameras[i] else None,
                               tuple(self.piece_maps[i].tracks.values()) if self.cameras[i] else ())
        anchor = self.wall_trackers[i].anchor
        last_fix = anchor[0].time if anchor else None
        age = self.elapsed/rate - last_fix if anchor else None
        health = ("uninitialized" if not anchor else "stale" if age > 3/self.c["scan_rate"]
                  else "degraded" if self.wall_fixes[i].pose is None else "fresh")
        return Observation(self.elapsed/rate, tuple(self.estimates[i].pose),
                           tuple(self.scans[i]), self.scan_tick/rate, self.gyros[i],
                           self.imu_tick/rate, self.counts[i], self.encoder_tick/rate, self.wall_fixes[i],
                           navigation_time=self.elapsed/rate,
                           last_valid_fix_time=last_fix, localization_age_s=age,
                           localization_health=health,
                           imu_health=sample_health(self.elapsed/rate, self.imu_tick/rate, 3/self.c["imu_hz"]),
                           encoder_health=sample_health(self.elapsed/rate,self.encoder_tick/rate,3/self.c["encoder_hz"]),
                           lidar_health=sample_health(self.elapsed/rate,self.scan_tick/rate,3/self.c["scan_rate"]))


def load_controller(team, index):
    path = Path(team["controller"])
    spec = importlib.util.spec_from_file_location(f"sil_team_{index}",path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.Controller(), hashlib.sha256(path.read_bytes()).hexdigest()


def pack(cmd):
    if isinstance(cmd, MotorCommand):
        return ["pwm",cmd.left_pwm,cmd.right_pwm]
    if isinstance(cmd, WheelSpeed):
        return ["speed",cmd.left,cmd.right]
    raise TypeError("Controller.update must return MotorCommand or WheelSpeed")


class Simulation:
    def __init__(self, options, seed=42, replay=False):
        self.options = copy.deepcopy(options)
        if any("camera" in team for team in options["teams"]):
            # Old recordings included low push plates in the camera ray test.
            if replay:
                self.options["config"].setdefault("camera_ignores_push_plates", False)
                self.options["config"].setdefault("camera_ignores_other_pieces", False)
            else:
                self.options["config"]["camera_ignores_push_plates"] = True
                self.options["config"]["camera_ignores_other_pieces"] = True
        if not replay and options.get("sensors", {}).get("lidar", {}).get("recovery"):
            self.options["sensors"]["lidar"].setdefault("bridge_center", True)
            if "navigation" in options:
                self.options["sensors"]["lidar"].setdefault("scan_continuity", True)
        vehicles = None
        if "dynamics" in options:
            if not replay:
                self.options["config"].setdefault("reviewed_dynamics",True)
            vehicles = [vehicle_config(self.options["config"],team,options["dynamics"],i)
                        for i,team in enumerate(options["teams"])]
        self.world = Plant(self.options["config"],seed,self.options["scene"],vehicles,
                           self.options.get("sensors"), [t.get("camera") for t in options["teams"]])
        from safety import ManualInputs, SafetySupervisor
        self.supervisors = ([SafetySupervisor(options["safety"]["command_timeout_s"]) for _ in range(2)]
                            if "safety" in options else [])
        self.manual = ManualInputs(lambda: self.world.elapsed / self.world.c["rate"])
        self.relocalize_requests = set()
        self.pending_safety = [[], []]
        self.last_manual_stamp = [None, None]
        self.controllers = []
        self.hashes = []
        if not replay:
            for i,team in enumerate(self.options["teams"]):
                try:
                    controller,digest = load_controller(team,i)
                except Exception as exc:
                    if not self.supervisors:
                        raise
                    self.trip(i, "controller_load:" + type(exc).__name__)
                    controller,digest = None,None
                self.controllers.append(controller)
                self.hashes.append(digest)
        self.motions = [None, None]
        self.motion_owned = [False, False]
        self.motion_events = []
        self.playback_motion = [None, None]
        self.replay = replay
        self.reset_control()
        if not replay and options.get("motion_test"):
            test = options["motion_test"]
            self.start_motion(test["team"], test["actions"])

        if not replay and "search_test" in options:
            self.start_search(options["search_test"])

        if not replay and "push_test" in options:
            self.start_push(options["push_test"])

    def start_push(self, team):
        from piece_push import PiecePush
        from vehicle import bumper_points
        drive = self._new_motion_controller(team)
        if not self.world.cameras[team]:
            raise ValueError("Enable this vehicle's camera before pushing")
        c = self.world.cars[team].c
        speed = self.options.get("push",{}).get("speed",120.)
        now = self.world.elapsed/self.world.c["rate"]
        experiment = self.options.get("continuous_push")
        if experiment and experiment["variant"] not in ("A", "B"):
            from continuous_push import ContinuousPush
            self.motions[team] = ContinuousPush(drive,team,c,bumper_points(c),
                                                speed,now,experiment)
        else:
            self.motions[team] = PiecePush(drive,team,c,bumper_points(c),speed,now)
        self.manual.pop(team,None)
        self.motion_owned[team] = True
        self.motion_events.append(dict(team=team,event="piece_push",speed=speed))

    def start_search(self, team, target_team=None):
        from piece_search import PieceSearch
        drive = self._new_motion_controller(team)
        if not self.world.cameras[team]:
            raise ValueError("Enable the selected camera before searching")
        target_team = self.options["teams"][team].get("target_team", team) if target_team is None else target_team
        if target_team not in (0, 1):
            raise ValueError("Target team must be 0 or 1")
        c = self.world.cars[team].c
        from vehicle import bumper_points
        radius = max([math.hypot(c["length"], c["breadth"])/2] +
                     [math.hypot(x,y)+c["bumper_radius"] for x,y in bumper_points(c)])
        self.motions[team] = PieceSearch(drive, target_team, (c["width"]/2,c["height"]/2),
                                         team, radius+c["diameter"]/2+85, self.world.elapsed/c["rate"])
        self.manual.pop(team, None)
        self.motion_owned[team] = True
        self.motion_events.append(dict(team=team,event="piece_search",target_team=target_team))

    def navigate_to(self, team, x, y, heading=None, algorithm="segmented", **options):
        if heading is not None:
            options["angle"] = heading
        self.start_motion(team,[dict(kind="pose_"+algorithm,x=x,y=y,**options)])

    def _new_motion_controller(self, team):
        from motion import MotionController
        if self.replay or not self.supervisors or not self.world.sensor_config:
            raise ValueError("Motion tests require live sensor and safety profiles")
        if type(team) is not int or team not in (0, 1):
            raise ValueError("Select team 0 or 1")
        if self.supervisors[team].state == "fault":
            raise ValueError("Reset the latched fault before starting a motion")
        car = self.world.cars[team]
        cfg = self.options.get("motion", {}) | self.options["teams"][team].get("motion", {})
        limits = []
        for key, free in zip(("left_limit", "right_limit"), getattr(car, "free_speeds", (car.c["speed"],)*2)):
            limit = cfg.get(key, car.c["speed"])
            if not math.isfinite(limit) or limit <= 0:
                raise ValueError(f"Invalid {key}")
            limits.append(min(limit, car.c["speed"], free))
        return MotionController(car.c["track"], *limits, options={
            k: v for k, v in cfg.items() if k not in ("left_limit", "right_limit")})

    def start_motion(self, team, actions):
        job = self._new_motion_controller(team)
        now = self.world.elapsed / self.world.c["rate"]
        job.start(copy.deepcopy(actions), now)
        for row in job.actions:
            if row["kind"].startswith("pose_") and not (0 <= row["x"] <= self.world.c["width"]
                                                       and 0 <= row["y"] <= self.world.c["height"]):
                raise ValueError("Target coordinates must be inside the field")
        self.motions[team] = job
        self.motion_owned[team] = True
        self.manual.pop(team, None)
        self.motion_events.append(dict(team=team, event="start", actions=copy.deepcopy(actions)))

    def motion_status(self, team):
        if self.replay:
            return self.playback_motion[team]
        job = self.motions[team]
        return job.status() if job is not None else None

    def cancel_motion(self, team, reason="cancelled"):
        if self.motion_owned[team]:
            self.motions[team].cancel(reason)
            self.motion_events.append(dict(team=team,event="cancel",reason=reason))
            stamp = self.world.elapsed / self.world.c["rate"]
            self.pending_safety[team].append(["command","pwm",0.,0.,stamp])

    def release_motion(self, team):
        if self.motion_owned[team]:
            self.cancel_motion(team, "operator_takeover")
            self.motion_owned[team] = False

    def reset_control(self):
        if self.supervisors and hasattr(self, "commands"):
            for i in range(2):
                self.release_motion(i)
                self.pending_safety[i].append(["round_stop"])
                self.last_manual_stamp[i] = self.manual.stamps.get(i)
        self.commands = [MotorCommand(0,0)]*2
        self.pwm = [(0.,0.)]*2
        self.loops = [[SpeedLoop(),SpeedLoop()] for _ in range(2)]
        self.last = {}
        for i,(controller,team) in enumerate(zip(self.controllers,self.options["teams"])):
            if controller is not None:
                try:
                    controller.reset(copy.deepcopy(team.get("options",{})))
                except Exception as exc:
                    if not self.supervisors:
                        raise
                    self.trip(i, "controller_reset:" + type(exc).__name__)

    def trip(self, team, reason="emergency_stop"):
        self.pending_safety[team].append(["fault", reason])

    def reset_fault(self, team):
        self.pending_safety[team].append(["reset"])

    def _control_cycle(self, team, controller, task, dt, now, actions):
        from robot_api import EmergencyStop, InvalidCommand
        if self.supervisors[team].state == "fault":
            return
        try:
            if task == "navigation_hz":
                if not self.motion_owned[team] and team not in self.manual and hasattr(controller, "plan"):
                    controller.plan(self.world.observation(team), dt)
                return
            if self.motion_owned[team]:
                stamp = now
                cmd = self.motions[team].update(self.world.observation(team), dt)
            elif team in self.manual:
                stamp = self.manual.stamps[team]
                if self.last_manual_stamp[team] == stamp:
                    return
                self.last_manual_stamp[team] = stamp
                cmd = self.manual[team]
            elif controller is not None:
                stamp = now
                cmd = controller.update(self.world.observation(team), dt)
            else:
                actions.append(["fault", "controller_unavailable"])
                return
            if cmd is None:  # Producer has no new command; never renew the lease.
                return
            if isinstance(cmd, EmergencyStop):
                actions.append(["fault", "emergency_stop"])
                return
            if not isinstance(cmd, (WheelSpeed, MotorCommand)):
                raise InvalidCommand("Unsupported command")
            mode,left,right = pack(cmd)
            limit = self.world.cars[team].c["speed"] if mode == "speed" else 1.
            if not all(isinstance(v,(int,float)) and not isinstance(v,bool) and
                       math.isfinite(v) and abs(v) <= limit for v in (left,right)):
                raise InvalidCommand("Invalid setpoint")
            actions.append(["command",mode,left,right,stamp])
        except InvalidCommand:
            actions.append(["fault", "invalid_command"])
        except Exception as exc:
            actions.append(["fault", f"controller_{task}:" + type(exc).__name__])

    def step(self, recorded=None):
        w = self.world
        tick, c = w.elapsed,w.c
        if w.match.result:
            raise ValueError("Match has finished")
        now = tick / c["rate"]
        requests = sorted(self.relocalize_requests) if recorded is None else recorded.get("relocalize", [])
        self.relocalize_requests.clear()
        for team in requests:
            w.suites[team].recovery.request(now, "operator")
        safety_inputs = self.pending_safety
        self.pending_safety = [[], []]
        safety_events = [[], []]
        reset_tick = [False, False]
        if recorded is not None:
            if recorded["tick"] != tick or len(recorded["commands"]) != 2:
                raise ValueError("Invalid replay input sequence")
            types = {"pwm": MotorCommand,"speed": WheelSpeed}
            if self.supervisors:
                safety_inputs = recorded["safety_inputs"]
            else:
                self.commands = [types[mode](left,right) for mode,left,right in recorded["commands"]]
        for i, supervisor in enumerate(self.supervisors):
            supervisor.advance(now, safety_events[i])
            for action in safety_inputs[i]:
                supervisor.apply(action, now, safety_events[i])
                if action[0] == "reset":
                    reset_tick[i] = True
                    self.last_manual_stamp[i] = self.manual.stamps.get(i)
            self.commands[i] = supervisor.command
        for task in ("navigation_hz","control_hz","pid_hz"):
            if not w.schedule.due(task,tick):
                continue
            dt = (tick-self.last[task])/c["rate"] if task in self.last else 1/c[task]
            self.last[task] = tick
            for i,controller in enumerate(self.controllers):
                if self.supervisors:
                    if task != "pid_hz" and not reset_tick[i]:
                        start = len(safety_inputs[i])
                        self._control_cycle(i, controller, task, dt, now, safety_inputs[i])
                        for action in safety_inputs[i][start:]:
                            self.supervisors[i].apply(action, now, safety_events[i])
                        self.commands[i] = self.supervisors[i].command
                    continue
                if task == "navigation_hz" and hasattr(controller,"plan"):
                    controller.plan(w.observation(i),dt)
                if task == "control_hz":
                    self.commands[i] = (self.manual[i] if i in self.manual else
                                        controller.update(w.observation(i),dt))
            if task == "pid_hz":
                for i,cmd in enumerate(self.commands):
                    if isinstance(cmd,WheelSpeed):
                        car = w.cars[i]
                        scales = car.free_speeds if w.vehicles and c.get("reviewed_dynamics") else (None,None)
                        self.pwm[i] = tuple(loop.update(target,speed,dt,car.c,scale) for loop,target,speed,scale in
                                            zip(self.loops[i],(cmd.left,cmd.right),w.measured_speed[i],scales))
        for i,cmd in enumerate(self.commands):
            if isinstance(cmd,MotorCommand):
                self.pwm[i] = (cmd.left_pwm,cmd.right_pwm)
                self.loops[i] = [SpeedLoop(),SpeedLoop()]
        if not w.match.round and w.match.tick >= round(w.match.duration*c["rate"]):
            self.pwm = [(0.,0.)]*2
        row = dict(tick=tick,time_s=tick/c["rate"],commands=list(map(pack,self.commands)),
                   pwm=[list(pair) for pair in self.pwm])
        if self.supervisors:
            row.update(safety_inputs=safety_inputs, safety_events=safety_events)
            # A fault takes effect even between two motor-task latch ticks.
            for i, supervisor in enumerate(self.supervisors):
                if supervisor.state != "active" and w.vehicles:
                    w.cars[i].duty = (0., 0.)
        if recorded is not None and "motion_status" in recorded:
            self.playback_motion = recorded["motion_status"]
            row.update(motion_status=self.playback_motion, motion_events=recorded["motion_events"])
        elif any(self.motions) or self.motion_events:
            for i,job in enumerate(self.motions):
                if job and self.supervisors[i].state == "fault" and job.status()["state"] == "running":
                    job.cancel(self.supervisors[i].reason)
            row.update(motion_status=[self.motion_status(i) for i in range(2)], motion_events=self.motion_events)
        self.motion_events = []
        if any(w.cameras):
            from dataclasses import asdict
            frames = {}
            for i, camera in enumerate(w.cameras):
                frame = camera.frame if camera else None
                if frame and camera.delivery_tick == tick:
                    frames[str(i)] = dict(timestamp=frame.timestamp, available_time=frame.available_time,
                                          pieces=[asdict(p) for p in frame.pieces])
            if frames:
                row["camera_frames"] = frames
        if requests:
            row['relocalize'] = requests
        if recorded is not None and row != recorded:
            raise ValueError(f"Replay diverged at tick {tick}")
        old_round = w.match.round
        w.step(self.pwm)
        if old_round != w.match.round:
            self.reset_control()
        return row
