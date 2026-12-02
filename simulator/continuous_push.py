"""Observation-only multi-piece scheduling for V2.3.6 transport experiments."""
from collections import Counter
from dataclasses import dataclass, replace
import math

from piece_search import STOP
from push_motion236 import PushMotion236


STRATEGIES = ("nearest", "easiest", "value", "gain")
VARIANTS = tuple("ABCDE")


@dataclass
class RememberedPiece:
    id: int
    track_id: int
    team: int
    kind: int
    x: float
    y: float
    stamp: float
    confidence: float
    state: str = "available"
    failures: int = 0
    retry_at: float = 0.
    goal_frames: int = 0
    skipped_from: tuple | None = None

    @property
    def xy(self):
        return (self.x, self.y)


class ContinuousPush:
    def __init__(self, drive, side, c, outline, speed, now, settings):
        self.settings = dict(settings)
        self.variant = self.settings.get("variant", self.settings.get("group", "E"))
        self.strategy = self.settings.get("strategy", "gain")
        if self.variant not in VARIANTS or self.strategy not in STRATEGIES:
            raise ValueError("Unknown transport variant or selection strategy")
        self.settings["variant"] = self.variant
        self.multi = self.variant in ("D", "E")
        self.args = (drive, side, c, outline, speed)
        self.drive, self.team, self.points = drive, side, c["points"]
        self.started = self.now = now
        self.deadline = now + self.settings.get("duration_s", c["duration"])
        self.commit_s = self.settings.get("commit_s", 3.)
        self.fail_limit = self.settings.get("fail_limit", 2)
        if self.fail_limit < 1 or self.commit_s < 0 or self.deadline <= now:
            raise ValueError("Invalid mission timing or attempt limit")
        self.state, self.reason = "running", ""
        self.memory, self.events = {}, []
        self.active = None
        self.attempt_replans = 0
        self.until = self.resume_at = now
        self.release_from = None
        self.release_started = None
        self.next_release_check = now
        self.need_turn_space = False
        self.survey_goal = None
        self.survey_done = False
        self.scatter = c["scatter"]
        self.stages, self.counts = Counter(), Counter()
        self.moving = False
        self.job = self._new_job(now)
        self.queue = []
        self.map_view = []
        self.last_rank = -math.inf

    def _new_job(self, now):
        job = PushMotion236(*self.args, now, self.settings)
        if self.multi:
            job.approach_obstacles = self._other_positions
            job.observed_sides = self._observed_sides
        return job

    def _observed_sides(self):
        return {p.xy:p.team for p in self.memory.values() if self.now-p.stamp <= 30}

    def _other_positions(self):
        return [p.xy for p in self.memory.values() if p.id != self.active and self.now-p.stamp <= 30]

    @property
    def phase(self):
        if self.survey_goal is not None:
            return "SURVEY"
        return "RELEASE" if self.release_from is not None else self.job.phase

    def cancel(self, reason="cancelled"):
        if self.state == "running":
            self.state, self.reason = "cancelled", reason
            self.job.cancel(reason)
            self.release_from = None
            self.survey_goal = None
        return STOP

    def _survey(self, obs,dt):
        """View a dense deployment from the pushing side before committing."""
        pose = obs.navigation_pose
        job = self.job
        if self.survey_goal is None:
            if (self.survey_done or len(self.memory)<8 or self.now-self.started>3 or
                    not self._healthy(obs) or not job.inside(pose[:2])):
                return None
            margin = self.scatter/2 + job.body_radius + job.radius + 105
            cx,cy = job.width/2,job.height/2
            xy = (cx+(-margin if self.team else margin),cy+(-margin if pose[1]<cy else margin))
            self.survey_done = True
            if not job.segment_clear(pose[:2],xy,[p.xy for p in self.memory.values()]):
                return None
            self.survey_goal = xy
            if self.active is not None:
                self.memory[self.active].state = "available"
                self._event("switched","survey_dense_layout")
                self.active = None
            self.job.cancel("survey_dense_layout")
            self.job = self._new_job(self.now)
            heading = math.degrees(math.atan2(cy-xy[1],cx-xy[0]))
            self.drive.go_to_pose(*xy,heading=heading,algorithm="continuous" if job.enhanced_motion else "segmented",
                                  speed=job.speeds["free_speed"] if job.enhanced_motion else 240.,now=self.now)
        if (self._healthy(obs) and not job.segment_clear(pose[:2],self.survey_goal,self._other_positions(),tracking=True)):
            self.drive.cancel("survey_path_blocked")
        cmd = self.drive.update(obs,dt)
        if self.drive.state!="running" or self.now-self.started>24:
            self.survey_goal = None
            self.drive.cancel()
            self.job = self._new_job(self.now)
            self._rank(pose)
            return STOP
        return cmd

    def _event(self, event, reason="", piece=None):
        self.events.append(dict(time=round(self.now, 3), event=event,
                                id=self.active if piece is None else piece, reason=reason))

    def _remember(self, obs):
        frame = obs.camera
        if (frame is None or not 0 <= self.now-frame.timestamp <= .3 or
                getattr(self,"remembered_stamp",None) == frame.timestamp):
            return
        self.remembered_stamp = frame.timestamp
        tracks = [t for t in obs.piece_tracks if t.timestamp == frame.timestamp]
        # Reserve IDs present this frame before matching newly assigned map IDs.
        reserved = {t.track_id for t in tracks}
        known = {p.track_id:p for p in self.memory.values()}
        for t in tracks:
            confidence = t.observation.confidence if t.observation else .5
            if confidence < .5:
                continue
            p = known.get(t.track_id)
            if p and (p.kind != t.kind or p.team != t.team):
                p = None
            if p is None:
                near = sorted((math.dist((t.x,t.y), m.xy), m.id) for m in self.memory.values()
                              if m.team == t.team and m.kind == t.kind and m.track_id not in reserved)
                if near and near[0][0] < 110 and (len(near)==1 or near[1][0]-near[0][0]>25):
                    p = self.memory[near[0][1]]
                else:
                    uid = max(self.memory, default=0)+1
                    p = RememberedPiece(uid,t.track_id,t.team,t.kind,t.x,t.y,t.timestamp,confidence)
                    self.memory[uid] = p
            p.track_id, p.x, p.y, p.stamp, p.confidence = t.track_id,t.x,t.y,t.timestamp,confidence
            if (p.state=="skipped" and p.skipped_from and self.now >= p.retry_at
                    and math.dist(obs.navigation_pose[:2],p.skipped_from)>400):
                p.failures,p.state = 0,"available"
            p.goal_frames = p.goal_frames+1 if self.job.in_goal(p.xy) else 0
            if p.team==self.team and p.state not in ("scored","active") and p.goal_frames>=3:
                p.state = "scored"
                self._event("observed_in_goal","three_goal_frames",p.id)
            depth = self.job.width-p.x if self.team else p.x
            outside = (depth <= self.job.radius or depth >= self.job.depth-self.job.radius or
                       abs(p.y-self.job.height/2)+self.job.radius >= self.job.goal_width/2)
            if p.team == self.team and p.state == "scored" and outside:
                p.state, p.failures = "available", 0
                self._event("score_lost","observed_outside_goal",p.id)

    def _row(self, p, pose):
        goal = self.job.center_goal
        others = [q.xy for q in self.memory.values() if q.id!=p.id and self.now-q.stamp<=30]
        risk, blockers = self.job.channel_risk(p.xy, goal, others)
        distance = math.dist(p.xy, pose[:2])
        push = math.dist(p.xy, goal)
        heading = math.atan2(goal[1]-p.y,goal[0]-p.x)
        pre = (p.x-self.job.standoff*math.cos(heading),p.y-self.job.standoff*math.sin(heading))
        age = max(0.,self.now-p.stamp)
        approach_speed = self.job.speeds["approach_speed"] if self.job.enhanced_motion else 240
        push_speed = self.job.speeds["push_speed"] if self.job.enhanced_motion else self.job.speed
        approach_blocked = sum(math.dist(pre,xy)<self.job.exclusion for xy in others)
        ready = self.job.inside(pre) and not approach_blocked
        if not ready:
            span = self.job.goal_width/2-self.job.radius-40
            for dy in (span*.55,-span*.55,span,-span):
                direction=math.atan2(goal[1]+dy-p.y,goal[0]-p.x)
                point=(p.x-self.job.standoff*math.cos(direction),p.y-self.job.standoff*math.sin(direction))
                if self.job.inside(point) and all(math.dist(point,q)>=self.job.exclusion for q in others):
                    ready = True
                    break
        cost = (1 + math.dist(pose[:2],pre)/approach_speed + push/push_speed
                + abs(math.remainder(heading-pose[2],math.tau)) + min(age,20)*.12
                + 5*blockers + 4*p.failures + (0 if self.job.inside(pre) else 35)
                + (10 if risk=="high" else 0) + 15*approach_blocked)
        value = self.points[p.kind]
        return dict(id=p.id, track_id=p.track_id, team=p.team, kind=p.kind, x=p.x, y=p.y,
                    state=p.state, age_s=round(age,2), confidence=p.confidence,
                    value=value, distance_mm=distance, channel_risk=risk, blockers=blockers,
                    failures=p.failures, approach_available=ready, cost_s=cost, gain=value*p.confidence/cost)

    def _rank(self, pose):
        rows = [self._row(p, pose) for p in self.memory.values() if p.team==self.team
                and p.state in ("available","active") and self.now >= p.retry_at and self.now-p.stamp<=30]
        def key(row):
            score = {"nearest":row["distance_mm"], "easiest":row["cost_s"],
                     "value":-row["value"], "gain":-row["gain"]}[self.strategy]
            return (score, row["cost_s"], row["id"])
        self.queue = sorted(rows,key=key)
        a,b = self.job.point,self.job.goal
        length = math.dist(a,b) if a else 0.
        self.map_view = []
        for p in self.memory.values():
            if self.now-p.stamp>30:
                continue
            role = "outside"
            if p.id==self.active:
                role = "target"
            elif length:
                ux,uy = (b[0]-a[0])/length,(b[1]-a[1])/length
                dx,dy = p.x-a[0],p.y-a[1]
                if (0<dx*ux+dy*uy<length+self.job.radius and
                        abs(dx*uy-dy*ux)<self.job.push_width+self.job.radius+15):
                    role = "own" if p.team==self.team else "opponent"
            self.map_view.append((p.track_id,p.x,p.y,p.stamp,role))
        self.last_rank = self.now

    def _select(self, obs, row):
        p = self.memory[row["id"]]
        self.active, p.state = p.id, "active"
        self.until = self.now+self.commit_s
        self.attempt_replans = 0
        self.job.selected, self.job.point = p.track_id,p.xy
        self.job.selected_kind, self.job.last_seen = p.kind,p.stamp
        self.job.seen_from = obs.navigation_pose[:2]
        self.job.other_tracks = {m.track_id for m in self.memory.values() if m.id!=p.id}
        self.job.change("PLAN",self.now)
        self.counts["attempts"] += 1
        self._event("selected",self.strategy)
        row["state"] = "active"

    def _finish_attempt(self, obs):
        job = self.job
        p = self.memory.get(self.active)
        if job.state == "completed":
            self.counts["completed_tasks"] += 1
            self._event("confirmed",job.reason)
            if p:
                p.state = "scored"
                self.release_from = obs.navigation_pose[:2]
                self.release_started = self.now
                self.need_turn_space = False
        else:
            if p:
                self.counts["failed_tasks"] += 1
            self._event("failed" if p else "search_restart",job.reason)
            if p:
                p.failures += 1
                p.state = "skipped" if p.failures>=self.fail_limit else "available"
                p.retry_at = self.now+2.5
                if p.state == "skipped":
                    p.skipped_from = obs.navigation_pose[:2]
                    p.retry_at = self.now+12.
                    self._event("skipped",job.reason)
                if job.failure_phase in ("PUSH","VERIFY","REACQUIRE"):
                    self.release_from = obs.navigation_pose[:2]
                    self.release_started = self.now
                    self.need_turn_space = False
        for name in ("slips","retries","recaptured"):
            self.counts[name] += getattr(job,name)
        self.active = None
        self.job = self._new_job(self.now)
        self.resume_at = self.now + (.2 if p else 1.)
        self._rank(obs.navigation_pose)

    @staticmethod
    def _healthy(obs):
        return (obs.localization_health=="fresh" and obs.imu_health and obs.imu_health.state=="fresh"
                and obs.encoder_health and obs.encoder_health.state=="fresh")

    def update(self, obs, dt):
        if self.state != "running":
            return STOP
        old_phase = self.phase
        self.stages[old_phase] += max(0,obs.time-self.now)
        self.now = obs.time
        if self.now >= self.deadline:
            self.job.cancel("time_limit")
            self.state, self.reason = "completed", "time_limit"
            self._event("finished",self.reason)
            self.release_from = None
            return self._command(STOP)
        if self.multi:
            if self._healthy(obs):
                self._remember(obs)
            survey_cmd = self._survey(obs,dt)
            if survey_cmd is not None:
                return self._command(survey_cmd)
            if self.now-self.last_rank>=.25:
                self._rank(obs.navigation_pose)
            if self.release_from is not None:
                pose = obs.navigation_pose
                discs = self._other_positions()
                travel = math.dist(pose[:2],self.release_from)
                can_turn = self.job.inside(pose[:2]) and all(
                    math.dist(pose[:2],p)>=self.job.exclusion for p in discs)
                minimum = 0 if self.need_turn_space else 210
                if travel<360 and (travel<minimum or not can_turn) and self.now-self.release_started<7:
                    if self._healthy(obs) and self.job.reverse_clear(pose,45,discs):
                        return self._command(self.job.velocity(-75,0,dt))
                    self.drive.v = self.drive.w = 0.
                    return self._command(STOP)
                self.release_from = None
                self.need_turn_space = not can_turn
                self.next_release_check = self.now+2
                self.drive.cancel()
                return self._command(STOP)
            if self.now < self.resume_at:
                return self._command(STOP)
            if self.active is None and self._healthy(obs):
                pose = obs.navigation_pose
                discs = self._other_positions()
                turn_clear = self.job.segment_clear(pose[:2],pose[:2],discs,tracking=True)
                if turn_clear:
                    self.need_turn_space = False
                if (self.now>=self.next_release_check and not turn_clear
                        and self.release_started is not None
                        and self.job.reverse_clear(pose,45,discs)):
                    self.release_from,self.release_started = pose[:2],self.now
                    self.drive.cancel()
                    return self._command(STOP)
                candidate = next((row for row in self.queue if row["approach_available"]),None)
                if candidate is None and self.queue and not self.job.inside(obs.navigation_pose[:2]):
                    candidate = self.queue[0]
                if candidate:
                    self._select(obs,candidate)
                else:
                    # Patrol search stations without accidentally locking an excluded track.
                    obs = replace(obs,piece_tracks=())
            elif self.active is not None:
                p = self.memory[self.active]
                self.job.selected = p.track_id
                if self.job.phase=="APPROACH" and self.now > self.until and self.queue:
                    first = self.queue[0]
                    current = next((r for r in self.queue if r["id"]==p.id),None)
                    if (first["id"]!=p.id and first["approach_available"] and current and self.strategy=="gain"
                            and first["gain"]>2*current["gain"] and first["age_s"]<1):
                        self._event("switched","gain_doubled")
                        self.counts["selector_changes"] += 1
                        p.state = "available"
                        for name in ("slips","retries","recaptured"):
                            self.counts[name] += getattr(self.job,name)
                        self.job.cancel("higher_gain")
                        self.job = self._new_job(self.now)
                        self._select(obs,first)
        cmd = self.job.update(obs,dt)
        if (self.multi and self.active is None and self.job.state=="running" and self.job.phase=="SEARCH"
                and self.job.search.goal and self.job.search.station<len(self.job.search.stations)):
            xy = obs.navigation_pose[:2]
            if not self.job.segment_clear(xy,self.job.search.goal,self._other_positions(),tracking=True):
                # Observe from the current safe position when a search station lies across a cluster.
                self.job.search.goal = None
                self.job.search.stations[self.job.search.station] = (*xy,math.degrees(obs.navigation_pose[2]))
                self.job.search.commanded = False
                self.job.search.phase = "scan"
                self.drive.cancel()
                return self._command(STOP)
        if (self.multi and self.job.state=="running" and self.active is None and self.job.search.phase=="scan" and
                not self.job.segment_clear(obs.navigation_pose[:2],obs.navigation_pose[:2],self._other_positions(),tracking=True)):
            self.job.search.commanded=False
            self.drive.cancel()
            return self._command(STOP)
        if self.job.phase == "PLAN" and old_phase not in ("SEARCH","SELECT","PLAN"):
            self.counts["replans"] += 1
            self.attempt_replans += 1
            if self.multi and self.attempt_replans > 6:
                cmd = self.job.fail("replan_limit")
        if self.job.state != "running":
            if self.multi:
                self._finish_attempt(obs)
            else:
                self.state, self.reason = self.job.state,self.job.reason
                self.counts["completed_tasks" if self.state=="completed" else "failed_tasks"] += 1
                self._event(self.state,self.reason)
        return self._command(cmd)

    def _command(self, cmd):
        moving = bool(getattr(cmd,"left",0) or getattr(cmd,"right",0) or
                      getattr(cmd,"left_pwm",0) or getattr(cmd,"right_pwm",0))
        if self.moving and not moving:
            self.counts["stops"] += 1
        self.moving = moving
        return cmd

    def status(self):
        data = self.job.status()
        current = next((r for r in self.queue if r["id"]==self.active),None)
        data.update(action="continuous_push", state=self.state, phase=self.phase,
                    reason=self.reason or self.job.reason, elapsed=self.now-self.started,
                    variant=self.variant, strategy=self.strategy, queue=self.queue,
                    current_task=current, events=self.events.copy(),
                    observed_map=self.map_view,
                    stage_seconds=dict(self.stages), commitment_remaining_s=max(0,self.until-self.now),
                    channel_risk=current["channel_risk"] if current else data.get("channel_risk","clear"),
                    progress=sum(p.state=="scored" for p in self.memory.values()),
                    skipped=sum(p.state=="skipped" for p in self.memory.values()))
        for name in ("completed_tasks","failed_tasks","stops","selector_changes","replans","attempts"):
            data[name] = self.counts[name]
        for name in ("slips","retries","recaptured"):
            data[name] = self.counts[name]+getattr(self.job,name)
        data["reacquisitions"] = data["retries"]
        return data
