"""Observation-only approach geometry and staged transport for V2.3.6."""
import heapq
import math

from piece_push import PiecePush, clearance, wrap


class PushMotion236(PiecePush):
    def __init__(self, drive, side, c, outline, speed, now, settings):
        super().__init__(drive, side, c, outline, speed, now)
        self.settings = settings
        self.variant = settings.get("variant", "E")
        self.enhanced_motion = self.variant in ("C", "E")
        self.obstacle_aware = self.variant in ("D", "E")
        self.center_goal = self.goal
        self.front = c["length"]/2
        self.rails = list(zip(outline, outline[1:]))
        self.rail_radius = c["bumper_radius"]
        self.hull = [(x, y, 0.) for x in (-self.front,self.front)
                     for y in (-self.half_width,self.half_width)]
        self.hull.extend((x,y,self.rail_radius) for x,y in outline)
        self.push_width = max([self.half_width] + [abs(y)+c["bumper_radius"] for _, y in outline])
        self.speeds = {k: min(settings.get(k, v), *drive.limits) for k, v in dict(
            free_speed=350., approach_speed=320., contact_speed=100., push_speed=speed,
            goal_speed=100.).items()}
        self.visible_others = []
        self.channel, self.blockers = "clear", 0
        self.speed_stage = ""
        self.centered = False
        self.raw = None
        self.pose = None
        self.push_checkpoint = None

    def approach_obstacles(self):
        return self.visible_others

    def observed_sides(self):
        return {}

    def contact_gap(self, forward, lateral):
        p = (forward, lateral)
        body = math.hypot(max(0., abs(forward)-self.front),
                          max(0., abs(lateral)-self.half_width))
        surfaces = [clearance(a, b, p)-self.rail_radius for a,b in self.rails]
        return min([body, *surfaces])-self.radius

    def oriented_inside(self, xy, heading):
        cs, sn = math.cos(heading), math.sin(heading)
        for x,y,r in self.hull:
            wx, wy = xy[0]+x*cs-y*sn, xy[1]+x*sn+y*cs
            if not (r+4 <= wx <= self.width-r-4 and r+4 <= wy <= self.height-r-4):
                return False
        return True

    def reverse_clear(self, pose, distance, discs):
        """Check the straight swept chassis box and each open bumper capsule."""
        x,y,h = pose
        cs,sn = math.cos(h),math.sin(h)
        end = x-distance*cs,y-distance*sn
        if not self.oriented_inside((x,y),h) or not self.oriented_inside(end,h):
            return False
        for px,py in discs:
            dx,dy = px-x,py-y
            u,v = dx*cs+dy*sn,dy*cs-dx*sn
            # In vehicle coordinates a stationary disc travels forward.
            a,b = (u,v),(u+distance,v)
            side_gap = max(0.,abs(v)-self.half_width)
            first = math.hypot(max(0.,abs(u)-self.front),side_gap)
            swept = math.hypot(max(0.,-self.front-b[0],u-self.front),side_gap)
            # Allow release of an already touching disc when the gap cannot shrink.
            if swept < min(first,self.radius+5)-1e-6:
                return False
            for c,d in self.rails:
                cross = False
                if (c[1]>v)!=(d[1]>v):
                    ix = c[0]+(v-c[1])*(d[0]-c[0])/(d[1]-c[1])
                    cross = u<=ix<=b[0]
                first = clearance(c,d,a)
                swept = 0. if cross else min(first,clearance(c,d,b),clearance(a,b,c),clearance(a,b,d))
                if swept < min(first,self.radius+self.rail_radius+5)-1e-6:
                    return False
        return True

    def straight_exit(self, obs, dt):
        xy, h = self.pose[:2], self.pose[2]
        if self.phase == "PLAN":
            self.exit_direction = None
            for distance in range(20, 241, 10):
                for sign in (1, -1):
                    end = xy[0]+sign*distance*math.cos(h), xy[1]+sign*distance*math.sin(h)
                    if self.inside(end) and self.oriented_inside(end,h):
                        self.exit_direction = sign
                        break
                if self.exit_direction:
                    break
            if self.exit_direction is None:
                return self.fail("no_safe_approach")
            self.exit_heading = h
            return self.change("CLEAR_START", obs.time)
        if self.inside(xy):
            return self.change("PLAN", obs.time)
        ahead = (xy[0]+self.exit_direction*35*math.cos(h),
                 xy[1]+self.exit_direction*35*math.sin(h))
        discs = [self.point, *self.approach_obstacles()]
        if (obs.time-self.since > 4 or abs(wrap(h-self.exit_heading)) > math.radians(5)
                or not self.oriented_inside(xy,h) or not self.oriented_inside(ahead,h)
                or any(clearance(xy,ahead,p) < self.exclusion for p in discs)):
            return self.fail("no_safe_approach")
        self.speed_stage = "approach"
        return super().velocity(self.exit_direction*65., 0, dt)

    def channel_risk(self, point, goal, others):
        """Count discs in the forward swept strip. One glancing disc is low risk."""
        length = math.dist(point, goal)
        if length < 1e-6:
            return "clear", 0
        ux, uy = (goal[0]-point[0])/length, (goal[1]-point[1])/length
        offsets = []
        sides = self.observed_sides()
        members = []
        near_opposing = 0
        for x, y in others:
            dx, dy = x-point[0], y-point[1]
            forward = dx*ux + dy*uy
            lateral = abs(dx*uy - dy*ux)
            if 0 < forward < length+self.radius and lateral < self.push_width+self.radius+15:
                offsets.append(lateral)
                members.append(sides.get((x,y)))
                if forward<180 and lateral<self.half_width and members[-1] not in (None,self.team):
                    near_opposing += 1
        if not offsets:
            return "clear", 0
        # A small train of discs can roll ahead of the plate. A deep cluster
        # or an on-axis opposing disc is a reason to try another lane.
        known = all(side is not None for side in members)
        high = near_opposing>=3 or (not known and min(offsets)<1.5*self.radius)
        return ("high" if high else "low"), len(offsets)

    @property
    def exclusion(self):
        return self.body_radius + self.radius + 40.

    def segment_clear(self, a, b, discs, tracking=False):
        if not self.inside(a) or not self.inside(b):
            return False
        preferred = self.exclusion - (18 if tracking else 0)
        minimum = self.body_radius+self.radius+5
        for p in discs:
            start = math.dist(a,p)
            limit = preferred
            if start<preferred:
                # Already inside the extra planning margin. Only travel outward
                # while the complete rotation envelope remains clear.
                if start<minimum or math.dist(b,p)<start:
                    return False
                limit = start-1e-6
            if clearance(a,b,p)<limit:
                return False
        return True

    def graph_path(self, start, pre, discs):
        if not self.inside(start) or not self.inside(pre):
            return []
        if any(math.dist(pre,p)<self.exclusion or
               math.dist(start,p)<self.body_radius+self.radius+5 for p in discs):
            return []
        if self.segment_clear(start, pre, discs):
            return [pre]
        nodes = [start, pre]
        for x, y in discs:
            for i in range(16):
                a = i*math.tau/16
                p = x+self.standoff*math.cos(a), y+self.standoff*math.sin(a)
                if self.inside(p) and all(math.dist(p, q) >= self.exclusion for q in discs):
                    nodes.append(p)
        queue = [(0., 0)]
        costs, parents = {0: 0.}, {}
        while queue:
            cost, i = heapq.heappop(queue)
            if cost > costs[i]:
                continue
            if i == 1:
                path = []
                while i:
                    path.append(nodes[i])
                    i = parents[i]
                return path[::-1]
            for j, p in enumerate(nodes):
                trial = cost+math.dist(nodes[i], p)
                if trial < costs.get(j, math.inf) and self.segment_clear(nodes[i], p, discs):
                    costs[j], parents[j] = trial, i
                    heapq.heappush(queue, (trial, j))
        return []

    def route(self, start):
        if not self.obstacle_aware:
            return super().route(start)
        others = list(self.approach_obstacles())
        discs = [self.point, *others]
        options = []
        span = max(0., self.goal_width/2-self.radius-40.)
        for offset in (0., span*.55, -span*.55, span, -span):
            goal = self.center_goal[0], self.center_goal[1]+offset
            h = math.atan2(goal[1]-self.point[1], goal[0]-self.point[0])
            pre = self.point[0]-self.standoff*math.cos(h), self.point[1]-self.standoff*math.sin(h)
            risk, count = self.channel_risk(self.point, goal, others)
            if risk == "high":
                continue
            path = self.graph_path(start, pre, discs)
            if path:
                length = sum(math.dist(a,b) for a,b in zip([start]+path, path))
                options.append((count, length+abs(offset)*.8, abs(offset), goal, h, pre, path, risk))
                if offset == 0 and count == 0:
                    break
        if not options:
            self.channel, self.blockers = self.channel_risk(self.point, self.center_goal, others)
            return []
        self.blockers, _, _, self.goal, self.direction, self.pre, path, self.channel = min(options)
        return path

    def waypoint(self, now):
        if not self.enhanced_motion:
            return super().waypoint(now)
        self.target = self.path[self.index]
        self.drive.go_to_pose(*self.target, algorithm="continuous", now=now,
                              speed=self.speeds["free_speed"], turn_speed=110.)

    def guide(self, obs):
        """Use visible shortcuts and carry velocity through intermediate waypoints."""
        xy = obs.navigation_pose[:2]
        discs = [self.planned_piece]
        if self.obstacle_aware:
            discs.extend(self.approach_obstacles())
        final = len(self.path)-1
        while self.index < final and self.segment_clear(xy, self.path[self.index+1], discs):
            self.index += 1
        target = self.path[self.index]
        if not self.segment_clear(xy, target, discs, tracking=True):
            return False
        distance = math.dist(xy, target)
        free = self.speeds["free_speed"]
        lookahead = min(155., max(65., abs(self.drive.v)*.40))
        # Round the bend only as far as the current line of sight permits.
        if self.index < final and distance < lookahead:
            nxt = self.path[self.index+1]
            span = math.dist(target, nxt)
            fraction = min(1., (lookahead-distance)/max(1., span))
            rounded = tuple(a+(b-a)*fraction for a,b in zip(target,nxt))
            if self.segment_clear(xy, rounded, discs):
                target = rounded
        direction = math.atan2(target[1]-xy[1], target[0]-xy[0])
        turn = abs(wrap(direction-obs.navigation_pose[2]))
        curvature = 2*abs(math.sin(turn))/max(35., math.dist(xy, target))
        cap = min(free, math.sqrt(480./max(.0001, curvature)))
        self.speed_stage = "free"
        if math.dist(xy,self.pre) < 260:
            self.speed_stage = "approach"
            cap = min(cap, self.speeds["approach_speed"])
        row = self.drive.actions[0]
        row.update(x=target[0], y=target[1], speed=cap)
        if self.index == final:
            row["angle"] = math.degrees(self.direction)
        self.target = target
        return True

    def update(self, obs, dt):
        self.pose = obs.navigation_pose
        if self.phase!="PUSH":
            self.push_checkpoint = None
        self.visible_others = [(t.x,t.y) for t in obs.piece_tracks
                               if t.track_id != self.selected and 0 <= obs.time-t.timestamp <= 1.]
        if (self.state == "running" and self.variant in ("C","D","E") and
                (self.phase == "CLEAR_START" or self.phase == "PLAN" and not self.inside(self.pose[:2]))
                and not self.drive._health(obs, True) and self.lost_since is None):
            self.now = obs.time
            return self.straight_exit(obs, dt)
        if self.phase == "CLEAR_START" and self.drive._health(obs, True):
            if self.lost_since is None:
                self.lost_since = obs.time
            self.drive.v = self.drive.w = 0.
            if obs.time-self.lost_since > 3:
                return self.fail("waiting_localization_or_feedback")
            from piece_search import STOP
            return STOP
        if (self.phase == "APPROACH" and self.state == "running" and obs.localization_health == "fresh"
                and self.lost_since is None and self.drive.state == "running"
                and obs.imu_health and obs.imu_health.state == "fresh"
                and obs.encoder_health and obs.encoder_health.state == "fresh"):
            if self.enhanced_motion:
                if not self.guide(obs):
                    if not self.inside(self.pose[:2]):
                        return self.fail("wall_clearance")
                    return self.change("PLAN", obs.time)
            elif self.obstacle_aware and not self.segment_clear(
                    self.pose[:2], self.path[self.index], self.approach_obstacles()):
                return self.change("PLAN", obs.time)
        return super().update(obs, dt)

    def observe(self, obs):
        self.raw = super().observe(obs)
        return self.raw

    def velocity(self, v, w, dt):
        raw = self.raw
        fresh = (raw is not None and self.now-raw.timestamp <= .14 and self.seen_from is not None
                 and math.dist(self.pose[:2],self.seen_from)<=25)
        if self.phase=="PUSH" and not fresh:
            # Apply the blind command ceiling immediately, including when the
            # preceding fresh frame allowed a much higher ramped setpoint.
            self.drive.v = min(40.,self.drive.v)
            self.drive.w = 0.
            return super().velocity(min(40.,v),0.,dt)
        if self.phase == "PUSH" and fresh:
            others = self.approach_obstacles() if self.obstacle_aware else ()
            self.channel, self.blockers = self.channel_risk(self.point, self.goal, others)
            if self.obstacle_aware:
                if self.push_checkpoint is None or math.dist(self.point,self.push_checkpoint[1])>=30:
                    self.push_checkpoint = self.now,self.point
                elif self.now-self.push_checkpoint[0]>(2 if self.channel=="high" else 4):
                    return self.fail("blocked_push_channel" if self.channel=="high" else "no_observed_push_progress")
            if self.enhanced_motion:
                remaining = max(0., (self.width-self.point[0] if self.team else self.point[0])
                                - self.depth + self.radius+12)
                gap = self.contact_gap(raw.forward_mm, raw.lateral_mm)
                stage = "approach" if gap > 55 else "contact" if gap > 12 else "push"
                if remaining < 180:
                    stage = "goal"
                self.speed_stage = stage
                cap = self.speeds[stage+"_speed"]
                # Enter the deadband at a smaller offset than needed to leave it.
                threshold = self.settings.get("deadband_mm", 6.)
                if self.centered:
                    threshold += self.settings.get("hysteresis_mm", 4.)
                self.centered = abs(raw.lateral_mm) <= threshold
                bearing = 0. if self.centered else math.degrees(math.atan2(raw.lateral_mm,raw.forward_mm))
                yaw = math.degrees(wrap(self.direction-self.pose[2]))
                w = 1.9*bearing + 1.8*yaw
                quality = raw.confidence*max(.30, 1.-abs(raw.lateral_mm)/self.half_width*.60-abs(yaw)/120)
                latency_distance = max(0.,self.drive.v)*(self.now-raw.timestamp+.05)
                v = min(cap, math.sqrt(2*260*max(12,remaining-latency_distance))) * quality
            if self.channel == "low":
                v = min(v, self.speeds["contact_speed"])
            elif self.channel == "high":
                # Once engaged, moving discs can bunch up around the target.
                # Creep while its fresh measured position still advances.
                v = min(v,65.)
        return super().velocity(v, w, dt)

    def status(self):
        return dict(super().status(), channel=self.channel, blocker_count=self.blockers,
                    channel_start=self.point, channel_end=self.goal,
                    channel_half_width=self.push_width+self.radius+15,
                    channel_end_margin=self.radius, channel_risk=self.channel,
                    speed_stage=self.speed_stage, waypoint_index=self.index)
