"""Single-piece transport using observations and static chassis/field dimensions only."""
import heapq
import math

from piece_search import PieceSearch, STOP

def wrap(a):
    return math.remainder(a, math.tau)


def clearance(a, b, point):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx+dy*dy
    t = min(1., max(0., ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length2)) if length2 else 0.
    return math.dist(point,(a[0]+t*dx,a[1]+t*dy))


class PiecePush:
    def __init__(self, drive, side, c, outline, speed, now):
        if not math.isfinite(speed) or not 0 < speed <= min(drive.limits):
            raise ValueError("Push speed must be positive and within both wheel limits")
        self.drive, self.team, self.speed = drive, side, speed
        self.width, self.height = c["width"],c["height"]
        self.depth, self.goal_width = c["goal_depth"],c["goal_width"]
        self.radius, self.half_width = c["diameter"]/2,c["breadth"]/2
        self.body_radius = max([math.hypot(c["length"],c["breadth"])/2]+
                               [math.hypot(x,y)+c["bumper_radius"] for x,y in outline])
        nose = max([c["length"]/2]+[x+c["bumper_radius"] for x,_ in outline])
        self.standoff = max(nose+self.radius+100,self.body_radius+self.radius+90)
        self.goal = (self.width-self.depth/2 if side else self.depth/2,self.height/2)
        self.search = PieceSearch(drive,side,(self.width/2,self.height/2),side,self.standoff,now)
        self.state, self.phase, self.reason = "running","SEARCH",""
        self.started = self.since = self.now = now
        self.selected = self.point = self.last_seen = self.seen_from = None
        self.target = self.pre = self.direction = self.lateral = None
        self.path, self.index = [],0
        self.route_origin = None
        self.lost_since = self.failure_phase = self.retreat_from = None
        self.retries = self.recaptured = self.slips = self.verify_count = 0
        self.verify_stamp = None
        self.selected_kind = None
        self.other_tracks = set()

    def status(self):
        return dict(action="piece_push",state=self.state,phase=self.phase,reason=self.reason,
                    failure_phase=self.failure_phase,selected=self.selected,search_goal=self.target,
                    piece=self.point,pre=self.pre,path=list(self.path),route_origin=self.route_origin,
                    direction=self.direction,
                    lateral=self.lateral,elapsed=self.now-self.started,target_v=self.drive.v,
                    target_omega=self.drive.w,retries=self.retries,recaptured=self.recaptured,slips=self.slips)

    def change(self, phase, now):
        self.phase, self.since = phase, now
        self.drive.cancel()
        self.drive.v = self.drive.w = 0.
        return STOP

    def cancel(self, reason="cancelled"):
        if self.state=="running":
            self.failure_phase,self.state,self.reason=self.phase,"cancelled",reason
            self.change("FAILED",self.now)
        return STOP

    def fail(self, reason):
        self.failure_phase,self.reason,self.state = self.phase,reason,"failed"
        return self.change("FAILED",self.now)

    def inside(self, p):
        r=self.body_radius+4
        return r<=p[0]<=self.width-r and r<=p[1]<=self.height-r

    def in_goal(self, p):
        depth = self.width-p[0] if self.team else p[0]
        r=self.radius+12
        return r < depth < self.depth-r and abs(p[1]-self.height/2)+r < self.goal_width/2

    def route(self, start):
        x,y = self.point
        h=math.atan2(self.goal[1]-y,self.goal[0]-x)
        self.direction=h
        self.pre=(x-self.standoff*math.cos(h),y-self.standoff*math.sin(h))
        radius=self.body_radius+self.radius+40
        if not self.inside(start) or not self.inside(self.pre) or math.dist(start,self.point)<radius:
            return []
        # Visibility graph around the disc enlarged by the vehicle's rotation envelope.
        nodes=[start,self.pre]
        for i in range(16):
            a=i*math.tau/16
            p=(x+self.standoff*math.cos(a),y+self.standoff*math.sin(a))
            if self.inside(p): nodes.append(p)
        queue=[(0.,0,[])]
        visited=set()
        while queue:
            cost,i,path=heapq.heappop(queue)
            if i in visited: continue
            visited.add(i)
            if i==1: return path
            for j,p in enumerate(nodes):
                if j not in visited and clearance(nodes[i],p,self.point)>=radius:
                    heapq.heappush(queue,(cost+math.dist(nodes[i],p),j,path+[p]))
        return []

    def waypoint(self, now):
        self.target=self.path[self.index]
        final=self.index==len(self.path)-1
        self.drive.go_to_pose(*self.target,heading=math.degrees(self.direction) if final else None,
                              now=now,speed=240,turn_speed=100)

    def observe(self, obs):
        frame=obs.camera
        if frame is None or not 0<=obs.time-frame.timestamp<=.22: return None
        tracks=[t for t in obs.piece_tracks if t.team==self.team and t.timestamp==frame.timestamp]
        t=next((t for t in tracks if t.track_id==self.selected),None)
        if t is None and self.point is not None:
            nearby=[t for t in tracks if t.track_id not in self.other_tracks
                    and t.kind==self.selected_kind and math.dist((t.x,t.y),self.point)<120]
            if len(nearby)==1: t=nearby[0]
        if t is None: return None
        raw=t.observation
        if raw is None:
            # Older adapters supply tracks without their associated camera detection.
            matches=[p for p in frame.pieces if p.team==t.team and p.kind==t.kind]
            if len(matches)!=1 or sum(other.kind==t.kind for other in tracks)!=1: return None
            raw=matches[0]
        if raw.confidence<.5 or raw.timestamp!=frame.timestamp: return None
        self.other_tracks.update(other.track_id for other in tracks if other.track_id!=t.track_id)
        if self.selected_kind is None: self.selected_kind=t.kind
        self.selected,self.point=t.track_id,(t.x,t.y)
        if t.timestamp!=self.last_seen:
            self.last_seen,self.seen_from=t.timestamp,obs.navigation_pose[:2]
        self.lateral=raw.lateral_mm
        return raw

    def reacquire(self, reason, obs):
        if self.retries>=4: return self.fail(reason)
        self.retries+=1
        self.reason=reason
        self.retreat_from=obs.navigation_pose[:2]
        return self.change("REACQUIRE",obs.time)

    def velocity(self,v,w,dt):
        return self.drive._wheel_command(v,max(-95.,min(95.,w)),dt,400.,220.)

    def update(self,obs,dt):
        if self.state!="running": return STOP
        self.now=obs.time
        if self.now-self.started>100: return self.fail("task_timeout")
        pose=obs.navigation_pose
        if (obs.localization_health!="fresh" or not obs.imu_health or obs.imu_health.state!="fresh"
                or not obs.encoder_health or obs.encoder_health.state!="fresh"):
            if self.lost_since is None: self.lost_since=obs.time
            self.reason="waiting_localization_or_feedback"
            self.drive.v=self.drive.w=0.
            if obs.time-self.lost_since>3: return self.fail(self.reason)
            return STOP
        if self.lost_since is not None:
            self.lost_since=None
            if self.point is not None: return self.reacquire("localization_restored",obs)
            self.search.commanded=False
        if self.phase=="SEARCH":
            cmd=self.search.update(obs,dt)
            if self.search.selected is not None:
                self.selected=self.search.selected
                return self.change("SELECT",obs.time)
            if self.search.state!="running": return self.fail(self.search.reason)
            return cmd
        raw=self.observe(obs)
        if self.phase=="SELECT":
            if raw: return self.change("PLAN",obs.time)
            if obs.time-self.since>1: return self.fail("selection_expired")
            return STOP
        if self.phase=="PLAN":
            if self.in_goal(self.point):
                return self.begin_verify(obs)
            self.path=self.route(pose[:2])
            if not self.path: return self.fail("no_safe_approach")
            self.planned_piece=self.point
            self.route_origin=pose[:2]
            self.index=0
            self.change("APPROACH",obs.time)
            self.waypoint(obs.time)
            return STOP
        if self.phase=="APPROACH":
            if obs.time-self.last_seen>28: return self.reacquire("approach_memory_expired",obs)
            if not self.inside(pose[:2]): return self.fail("wall_clearance")
            if raw and math.dist(self.point,self.planned_piece)>35:
                return self.change("PLAN",obs.time)
            cmd=self.drive.update(obs,dt)
            if self.drive.state=="completed":
                self.index+=1
                if self.index==len(self.path): return self.change("ALIGN",obs.time)
                self.waypoint(obs.time)
            elif self.drive.state!="running": return self.fail(self.drive.reason)
            return cmd
        if self.phase=="REACQUIRE":
            age=obs.time-self.since
            if self.retreat_from and math.dist(pose[:2],self.retreat_from)<110 and age<2.2:
                near=math.dist(pose[:2],self.point)<self.standoff+15
                back=(pose[0]-60*math.cos(pose[2]),pose[1]-60*math.sin(pose[2]))
                if near and self.inside(back): return self.velocity(-65,0,dt)
            self.retreat_from=None
            if raw:
                self.recaptured+=1
                self.reason=""
                return self.change("PLAN",obs.time)
            if age>8:
                return self.fail("locked_target_lost")
            if not self.inside(pose[:2]): return self.fail("wall_clearance")
            bearing=math.atan2(self.point[1]-pose[1],self.point[0]-pose[0])
            offset=0 if age<3 else math.radians(35 if age<5 else -35)
            return self.velocity(0,2*math.degrees(wrap(bearing+offset-pose[2])),dt)
        if self.phase=="VERIFY":
            if raw and raw.timestamp>=self.since+.3 and raw.timestamp!=self.verify_stamp:
                self.verify_stamp=raw.timestamp
                if not self.in_goal(self.point):
                    return self.reacquire("outside_goal_after_stop",obs)
                self.verify_count+=1
                if self.verify_count>=3:
                    self.state,self.reason="completed","visually_confirmed_goal"
                    self.change("COMPLETED",obs.time)
            if self.state=="running" and obs.time-self.since>1.5:
                return self.reacquire("unconfirmed_goal",obs)
            return STOP
        if self.phase=="PUSH" and raw and (obs.time-raw.timestamp>.14 or
                                          math.dist(pose[:2],self.seen_from)>25):
            raw=None
        if not raw:
            # Allow only a short approach at reduced speed under a missing image.
            if (self.phase=="PUSH" and obs.time-self.last_seen<.28
                    and math.dist(pose[:2],self.seen_from)<25):
                return self.velocity(min(40,self.speed),0,dt)
            return self.reacquire("visual_contact_lost",obs)
        bearing=math.degrees(math.atan2(raw.lateral_mm,raw.forward_mm))
        push_h=math.atan2(self.goal[1]-self.point[1],self.goal[0]-self.point[0])
        self.direction=push_h
        yaw=math.degrees(wrap(push_h-pose[2]))
        if self.phase=="ALIGN":
            if abs(bearing)<3 and abs(yaw)<12:
                return self.change("PUSH",obs.time)
            if obs.time-self.since>3: return self.reacquire("alignment_error",obs)
            return self.velocity(0,3*bearing,dt)
        if self.in_goal(self.point): return self.begin_verify(obs)
        if abs(raw.lateral_mm)>self.half_width*.80 or abs(bearing)>30:
            self.slips+=1
            return self.reacquire("piece_slipped",obs)
        forward=(pose[0]+25*math.cos(pose[2]),pose[1]+25*math.sin(pose[2]))
        if not self.inside(forward): return self.fail("wall_clearance")
        alignment=max(.3,1-abs(bearing)/35-abs(yaw)/140)
        return self.velocity(self.speed*alignment*raw.confidence,2.5*bearing+.45*yaw,dt)

    def begin_verify(self,obs):
        self.verify_count=0
        self.verify_stamp=None
        return self.change("VERIFY",obs.time)
