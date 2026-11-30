"""Stationary local relocalization using scan geometry and a previous trusted position."""
import math
from wall_localization import WallFix


class Recovery:
    def __init__(self, tracker, bridge_center=False, scan_continuity=False, center_history=False):
        self.bridge_center = bridge_center
        self.exit_stamp = None
        self.tracker = tracker
        self.state = "initializing"
        self.reason = self.detail = ""
        self.count = self.misses = self.confirmations = 0
        self.started = self.quiet = self.duration = self.candidate = None
        self.travel = 0.
        self.scan_continuity = scan_continuity
        self.provisional = None
        self.clean_frames = 0
        self.last_bad_feedback = -math.inf
        self.center_history = center_history
        self.center_state = "outside"
        self.branches = []
        self.cold_ambiguous = False
        self.stationary = False
        self.yaw_budget = 0.
        self.budget_anchor = None
        self.disagreement_since = None

    def motion_evidence(self, now, gyro, wheel_yaw, fresh, clipped, stationary, dt):
        self.stationary = stationary
        anchor = self.tracker.anchor
        if anchor and anchor[0].time != self.budget_anchor:
            self.budget_anchor = anchor[0].time
            self.yaw_budget = 0.
        if not stationary:
            self.yaw_budget += dt*(math.radians(2) + abs(gyro)*.10 + abs(wheel_yaw-gyro))
        if abs(wheel_yaw-gyro) > math.radians(80):
            if self.disagreement_since is None:
                self.disagreement_since = now
        else:
            self.disagreement_since = None
        slipping = self.disagreement_since is not None and now-self.disagreement_since >= .15
        # The accumulated budget disqualifies an old heading, not subsequent clean scans.
        if not fresh or clipped or slipping:
            self.last_bad_feedback = now

    def request(self, now, reason):
        if self.started is None:
            self.started, self.reason = now, reason
            self.quiet = None
        self.exit_stamp = None
        self.state = "waiting_still"
        self.confirmations = 0
        self.candidate = None

    def observe(self, now, speeds, gyro, clipped, fresh, dt):
        self.travel += abs(sum(speeds)/2)*dt
        if clipped or not fresh:
            self.last_bad_feedback = now
        if self.bridge_center and self.state == "crossing_center" and not fresh:
            self.request(now, "stale_motion_feedback")
        if clipped:
            self.request(now, "gyro_saturated")
        if fresh and not clipped and max(map(abs,speeds)) < 12 and abs(gyro) < math.radians(4):
            if self.quiet is None:
                self.quiet = now
        else:
            self.quiet = None
            if self.started is not None:
                self.request(now, self.reason)

    def status(self, now):
        status = dict(state=self.state, reason=self.reason, detail=self.detail, count=self.count,
                    elapsed_s=now-self.started if self.started is not None else self.duration)
        if self.center_history:
            status.update(center=self.center_state, candidates=self.branches, stationary=self.stationary,
                          yaw_budget_deg=math.degrees(self.yaw_budget))
        return status

    def center_match(self, frame, beams, odom):
        """Only a trusted physical motion history can distinguish symmetric scans."""
        time, anchor, loc = frame.time, self.tracker.anchor, self.tracker.locator
        prior = self.tracker.predict(anchor,odom) if anchor else odom
        self.branches = []
        central = max(abs(prior[0]-loc.width/2),abs(prior[1]-loc.height/2)) <= 300
        if not central and self.started is None and not self.cold_ambiguous:
            self.center_state = "outside"
            return None
        if self.started is not None and self.reason == "operator":
            return None
        fit = loc.locate(beams,time,prior,provisional=True)
        if fit.pose is None:
            self.center_state = fit.status
            if anchor and self.started is None:
                self.request(time,fit.status)
            return None
        x,y,h = fit.pose
        mirror = (loc.width-x,loc.height-y, math.remainder(h+math.pi,math.tau))
        if not anchor:
            if math.dist(mirror[:2],prior[:2]) <= 300:
                self.cold_ambiguous = True
            if not self.cold_ambiguous:
                return None
        valid = []
        for pose in (fit.pose,mirror):
            pos = math.dist(pose[:2],prior[:2])
            yaw = abs(math.degrees(math.remainder(pose[2]-prior[2],math.tau)))
            self.branches.append(dict(pose=list(pose),distance_mm=pos,yaw_deg=yaw))
            if pos <= 80 and yaw <= 10:
                valid.append(pose)
        age = time-anchor[0].time if anchor else 0.
        trusted = self.heading_trusted(time) and self.travel <= 180
        if anchor and valid and age <= .35:
            predicted_motion = math.dist(prior[:2],anchor[0].pose[:2])
            if math.dist(valid[0][:2],prior[:2]) > max(18.,.55*predicted_motion):
                trusted = False
                self.last_bad_feedback = time
        if trusted and len(valid)==1 and fit.support >= .80 and fit.rms_mm <= 20:
            pose = valid[0]
            x,y,_ = pose
            fix = WallFix(time,pose,(x,loc.width-x,y,loc.height-y),fit.support,fit.rms_mm,"ok")
            self.tracker.anchor, self.tracker.pending = (fix,odom), None
            if self.started is not None:
                self.count += 1
                self.duration = time-self.started
            self.started = self.provisional = self.candidate = self.exit_stamp = None
            self.misses = self.confirmations = self.clean_frames = self.travel = 0
            self.state, self.detail, self.reason = "tracking","history_confirmed",""
            self.center_state = "history_confirmed"
            return fix
        self.center_state = ("no_trusted_anchor" if not anchor else "motion_uncertain" if not trusted
                             else "candidate_rejected")
        if not anchor:
            return WallFix(time,None,None,fit.support,fit.rms_mm,"ambiguous_heading")
        if self.started is None:
            self.request(time,self.center_state)
        return None

    def heading_trusted(self, time):
        anchor = self.tracker.anchor
        return (anchor is not None and time > anchor[0].time > self.last_bad_feedback
                and self.yaw_budget + (time-anchor[0].time)*math.radians(1) <= math.radians(35))

    def track_center_exit(self, beams, time, odom):
        anchor = self.tracker.anchor
        age = time - anchor[0].time
        if not 0 < age <= 1.25:
            self.request(time, "center_timeout")
            return WallFix(time, None, None, 0., None, "center_timeout")

        prior = self.tracker.predict(anchor, odom)
        fix = self.tracker.locator.locate(beams, time, prior)
        if fix.status == "ambiguous_heading":
            self.exit_stamp = None
            return fix
        if (not fix.pose or math.dist(prior[:2], fix.pose[:2]) >= 80 or
                abs(math.remainder(prior[2]-fix.pose[2], math.tau)) >= math.radians(6)):
            self.request(time, "center_exit_mismatch")
            return WallFix(time, None, None, fix.support, fix.rms_mm, "center_exit_mismatch")

        # Two distinct scans must agree with short-term odometry after leaving the centre.
        if self.exit_stamp is None or time <= self.exit_stamp:
            if self.exit_stamp is None:
                self.exit_stamp = time
            return WallFix(time, None, None, fix.support, fix.rms_mm, "verifying_exit")
        self.tracker.anchor = fix, odom
        self.tracker.pending = None
        self.exit_stamp = None
        return fix

    def update(self, frame, compensated, odom):
        time = frame.time
        if self.center_history:
            fix = self.center_match(frame, compensated, odom)
            if fix is not None:
                return fix
            if self.cold_ambiguous and not self.tracker.anchor:
                return WallFix(time,None,None,0.,None,"no_trusted_anchor")
        if self.scan_continuity and (self.started is not None or self.state == "crossing_center"):
            fix = self.follow_scans(frame, compensated, odom)
            if fix is not None:
                return fix
        if self.started is None:
            if self.state == "crossing_center":
                fix = self.track_center_exit(compensated, time, odom)
                self.detail = fix.status
                if fix.pose is None:
                    return fix
            else:
                fix = self.tracker.update(compensated, time, odom)
            if fix.pose:
                self.provisional = None
                self.clean_frames = 0
                if self.misses:
                    self.detail = fix.status
                self.misses = 0
                self.travel = 0.
                self.state = "tracking"
            else:
                self.detail = fix.status
                self.misses += 1
                if self.bridge_center and self.tracker.anchor and fix.status == "ambiguous_heading":
                    self.state = "crossing_center"
                    self.exit_stamp = None
                elif self.tracker.anchor and self.misses >= 2:
                    self.request(time, fix.status)
            return fix

        def reject(detail):
            self.detail = detail
            self.confirmations = 0
            self.candidate = None
            return WallFix(time,None,None,0.,None,detail)

        if self.quiet is None or frame.times[0] < max(self.started,self.quiet)+.15:
            self.state = "waiting_still"
            return reject("waiting_still")
        self.state = "searching"
        if not self.tracker.anchor:
            return reject("no_trusted_anchor")
        anchor = self.tracker.anchor[0].pose
        loc = self.tracker.locator
        candidates = self.geometry(frame)
        radius = 180 + 1.5*self.travel
        viable = []
        ambiguous = False
        for fix in candidates:
            if fix.pose is None:
                ambiguous |= fix.status == "ambiguous_heading"
                continue
            x,y,h = fix.pose
            if math.dist((x,y),anchor[:2]) > radius:
                continue
            if math.dist((loc.width-x,loc.height-y),anchor[:2]) <= radius:
                if not self.center_history or not self.heading_trusted(time):
                    return reject("ambiguous_heading")
                predicted = self.tracker.predict(self.tracker.anchor,odom)
                if (math.dist((x,y),predicted[:2]) > min(radius,200)
                        or abs(math.remainder(h-predicted[2],math.tau)) > math.radians(10)):
                    continue
            if all(math.dist(fix.pose[:2],v.pose[:2]) > 50 or
                   abs(math.remainder(h-v.pose[2],math.tau)) > .08 for v in viable):
                viable.append(fix)
        if ambiguous or len(viable) != 1:
            return reject("ambiguous_heading" if ambiguous or viable else "no_local_candidate")
        fix = viable[0]
        old = self.candidate
        if old and old.time == time:
            return WallFix(time,None,None,0.,None,"duplicate_scan")
        if (old and 0 < time-old.time <= .5 and math.dist(old.pose[:2],fix.pose[:2]) < 35
                and abs(math.remainder(old.pose[2]-fix.pose[2],math.tau)) < math.radians(3)):
            self.confirmations += 1
        else:
            self.confirmations = 1
        self.candidate = fix
        if self.confirmations < 3:
            self.state = self.detail = "verifying"
            return WallFix(time,None,None,fix.support,fix.rms_mm,"verifying")
        self.tracker.anchor = fix,odom
        self.provisional = None
        self.clean_frames = 0
        self.tracker.pending = None
        self.count += 1
        self.duration = time-self.started
        self.started = None
        self.travel = 0.
        self.misses = 0
        self.state, self.detail = "tracking","recovered"
        return fix

    def follow_scans(self, frame, beams, odom):
        """Carry the last trusted branch across short scan intervals. Never seed from truth."""
        previous = self.provisional or self.tracker.anchor
        if previous is None or not 0 < frame.time-previous[0].time <= .24:
            self.clean_frames = 0
            return None
        prior = self.tracker.predict(previous, odom)
        loc = self.tracker.locator
        fit = loc.locate(beams, frame.time, prior, provisional=True)
        old = previous[0].pose
        if (not fit.pose or fit.support < .80 or fit.rms_mm > 20
                or math.dist(fit.pose[:2], old[:2]) > 125
                or abs(math.remainder(fit.pose[2]-old[2], math.tau)) > math.radians(65)
                or math.dist(fit.pose[:2], prior[:2]) > 65
                or abs(math.remainder(fit.pose[2]-prior[2], math.tau)) > math.radians(10)):
            self.clean_frames = 0
            return None
        self.provisional = fit, odom
        x,y,_ = fit.pose
        outside = math.hypot(loc.width-2*x, loc.height-2*y) > 300
        if (self.started is None or self.reason == "operator" or not outside
                or frame.times[0] <= max(self.started, self.last_bad_feedback)):
            self.clean_frames = 0
            return None
        self.clean_frames += 1
        if self.clean_frames < 3:
            return None
        self.tracker.anchor, self.tracker.pending = self.provisional, None
        self.duration = frame.time-self.started
        self.started = self.provisional = self.exit_stamp = self.candidate = None
        self.travel = self.clean_frames = self.confirmations = self.misses = 0
        self.count += 1
        self.state, self.detail = "tracking", "recovered_scan_continuity"
        return fit

    def geometry(self, frame):
        loc = self.tracker.locator
        mx,my,yaw = loc.mount
        beams = frame.beams[::max(1,math.ceil(len(frame.beams)/360))]
        points = [(mx+r*math.cos(a+yaw),my+r*math.sin(a+yaw))
                  for a,r in beams if r and math.isfinite(r) and r>0]
        if len(points)<12:
            return []
        # Parallel and perpendicular walls share the same orientation modulo 90 degrees.
        c=s=0.
        for p,q in zip(points,points[2:]):
            length=math.dist(p,q)
            if 20 < length < 240:
                angle=4*math.atan2(q[1]-p[1],q[0]-p[0])
                c+=length*math.cos(angle)
                s+=length*math.sin(angle)
        direction=-math.atan2(s,c)/4
        fixes=[]
        for k in range(4):
            h=direction+k*math.pi/2
            ch,sh=math.cos(h),math.sin(h)
            xs=sorted(ch*x-sh*y for x,y in points)
            ys=sorted(sh*x+ch*y for x,y in points)
            trim=min(len(points)//40,5)
            for x in (-xs[trim],loc.width-xs[-trim-1]):
                for y in (-ys[trim],loc.height-ys[-trim-1]):
                    if math.dist((x,y),self.tracker.anchor[0].pose[:2]) > 300+1.5*self.travel:
                        continue
                    fix=loc.locate(beams,frame.time,(x,y,h))
                    if (fix.pose or fix.status == "ambiguous_heading") and fix.support>=.80 and fix.rms_mm<=20:
                        fixes.append(fix)
        return fixes
