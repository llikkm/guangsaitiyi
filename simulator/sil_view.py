"""Observer for the V2 experiment runner."""
from collections import deque
import math
import os
from pathlib import Path
import pygame as pg
from field_view import field_view
from control import navigate, clamp
from robot_api import MotorCommand, WheelSpeed


def manual_pwm(forward,turn,steering):
    return MotorCommand(clamp(forward-turn*steering,1),clamp(forward+turn*steering,1))


def click_drive(obs, target, config, require_fix):
    if require_fix and obs.localization_health != "fresh":
        return MotorCommand(0,0), True, "点击目标已取消：地图定位未确认。方向键仍可驾驶。"
    wheels, arrived = navigate(obs.navigation_pose,target,config)
    return WheelSpeed(*wheels), arrived, ""


def motion_dashboard(status):
    kind = status.get("action") or "idle"
    unit = {"velocity":"s","heading":"s","distance":"mm","rotate_by":"deg","rotate_to":"deg","arc":"deg"}.get(kind,"")
    return [f"Job {status['state']}   Step {int(status.get('index',0))+1}: {kind}",
            f"Progress {status.get('progress',0):.2f} {unit}",
            f"Target v {status.get('target_v',0):.1f} mm/s",
            f"Target yaw rate {status.get('target_omega',0):.1f} deg/s",
            f"Heading error {status.get('heading_error',0):.1f} deg",
            f"Reason {status.get('reason') or '-'}"]


def pose_rows(obs, body):
    fix = obs.wall_fix
    poses = [("物理真值", (*body.position, body.angle)), ("Nav", obs.navigation_pose),
             ("里程计", obs.estimated_pose), ("雷达定位", fix.pose if fix else None)]
    rows = []
    for label, pose in poses:
        if pose is None:
            rows.append((label, "—", "—", "—"))
        else:
            x, y, yaw = pose
            rows.append((label, f"{x:.1f}", f"{y:.1f}", f"{math.degrees(math.remainder(yaw, math.tau)):.1f}"))
    return rows


def draw_sidebar(screen, font, sim, team, version, mode, speed, fps, paused, action_message):
    world = sim.world
    obs = world.observation(team)
    car = world.cars[team]
    body = car.body
    job = sim.motion_status(team)
    left, width = 874, 418
    ink, muted, accent = (233,240,241), (173,193,202), (124,226,196)

    def line(value, x, y, color=ink, right=False):
        glyph = font.render(str(value), True, color)
        screen.blit(glyph, (x - glyph.get_width() if right else x, y))

    def card(top, height):
        pg.draw.rect(screen, (32,48,59), (left,top,width,height), border_radius=6)

    def table(y, title, headings, rows):
        card(y, 24 + 20 * len(rows))
        line(title, left+10, y+2, accent)
        columns = [left+width-10-79*i for i in reversed(range(len(headings)))]
        for x, heading in zip(columns, headings):
            line(heading, x, y+2, muted, True)
        for i, (name, *values) in enumerate(rows):
            row_y = y+23+i*20
            line(name, left+10, row_y)
            for x, value in zip(columns, values):
                line(value, x, row_y, right=True)

    card(6, 46)
    line(f"V{version}   {'甲乙'[team]}车   {mode}   {obs.time:.2f} s", left+10, 8)
    line(f"比分 {world.match.scores}     {speed:g}×    {fps} FPS" + ("    已暂停" if paused else ""), left+10, 29, muted)
    table(57, "地图位姿", ("X · mm","Y · mm","航向 · °"), pose_rows(obs, body))
    age = "—" if obs.localization_age_s is None else f"{obs.localization_age_s:.2f} s"
    fix = obs.wall_fix
    line(f"定位 {obs.localization_health}   上次有效 {age}   本帧 {fix.status if fix else '—'}", left+10, 164, muted)
    velocity = body.velocity_at_local_point((0,0)).dot(body.rotation_vector)
    wheel_l, wheel_r = world.measured_speed[team]
    cmd = sim.commands[team]
    targets = (cmd.left, cmd.right) if isinstance(cmd, WheelSpeed) else None
    def pair(values):
        return tuple(f"{v:.1f}" for v in values) if values is not None else ("—","—")
    table(188, "车体速度", ("前向 mm/s","转向 °/s"), [
        ("动作目标", *pair((job["target_v"],job["target_omega"]) if job else None)),
        ("物理真值", *pair((velocity, math.degrees(body.angular_velocity)))),
        ("编码器 / 陀螺仪", *pair(((wheel_l+wheel_r)/2, math.degrees(obs.gyro_rad_s))))])
    table(277, "轮速 · mm/s", ("左轮","右轮"), [
        ("控制目标", *pair(targets)), ("轮缘真值", *pair(car.speed)), ("编码器反馈", *pair((wheel_l,wheel_r)))])
    table(366, "执行状态", ("左轮","右轮"), [
        ("PWM", *(f"{v:.3f}" for v in sim.pwm[team])), ("编码器计数", *obs.encoder_counts)])
    # Keep the auxiliary readouts visible alongside the selected vehicle's main comparisons.
    if hasattr(car, "wheels"):
        for i,(label,attr) in enumerate((("电流 A","current"),("滑移 m/s","slip"),("牵引力 N","longitudinal_n"))):
            line(label,left+10+138*i,434,muted)
            line(" / ".join(f"{getattr(wheel,attr):.2f}" for wheel in car.wheels),left+10+138*i,453)
    if fix and fix.pose:
        line("墙距 西/东/南/北 mm   " + " / ".join(f"{v:.0f}" for v in fix.wall_distances),left+10,478)
    line(f"质量 {body.mass:.3f} kg",left+10,501,muted)
    if sim.supervisors:
        gate = sim.supervisors[team]
        line(f"安全 {gate.state}  {gate.reason or ''}",left+138,501)
    if job and job.get("goal"):
        e = job.get("final_heading_error")
        yaw = "—" if e is None else f"{e:.1f}°"
        err = job.get("position_error")
        distance = "—" if err is None else f"{err:.1f} mm"
        names = {"plan":"计算目标误差","turn":"对准行驶方向","drive":"定距行驶","steer":"连续转向",
                 "crossing":"穿越中心","waiting_exit_fix":"等待出口定位","confirm":"停车确认",
                 "waiting_localization":"等待定位","final_turn":"对准终点航向",
                 "waiting_final_heading_fix":"等待航向确认","confirmed":"已确认到达",
                 "predicted_unconfirmed":"预测到达，未经确认"}
        phase = names.get(job["phase"],job["phase"])
        algorithm = "分段式" if job["algorithm"] == "segmented" else "连续式"
        line(f"{algorithm}   {phase}   {job['state']}",left+10,525)
        line(f"距离 {distance}   终点航向差 {yaw}",left+10,546)
        gx,gy,gh = job["goal"]
        goal_heading = "任意" if gh is None else f"{gh:g}°"
        line(f"目标 ({gx:g}, {gy:g}) mm   航向 {goal_heading}   {job['reason']}",24,634)
    elif job and job.get("action") in ("piece_push","continuous_push"):
        line(f"推棋 {job['phase']}   #{job['selected']}   {job['elapsed']:.1f} s",left+10,525)
        error = job["lateral"]
        offset = "待观测" if error is None else f"{error:.0f} mm"
        line(f"横向 {offset}   {job['failure_phase'] or ''} {job['reason']}",left+10,546)
    elif job and job.get("action") == "piece_search":
        line(f"寻棋 {job['phase']}   {job['state']}   目标 #{job['selected']}",left+10,525)
        line(job["reason"],left+10,546)
    elif job:
        details = motion_dashboard(job)
        line(details[0] + "    " + details[1],left+10,525)
        line(details[4] + "    " + details[5],left+10,546)
    if obs.recovery_status:
        data = obs.recovery_status
        seconds = data['elapsed_s']
        timing = '—' if seconds is None else f'{seconds:.2f} s'
        line(f"定位恢复  {data['state']}   {data['count']} 次   {timing}   {data['reason']}   {data['detail']}",24,655)
        if "center" in data and not action_message:
            errors = " / ".join(f"{b['yaw_deg']:.1f}°" for b in data["candidates"])
            line(f"中心 {data['center']}   航向残差 {errors or '无候选'}   静止约束 {data['stationary']}",24,679)
    if action_message:
        line(action_message,24,679,accent)



def draw_vision(screen, font, px, world, team, job):
    camera = world.cameras[team]
    obs = world.observation(team)
    c = camera.c
    (ox, oy), axis = camera.mount_pose(world.cars[team])
    rays = [axis+math.radians(c["fov_deg"]*(i/24-.5)) for i in range(25)]
    def ring(r):
        return [px(ox+r*math.cos(a),oy+r*math.sin(a)) for a in rays]
    old_clip = screen.get_clip()
    screen.set_clip(pg.Rect(px(0,world.c["height"]), (px(world.c["width"],0)[0]-px(0,0)[0],px(0,0)[1]-px(0,world.c["height"])[1])))
    pg.draw.lines(screen,(131,173,227),True,ring(c["far_mm"])+ring(c["near_mm"])[::-1],1)
    for t in obs.piece_tracks:
        current = obs.camera and t.timestamp == obs.camera.timestamp
        pt = px(t.x,t.y)
        pg.draw.circle(screen,(98,225,255) if current else (178,165,155),pt,8,2)
        if job and t.track_id == job.get("selected"):
            pg.draw.circle(screen,(255,195,77),pt,12,2)
    if job and job.get("search_goal"):
        pg.draw.circle(screen,(255,195,77),px(*job["search_goal"]),5,2)
    if job:
        colors = {"own":(119,244,153),"opponent":(242,130,192),"target":(255,195,77),"outside":(153,162,166)}
        for _,x,y,stamp,role in job.get("observed_map",()):
            if obs.time-stamp<=30:
                pg.draw.circle(screen,colors[role],px(x,y),11,1)
    if job and job.get("action") in ("piece_push","continuous_push"):
        path=([job["route_origin"]] if job.get("route_origin") else []) + job["path"]
        if len(path)>1: pg.draw.lines(screen,(247,182,105),False,[px(*p) for p in path],2)
        if job["pre"]:
            point=px(*job["pre"])
            pg.draw.circle(screen,(247,182,105),point,8,2)
            screen.blit(font.render("预接近",True,(251,211,153)),(point[0]+10,point[1]))
            pg.draw.line(screen,(247,182,105),point,px(job["pre"][0]+70*math.cos(job["direction"]),
                                                        job["pre"][1]+70*math.sin(job["direction"])),2)
        if job["piece"] and job["direction"] is not None:
            x,y=job["piece"]
            h=job["direction"]
            pg.draw.line(screen,(250,204,116),px(x,y),px(x+140*math.cos(h),y+140*math.sin(h)),3)
        if job.get("channel_start") and job.get("channel_end"):
            a,b = job["channel_start"],job["channel_end"]
            dx,dy = b[0]-a[0],b[1]-a[1]
            length = max(1.,math.hypot(dx,dy))
            half = job["channel_half_width"]
            for sign in (-1,1):
                ox,oy = -dy/length*half*sign,dx/length*half*sign
                pg.draw.line(screen,(221,150,90),px(a[0]+ox,a[1]+oy),
                             px(b[0]+ox,b[1]+oy),1)
    screen.set_clip(old_clip)
    frame = obs.camera
    count = len(frame.pieces) if frame else 0
    label = f"视觉 {count} 枚   蓝线 车载相机实际视场   青圈 观测投影   灰圈 记忆   黄圈 目标   实心棋子及车迹 物理真值"
    screen.blit(font.render(label,True,(205,224,239)),(24,42))
    if frame and frame.pieces:
        p = min(frame.pieces,key=lambda p: math.hypot(p.forward_mm,p.lateral_mm))
        text = f"最近观测  前 {p.forward_mm:.0f} / 左 {p.lateral_mm:.0f} mm   采样 {p.timestamp:.2f} s"
        screen.blit(font.render(text,True,(146,225,245)),(330,12))

def draw_mission(screen,font,job):
    queue = job.get("queue",[])
    candidates = "    ".join(f"#{r['track_id']}  {r['value']}分  收益 {r['gain']:.2f}"
                             for r in queue[:5]) or "无"
    stages = "   ".join(f"{k} {v:.1f}" for k,v in job.get("stage_seconds",{}).items() if v>=.01)
    end = next((e["reason"] for e in reversed(job.get("events",[]))
                if e["event"] in ("confirmed","failed","finished","switched")),job.get("reason",""))
    rows = [f"候选目标（前五）   {candidates}     绿圈 通道己棋   粉圈 通道对方棋",
            f"阶段累计 / s    {stages or job['phase']}",
            f"停车 {job.get('stops',0)}    滑脱 {job.get('slips',0)}    重获成功 {job.get('recaptured',0)}"
            f"    重规划 {job.get('replans',0)}    通道 {job.get('channel','-')}    最近结束原因 {end or '无'}"]
    for i,row in enumerate(rows):
        screen.blit(font.render(row,True,(223,232,235)),(24,711+27*i))


def watch(sim,advance,speed):
    w = sim.world
    fps = sim.options["fps"]
    if type(fps) is not int or fps <= 0:
        raise ValueError("display.fps must be a positive integer")
    pg.init()
    try:
        experiment = "continuous_push" in sim.options
        screen = pg.display.set_mode((1300,808 if experiment else 704))
        version = "2.1" if w.vehicles else "2.0"
        if w.sensor_config is not None:
            version = "2.2 " + w.sensor_config["mode"]
        if sim.supervisors:
            version = "2.3.1"
        if "motion" in sim.options or sim.options.get("motion_test"):
            version = "2.3.2"
        recovery_enabled = bool(w.sensor_config and w.suites[0].recovery)
        if recovery_enabled:
            version = '2.3.3a'
        if "navigation" in sim.options:
            version = "2.3.3b"
        if any("camera" in t for t in sim.options["teams"]):
            version = "2.3.4"
        if w.sensor_config and w.sensor_config["lidar"].get("center_history"):
            version = "2.3.4a"
        if "push" in sim.options:
            version = "2.3.5"
        if experiment:
            version = "2.3.6"
        pg.display.set_caption(f"Optical Chess | V{version} dynamics")
        pg.key.stop_text_input()
        windows_font = Path(os.environ.get("WINDIR", "C:/Windows")) / "Fonts/msyh.ttc"
        font = (pg.font.Font(str(windows_font), 15) if windows_font.is_file()
                else pg.font.SysFont("notosanscjksc,wenquanyizenhei", 15))
        px,draw = field_view(screen,w.c,pg.font.Font(None,16))
        trails = [deque(maxlen=2000),deque(maxlen=2000)]
        timer = pg.time.Clock()
        configured = sim.options.get("motion_test")
        team, credit, paused = configured["team"] if configured else 0, 0., False
        action_message = ""
        running = True
        target = None
        brake_latched = False
        steering = 1.
        slider = pg.Rect(884,681,394,12)
        buttons = [("暂停 [Space]",pg.K_SPACE),("切换车辆 [Tab]",pg.K_TAB),
                   ("手动驾驶 [F2]",pg.K_F2),("紧急停车 [End]",pg.K_END),
                   ("减慢 [F3]",pg.K_F3),("加快 [F4]",pg.K_F4),
                   ("帧率 [F5]",pg.K_F5),("关闭 [Esc]",pg.K_ESCAPE)]
        if sim.controllers and sim.supervisors:
            if configured: buttons.append(("执行动作 [M]",pg.K_m))
            buttons += [("取消动作 [C]",pg.K_c),("算法驾驶 [A]",pg.K_a),("故障复位 [R]",pg.K_r)]
        if recovery_enabled and sim.controllers:
            buttons.append(('重新定位 [L]',pg.K_l))
        if any(w.cameras) and sim.controllers:
            buttons.append(("自主寻棋 [V]",pg.K_v))
        if "push" in sim.options and sim.controllers:
            buttons.append(("自主推棋 [P]",pg.K_p))
        manual_opponent = bool(sim.controllers and sim.options.get("push_test")==0)
        if manual_opponent:
            buttons.append(("手控乙车 [F7]",pg.K_F7))
        controls = [(pg.Rect(874+i%4*105,570+i//4*23,102,21),name,key)
                    for i,(name,key) in enumerate(buttons)]
        while running:
            ms = timer.tick(fps)
            for event in pg.event.get():
                if event.type == pg.QUIT: return
                if ((event.type == pg.MOUSEBUTTONDOWN and event.button == 1) or
                    (event.type == pg.MOUSEMOTION and event.buttons[0])) and slider.inflate(0,12).collidepoint(event.pos):
                    steering = max(0.,min(1.,(event.pos[0]-slider.left)/(slider.width-1)))
                    continue
                if event.type == pg.MOUSEBUTTONDOWN and event.button == 1:
                    key = next((key for rect,_,key in controls if rect.collidepoint(event.pos)),None)
                    if key is not None:
                        event = pg.event.Event(pg.KEYDOWN,key=key)
                    elif team in sim.manual:
                        scale = min(840/w.c["width"],580/w.c["height"])
                        x,y = (event.pos[0]-24)/scale,(630-event.pos[1])/scale
                        if 0 <= x <= w.c["width"] and 0 <= y <= w.c["height"]:
                            target = (x,y)
                if event.type == pg.KEYDOWN:
                    if event.key == pg.K_F7 and manual_opponent:
                        team = 1
                        sim.release_motion(team)
                        sim.manual[team] = MotorCommand(0,0)
                        target = None
                        brake_latched = False
                        action_message = "方向键驾驶乙车，甲车继续自主推棋"
                    if sim.controllers and (event.key == pg.K_v or
                                            event.key == pg.K_p and "push" in sim.options):
                        try:
                            if event.key == pg.K_p: sim.start_push(team)
                            else: sim.start_search(team)
                            target = None
                            action_message = ""
                        except ValueError as exc:
                            action_message = str(exc)
                    if event.key == pg.K_l and recovery_enabled and sim.controllers:
                        sim.relocalize_requests.add(team)
                    if event.key == pg.K_ESCAPE: return
                    if event.key == pg.K_LEFTBRACKET: steering = max(0.,steering-.05)
                    if event.key == pg.K_RIGHTBRACKET: steering = min(1.,steering+.05)
                    if event.key == pg.K_TAB:
                        if team in sim.manual: sim.manual[team] = MotorCommand(0,0)
                        team = 1-team
                        action_message = ""
                        target = None
                    if event.key == pg.K_SPACE: paused = not paused
                    if event.key == pg.K_F3: speed = max(1/60,speed/2)
                    if event.key == pg.K_F4: speed = min(64,speed*2)
                    if event.key == pg.K_F5:
                        fps = next((f for f in (15,30,60,120) if f > fps),15)
                    if event.key == pg.K_F2 and sim.controllers:
                        target = None
                        sim.release_motion(team)
                        if team in sim.manual: del sim.manual[team]
                        else: sim.manual[team] = MotorCommand(0,0)
                    if event.key == pg.K_a and sim.controllers:
                        sim.release_motion(team)
                        sim.manual.pop(team,None)
                        target = None
                    if event.key == pg.K_c and sim.controllers:
                        sim.cancel_motion(team)
                        target = None
                    if event.key == pg.K_m and sim.controllers and configured:
                        if team != configured["team"]:
                            action_message = "Select team " + "AB"[configured["team"]] + " to run this job"
                        else:
                            try:
                                sim.start_motion(team, configured["actions"])
                                action_message = ""
                                target = None
                                brake_latched = False
                            except ValueError as exc:
                                action_message = str(exc)
                    if event.key == pg.K_r and sim.controllers and sim.supervisors:
                        sim.reset_fault(team)
                        target = None
                    if event.key == pg.K_END and sim.controllers:
                        if sim.supervisors:
                            sim.trip(team)
                        sim.manual[team] = MotorCommand(0,0)
                        brake_latched = True
                        target = None
            if not paused:
                credit += ms*w.c["rate"]*speed/1000
            while credit >= 1:
                credit -= 1
                if team in sim.manual:
                    keys = pg.key.get_pressed()
                    f = int(keys[pg.K_UP])-int(keys[pg.K_DOWN])
                    t = int(keys[pg.K_LEFT])-int(keys[pg.K_RIGHT])
                    if brake_latched:
                        brake_latched = bool(f or t)
                        f = t = 0
                    if f or t:
                        target = None
                    if target:
                        try:
                            sim.manual[team], arrived, action_message = click_drive(
                                w.observation(team), target, w.cars[team].c, bool(w.sensor_config))
                            if arrived: target = None
                        except Exception as exc:
                            if not sim.supervisors:
                                raise
                            sim.trip(team, "click_navigation:" + type(exc).__name__)
                            target = None
                    else:
                        sim.manual[team] = manual_pwm(f,t,steering)
                if not advance():
                    running = False
                    break
                if w.elapsed == w.scan_tick:
                    for car,path in zip(w.cars,trails):
                        path.append(px(*car.body.position))
            screen.fill((20,31,40))
            draw(w,team,trails,target)
            recovery = w.observation(team).recovery_status or {}
            for candidate in recovery.get("candidates", ()):
                x,y,h = candidate["pose"]
                marker = px(x,y)
                pg.draw.circle(screen,(213,153,244),marker,6,1)
                pg.draw.line(screen,(213,153,244),marker,px(x+70*math.cos(h),y+70*math.sin(h)),2)
            job = sim.motion_status(team)
            if w.cameras[team]:
                draw_vision(screen, font, px, w, team, job)
            if job and job.get("goal"):
                gx, gy, yaw = job["goal"]
                marker = px(gx,gy)
                if job.get("origin"):
                    pg.draw.line(screen,(238,192,101),px(*job["origin"]),marker,1)
                pg.draw.circle(screen,(255,214,104),marker,7,2)
                if yaw is not None:
                    a = math.radians(yaw)
                    pg.draw.line(screen,(255,214,104),marker,px(gx+85*math.cos(a),gy+85*math.sin(a)),3)
            mode = "手动" if team in sim.manual else ("算法" if sim.controllers else "回放")
            draw_sidebar(screen,font,sim,team,version,mode,speed,fps,paused,action_message)
            if experiment:
                mission = sim.motion_status(sim.options.get("push_test",team))
                if mission:
                    draw_mission(screen,font,mission)
            for rect,name,_ in controls:
                pg.draw.rect(screen,(57,82,96),rect,border_radius=4)
                glyph = font.render(name,True,(223,232,235))
                screen.blit(glyph,glyph.get_rect(center=rect.center))
            screen.blit(font.render("方向键驾驶   点击场地设置目标",True,(173,193,202)),(24,14))
            screen.blit(font.render(f"转向幅度 {steering:.0%}   [ / ]",True,(223,232,235)),(882,660))
            pg.draw.rect(screen,(57,82,96),slider)
            pg.draw.circle(screen,(110,220,180),(slider.left+round(steering*(slider.width-1)),slider.centery),7)
            pg.display.flip()
    finally:
        pg.quit()
