"""Paired, seeded full-plant navigation evaluation. Run from the repository root."""
import csv
import math
import random
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from sil_core import Simulation, settings


def cases():
    rng = random.Random(23302)
    for i in range(100):
        start = (rng.uniform(350,2500),rng.uniform(320,1550),rng.uniform(-180,180))
        goal = (rng.uniform(350,2500),rng.uniform(320,1550),rng.uniform(-180,180))
        # Keep ambiguous endpoints in the separate center-stop scenario.
        while min(math.dist(p[:2],(1500,1000)) for p in (start,goal)) < 240:
            start = (rng.uniform(350,2500),rng.uniform(320,1550),rng.uniform(-180,180))
            goal = (rng.uniform(350,2500),rng.uniform(320,1550),rng.uniform(-180,180))
        yield f"random_{i:03}",start,goal,300.,i+42
    for name, start, goal, speed in (
        ("ordinary",(600,600,120),(1100,800,90),300),
        ("short",(600,600,20),(655,610,None),120),
        ("near_wall",(900,500,0),(180,580,180),240),
        ("fast_center",(950,1000,0),(2170,1000,0),600),
        ("slow_center",(950,1000,0),(2170,1000,0),100),
        ("center_stop",(950,1000,0),(1500,1000,None),600),
        ("blackout",(500,500,0),(1300,500,None),280),
        ("restore",(500,500,0),(1300,500,45),280),
        ("estop",(500,500,0),(1300,500,None),280)):
        yield name,start,goal,speed,42


def run(args):
    (name,start,goal,speed,seed), algorithm = args
    opts = settings(HERE.parent/'v233b.toml')
    opts['sensors']['mode'] = 'Nominal'
    opts['scene'] = dict(poses=[(*start[:2],math.radians(start[2])),(2800,1800,math.pi)],pieces=[])
    for team in opts['teams']:
        team['controller'] = str(HERE.parent/'controllers/idle.py')
    sim = Simulation(opts,seed)
    w = sim.world
    for _ in range(50): sim.step()
    row = dict(kind='pose_'+algorithm,x=goal[0],y=goal[1],speed=speed,timeout=18 if name in ('slow_center','blackout') else 40)
    if goal[2] is not None: row['angle']=goal[2]
    sim.start_motion(0,[row])
    path=[]
    for tick in range(8500):
        if name in ('blackout','restore') and tick==150:
            sensor=w.suites[0].lidar
            sensor.blind.update(range(len(sensor.angles)))
        if name=='restore' and tick==400: sensor.blind.clear()
        if name=='estop' and tick==150: sim.trip(0)
        sim.step()
        if tick%20==0: path.append(((tick+1)/w.c["rate"],*w.cars[0].body.position))
        status=sim.motion_status(0)
        if status['state']!='running': break
    for _ in range(100): sim.step()
    body=w.cars[0].body
    path.append(((tick+1)/w.c["rate"]+.5,*body.position))
    result=dict(case=name,algorithm=algorithm,seed=seed,start_x=start[0],start_y=start[1],start_deg=start[2],
                x=goal[0],y=goal[1],heading=goal[2],speed=speed,state=status['state'],reason=status['reason'],
                seconds=(tick+1)/w.c['rate'],error_mm=math.dist(body.position,goal[:2]),
                error_deg=None if goal[2] is None else abs(math.remainder(math.degrees(body.angle)-goal[2],360)),
                phase=status["phase"],localization=w.observation(0).localization_health,
                recovery_trigger=w.suites[0].recovery.reason,recovery_detail=w.suites[0].recovery.detail,
                recoveries=w.suites[0].recovery.count)
    return result,path


def main():
    pairs=[(case,a) for case in cases() for a in ('segmented','continuous')]
    with ProcessPoolExecutor(max_workers=6) as pool:
        results=list(pool.map(run,pairs))
    with (HERE/'pose_results.csv').open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,results[0][0].keys())
        writer.writeheader()
        writer.writerows(r for r,_ in results)
    plot(results)


def plot(results):
    import matplotlib.pyplot as plt
    plt.rcParams['font.sans-serif'] = ['Microsoft YaHei','Noto Sans CJK SC','DejaVu Sans']
    plt.rcParams['axes.unicode_minus'] = False
    fig,axes=plt.subplots(2,3,figsize=(13,7),layout='constrained')
    panels = [('ordinary','普通目标'),('fast_center','高速穿越中心'),('slow_center','低速穿越超时'),
              ('near_wall','靠墙目标'),('center_stop','中心停车 · 预测未确认'),('restore','遮挡后恢复')]
    labels = {'segmented':'分段式','continuous':'连续式'}
    for ax,(name,title) in zip(axes.flat,panels):
        spatial = name in ('ordinary','near_wall')
        for r,path in results:
            if r['case']!=name: continue
            t,x,y=zip(*path)
            ax.plot(x if spatial else t,y if spatial else x,label=labels[r['algorithm']],
                    linestyle='--' if r['algorithm']=='continuous' else '-')
            if r['algorithm']=='segmented':
                if spatial:
                    ax.scatter(r['start_x'],r['start_y'],marker='o',color='#374753',s=20)
                    ax.scatter(r['x'],r['y'],marker='x',color='#374753',s=45)
                    ax.set_aspect('equal',adjustable='datalim')
                else:
                    ax.axhline(r['x'],color='#884e1d',linestyle=':',label='目标 X')
                    if name=='restore': ax.axvspan(.75,2,color='#adb5bd',alpha=.3,label='遮挡')
        ax.set(title=title,xlabel='地图 X (mm)' if spatial else '仿真时间 (s)',
               ylabel='地图 Y (mm)' if spatial else '车体真值 X (mm)')
        ax.grid(alpha=.18)
        ax.legend(fontsize=8)
    fig.savefig(HERE/'pose_navigation.png',dpi=150)

    fig,axes=plt.subplots(1,3,figsize=(13,4),layout='constrained')
    for a,color in [('segmented','#297a72'),('continuous','#a95d28')]:
        rows=[r for r,_ in results if r['algorithm']==a and r['case'].startswith('random')]
        for ax,key,title in zip(axes,['error_mm','error_deg','seconds'],
                                 ['终点位置误差 (mm)','终点航向误差 (°)','完成时间 (s)']):
            values=sorted(r[key] for r in rows)
            ax.step(values,range(1,len(values)+1),where='post',label=labels[a],color=color)
            ax.set(xlabel=title,ylabel='累计工况数')
            ax.grid(alpha=.2)
            ax.legend()
    fig.savefig(HERE/'pose_distribution.png',dpi=150)


if __name__=='__main__':
    main()
