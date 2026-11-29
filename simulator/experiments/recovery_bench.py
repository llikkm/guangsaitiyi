from pathlib import Path
import math,csv,sys
from collections import Counter
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from sil_core import Simulation, settings

def run(case,seed,enabled,compensation='odometry'):
    opts=settings(Path(__file__).resolve().parents[1]/'v232.toml')
    pose={'center':(1500,1000,0),'wall':(2740,700,0),'approach_center':(1160,1000,0)}.get(case,(650,700,0))
    opts['scene']=dict(poses=[pose,(2450,1650,math.pi)],pieces=[])
    opts['sensors']['mode']='Nominal'
    opts['sensors']['lidar'].update(lidar_model='dense',motion_compensation=compensation,recovery=enabled)
    w=Simulation(opts,seed,replay=True).world
    suite=w.suites[0]
    release=2.9 if case=='multi' else 1.5
    errors=Counter()
    clipped=0
    max_odom=0
    restored=None
    recovery_mm=recovery_deg=None
    rotation=0.
    previous_yaw=pose[2]
    orig_blind=suite.lidar.blind.copy()
    false_fixes=0
    last_pos=last_yaw=None
    for tick in range(round((release+1.8)*w.c['rate'])):
        t=tick/w.c['rate']
        moving=.5<=t<release
        pwm=(-1,1) if moving and case in ('spin','multi') else (1,1) if moving and case=='wall' else (.54,.54) if moving and case=='approach_center' else (0,0)
        if case=='occlusion':
            if tick==round(.5*w.c['rate']):
                suite.lidar.blind.update(range(len(suite.lidar.angles)))
            if tick==round(release*w.c['rate']):
                suite.lidar.blind=orig_blind
        if case in ('center','wall','approach_center') and enabled and tick==round(.7*w.c['rate']):
            suite.recovery.request(t,'operator')
        w.step((pwm,(0,0)))
        angle=w.cars[0].body.angle
        rotation+=abs(angle-previous_yaw)
        previous_yaw=angle
        if suite.imu_sample and suite.imu_sample.gyro_saturated[2]: clipped+=1
        if suite.delivery_tick!=w.elapsed: continue
        fix=w.wall_fixes[0]
        truth=w.scan_poses[0]
        odom=w.estimates[0].pose
        if t>=release+.4:
            max_odom=max(max_odom,abs(math.degrees(math.remainder(odom[2]-truth[2],math.tau))))
            errors[fix.status]+=1
        if fix.pose:
            pos=math.dist(fix.pose[:2],truth[:2])
            yaw=abs(math.degrees(math.remainder(fix.pose[2]-truth[2],math.tau)))
            false_fixes+=int(pos>100 or yaw>15)
            if t>=release: last_pos,last_yaw=pos,yaw
            if t>=release and restored is None and getattr(getattr(suite,'recovery',None),'count',0):
                restored=round(w.elapsed/w.c['rate']-release,3)
                recovery_mm,recovery_deg=pos,yaw
    return dict(case=case,seed=seed,enabled=enabled,compensation=compensation,clipped_ticks=clipped,parked_odom_error_deg=round(max_odom,2),
                rotation_deg=round(math.degrees(rotation),1),parked_frames=str(dict(errors)),recovery_mm=recovery_mm,recovery_deg=recovery_deg,recovery_after_release_s=restored,final_mm=last_pos,final_deg=last_yaw,
                wrong_fixes=false_fixes)

if __name__=='__main__':
    cases=('spin','multi','occlusion','wall','center','approach_center')
    rows=[run(case,seed,enabled) for seed in (17,42,73) for case in cases
          for enabled in ((False,True) if case in ('spin','multi') else (True,))]
    rows.append(run('spin',42,False,'off'))
    with Path(__file__).with_name('recovery_results.csv').open('w',newline='',encoding='utf8') as f:
        writer=csv.DictWriter(f,rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for r in rows:
        print(r['case'],r['seed'],r['enabled'],r['recovery_after_release_s'],r['wrong_fixes'])

    import matplotlib.pyplot as plt
    fig,(latency,error)=plt.subplots(1,2,figsize=(9,3.6),layout='constrained')
    for index,case in enumerate(cases[:4]):
        results=[r for r in rows if r['enabled'] and r['case']==case]
        latency.bar(index,max(r['recovery_after_release_s'] for r in results),color='#217d73')
        for row in results:
            error.scatter(index,row['recovery_mm'],color='#3276ac')
    for ax in (latency,error):
        ax.set_xticks(range(4),['Spin','Multi-turn','Occlusion','Wall'])
        ax.grid(axis='y',alpha=.2)
        ax.set_ylim(bottom=0)
    latency.set_ylabel('Max time after release (s)')
    error.set_ylabel('Position error at recovery (mm)')
    fig.savefig(Path(__file__).with_name('recovery_results.png'),dpi=150)
