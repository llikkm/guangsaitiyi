"""Summarise V235 logs and paired V236 regulation matches without controller access."""
import argparse
import csv
import json
import statistics
from collections import Counter, defaultdict
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
OUT = ROOT/"v236_results"
PHASES = ("SEARCH","SELECT","PLAN","CLEAR_START","SURVEY","APPROACH","ALIGN","PUSH","REACQUIRE","VERIFY","RELEASE")
GROUPS = "ABCDE"


def write_csv(name,rows):
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with (OUT/name).open("w",newline="",encoding="utf-8-sig") as dest:
        writer = csv.DictWriter(dest,fields)
        writer.writeheader()
        for row in rows:
            writer.writerow({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(list,dict)) else v
                             for k,v in row.items()})


def baseline():
    timings = defaultdict(Counter)
    previous = {}
    with (ROOT/"v235_results"/"trajectories.csv").open() as f:
        for r in csv.DictReader(f):
            if r["case"]!="random":
                continue
            key = r["mode"],r["seed"]
            t = float(r["time_s"])
            if key in previous:
                start,phase = previous[key]
                timings[key][phase] += t-start
            previous[key] = t,r["phase"]
    rows = [dict(source="batch",mode=mode,run=seed,**times) for (mode,seed),times in timings.items()]
    previous_csv = OUT/"baseline_stages.csv"
    cached = {}
    if previous_csv.exists():
        with previous_csv.open(encoding="utf-8-sig") as f:
            cached = {r["run"]:r for r in csv.DictReader(f) if r["source"]=="recording"}
    for run in ("20261202-005311-866051","20261202-010151-796690","20261202-010331-539544","20261202-010906-614922"):
        path = ROOT.parent/"runs"/run/"run.jsonl"
        if not path.exists():
            if run in cached:
                rows.append(cached[run])
            continue
        with path.open(encoding="utf8") as f:
            meta = json.loads(next(f))
            if meta.get("software")!="2.3.5":
                continue
            rate = meta["options"]["config"]["rate"]
            times = Counter()
            for line in f:
                jobs = json.loads(line).get("input",{}).get("motion_status",[])
                if jobs and jobs[0] and jobs[0].get("action")=="piece_push":
                    times[jobs[0]["phase"]] += 1/rate
            if times:
                rows.append(dict(source="recording",run=path.parent.name,mode=meta["options"]["sensors"]["mode"],**times))
    write_csv("baseline_stages.csv",rows)


def save(fig,name):
    fig.tight_layout()
    fig.savefig(OUT/name,dpi=150)
    plt.close(fig)


def report(cache):
    runs = [json.loads(p.read_text()) for p in sorted(cache.glob("*.json"))]
    rows = [r for r,_ in runs]
    full = {v:sorted((r for r in rows if r["case"]=="full" and r["variant"]==v),key=lambda r:r["seed"])
            for v in GROUPS}
    seeds = [r["seed"] for r in full["A"]]
    if len(seeds)<20 or any([r["seed"] for r in batch]!=seeds for batch in full.values()):
        raise ValueError("Incomplete paired full-board experiments")
    write_csv("trials.csv",rows)
    write_csv("trajectories.csv",[dict(variant=r["variant"],case=r["case"],seed=r["seed"],speed=r["speed"],
              **dict(zip(("s","x","y","opponent_x","opponent_y","yaw_deg","phase","referee_score","reason","target","velocity_mm_s"),point)))
              for r,path in runs for point in path])
    baseline()
    fig,ax=plt.subplots(figsize=(10,4))
    for v,batch in full.items():
        ax.plot(seeds,[r["score"] for r in batch],".-",label=v,alpha=.78)
    ax.set(xlabel="Paired layout seed",ylabel="Final regulation score",xticks=seeds)
    ax.legend(ncol=5)
    save(fig,"scores.png")
    fig,ax=plt.subplots(figsize=(9,4))
    bases=[0.]*5
    for phase in PHASES:
        values=[statistics.mean(r["phase_seconds"].get(phase,0) for r in full[v]) for v in GROUPS]
        ax.bar(list(GROUPS),values,bottom=bases,label=phase)
        bases=[a+b for a,b in zip(bases,values)]
    ax.set(ylabel="Mean active stage time (s)")
    ax.legend(ncol=2,bbox_to_anchor=(1,1))
    save(fig,"stages.png")
    examples=[max(full["E"],key=lambda r:r["score"]),min(full["E"],key=lambda r:r["score"])]
    fig,axes=plt.subplots(1,2,figsize=(11,4))
    for ax,example in zip(axes,examples):
        path=next(p for r,p in runs if r is example)
        ax.plot([p[1] for p in path],[p[2] for p in path],linewidth=1)
        ax.add_patch(plt.Rectangle((0,700),400,600,alpha=.2,color="green"))
        ax.set(xlim=(0,3000),ylim=(0,2000),aspect="equal",xlabel="x (mm)",ylabel="y (mm)",
               title=f"E / seed {example['seed']} / {example['score']} points")
    save(fig,"paths.png")
    lines=["# V2.3.6 仿真对照结果","",f"每组 {len(seeds)} 局，共 {len(rows)} 次实验。主表采用 Ideal 相机和雷达、原有轮速环及 200 Hz 物理步进。各组使用相同种子，静止对手留在发车区。", "",
           "|组|平均终场分|有分局|首次得分中位数 s¹|平均停车次数|平均累计转向 °|物理滑脱总数|",
           "|---|---:|---:|---:|---:|---:|---:|"]
    for v,batch in full.items():
        avg=lambda k:statistics.mean(r[k] for r in batch)
        hits=[r["first_score_s"] for r in batch if r["first_score_s"] is not None]
        first=f"{statistics.median(hits):.2f}" if hits else "无"
        lines.append(f"|{v}|{avg('score'):.2f}|{sum(r['score']>0 for r in batch)}/{len(batch)}|{first}|{avg('stops'):.1f}|{avg('rotation_deg'):.0f}|{sum(r['physical_slips'] for r in batch)}|")
    delta = [e["score"]-a["score"] for e,a in zip(full["E"],full["A"])]
    lines.extend(["",f"相同布棋逐局比较，E 高于 A 的有 {sum(d>0 for d in delta)} 局，相同 {delta.count(0)} 局，低于 A 的有 {sum(d<0 for d in delta)} 局。平均差为 {statistics.mean(delta):+.2f} 分。"
                  " B 组在默认发车位触发原规划器的整车旋转净空检查，20 局均以 no_safe_approach 结束。"])
    lines.extend(["",f"¹ 只统计曾经进球的局。主表使用种子 {min(seeds)} 至 {max(seeds)}。终场有分按停驱后滑行结束的己方棋子逐枚判定，已经滚出球门的棋子不计。CSV 另列 120 秒瞬间得分。停车为活动阶段内车速和角速度均低于 5 mm/s、5°/s 持续 0.25 s。滑脱按物理接触后从侧面脱离统计。CSV 另列控制器检测值。","",
                  "![120 秒得分](scores.png)","","![各阶段耗时](stages.png)","",
                  "## 推速扫描","","每个速度使用同样的五组单棋布局（种子 42 至 46）。平均速度取各局 PUSH 阶段的车体纵向均速，包含接触和门前减速。","",
                  "|推速设置 mm/s|平均 / 峰值 mm/s|终场有分局|首次得分中位数 s|物理滑脱总数|最大制动位移 mm²|最大图像年龄 s|",
                  "|---:|---:|---:|---:|---:|---:|---:|"])
    for speed in (120,200,300,400,500):
        batch=[r for r in rows if r["case"]=="speed" and r["speed"]==speed]
        first=[r["first_score_s"] for r in batch if r["first_score_s"] is not None]
        seconds=f"{statistics.median(first):.2f}" if first else "无"
        lines.append(f"|{speed}|{statistics.mean(r['mean_push_mm_s'] for r in batch):.1f} / {max(r['peak_push_mm_s'] for r in batch):.1f}|{sum(r['score']>0 for r in batch)}/{len(batch)}|{seconds}|{sum(r['physical_slips'] for r in batch)}|{max(r['max_stop_distance_mm'] for r in batch):.1f}|{max(r['max_frame_age_s'] for r in batch):.3f}|")
    lines.extend(["","² 从退出 PUSH 到速度低于 5 mm/s 或下一次 PUSH 的最大直线位移。正常推送会提前在门前减速。另做 10 次运行中漏检实验，35 ms 相机延迟下，120 和 500 mm/s 两档从注入漏检到车体前向速度低于 5 mm/s 分别前移 16.41、40.90 mm。延迟增到 100 ms 时，观测新鲜度限速使实际初速降至约 52 mm/s。[缺帧制动逐次结果](camera_braking.csv)","",
                  "## 任务耗时与专项","","|组|已结束任务数|耗时中位数 s|耗时 P90 s|终场保留枚数 / 曾入区枚数|","|---|---:|---:|---:|---:|"])
    for v,batch in full.items():
        times=sorted(t for r in batch for t in r["task_durations_s"])
        lines.append(f"|{v}|{len(times)}|{statistics.median(times):.2f}|{times[int(.9*(len(times)-1))]:.2f}|{sum(r['scored_pieces'] for r in batch)} / {sum(r['ever_scored'] for r in batch)}|" if times else f"|{v}|0|无|无|0 / 0|")
    lines.extend(["","|场景（种子 42）|A|B|C|D|E|","|---|---:|---:|---:|---:|---:|"])
    for case in ("solo","collinear","parallel","mixed","dense","wall","dynamic"):
        batch=[next(r for r in rows if r["variant"]==v and r["case"]==case) for v in GROUPS]
        lines.append("|"+case+"|"+"|".join(str(r["score"]) for r in batch)+"|")
    dynamic=next(r for r in rows if r["variant"]=="E" and r["case"]=="dynamic")
    lines.extend(["",f"动态对手在己方半场按 Nav 位姿巡航。E 组对手累计行驶 {dynamic['opponent_travel_mm']:.0f} mm，两车最近中心距 {dynamic['closest_opponent_mm']:.0f} mm。","","## 典型结果",""])
    for r in examples:
        reasons=Counter(r["task_end_reasons"])
        lines.append(f"- E 组种子 {r['seed']}。终场 {r['score']} 分，停车 {r['stops']} 次。记录的任务结束原因包括 "+ "、".join(f"{k}（{n} 次）" for k,n in reasons.most_common(4))+"。")
        if not r["score"]:
            lines.append(f"  该局搜索累计 {r['phase_seconds'].get('SEARCH',0):.2f} 秒，实际推送阶段累计 {r['phase_seconds'].get('PUSH',0):.2f} 秒。")
    lines.extend(["","任务耗时从选择到确认、失败或切换计时。规划可以在同一控制拍拒绝目标，所以 D/E 的全部尝试中位数为零。每局任务时长数组及对应结束原因见逐次 CSV。"])
    lines.extend(["","![典型实跑轨迹](paths.png)","","[逐次实验 CSV](trials.csv) · [轨迹 CSV](trajectories.csv) · [V2.3.5 阶段统计](baseline_stages.csv)"])
    (OUT/"report.md").write_text("\n".join(lines)+"\n",encoding="utf8")


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("--cache",required=True,type=Path)
    args=parser.parse_args()
    OUT.mkdir(exist_ok=True)
    report(args.cache)
