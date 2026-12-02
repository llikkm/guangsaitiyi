"""V2.1 experiment workbench. Launch from any directory with system Python."""
import copy
from datetime import datetime
import json
import math
from pathlib import Path
import subprocess
import sys
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from sil_core import CONTINUOUS_REFERENCE, configure_push_test, Plant, settings
import push_setup236
from dynamics import vehicle_config
from imu_sensor import GYRO_SENSITIVITY


ROOT = Path(__file__).resolve().parent
LABELS = {
    "mass":"底盘含载荷质量 kg（不含另计推板）","length":"车长 mm","breadth":"车宽 mm",
    "car_height":"车高 mm","cg_x":"底盘重心向前 mm","cg_y":"底盘重心向左 mm",
    "inertia_si":"底盘惯量 kg·m²（0 自动）","track":"轮距 mm","wheel":"轮径 mm",
    "counts":"每轮编码器计数","battery_v":"电池端电压 V","zero_mode":"零 PWM 模式",
    "spec_mode":"电机参数输入方式","rated_v":"额定工作点电压 V","rated_a":"额定工作点电流 A",
    "rated_rpm":"额定电机轴转速 rpm","rated_nm":"额定电机轴输出扭矩 N·m",
    "bumper":"推板形状","bumper_mass":"推板附加质量 kg","bumper_height":"推板高度 mm",
    "bumper_depth":"推板前伸 mm","bumper_width":"推板开口宽 mm","bumper_radius":"板厚的一半 mm",
    "custom_outline":"自定义折线 [[x,y],…] mm","resistance":"电枢电阻 Ω","ke":"反电动势 V·s/rad",
    "kt":"转矩常数 N·m/A","gear":"减速比","efficiency":"传动效率","current_limit":"驱动限流 A",
    "stall_nm":"电机轴堵转扭矩上限 N·m","deadband":"PWM 死区","wheel_inertia":"轮侧等效惯量 kg·m²",
    "tire_mu":"轮胎附着系数","rolling_mu":"滚动阻力系数","long_stiffness":"纵向滑移刚度 N·s/m",
    "side_stiffness":"侧向滑移刚度 N·s/m","piece_mass":"单枚棋子质量 kg","piece_mu":"棋子滑动摩擦系数",
    "contact_friction":"实体表面接触摩擦","elasticity":"实体弹性系数","rate":"物理频率 Hz",
    "motor_hz":"驱动指令锁存 Hz","fps":"显示帧率上限","seed":"布棋种子","seconds":"实验时长 s",
    "speed_factor":"仿真倍率","scene":"实验场景 JSON","controller":"控制器文件","options":"算法参数 JSON"}
LABELS.update({"mode":"传感器误差模式","lidar_model":"雷达扫描方式","imu_hz":"IMU 采样 Hz",
               "encoder_hz":"编码器采样 Hz","lidar_dense_step_deg":"密集模式角间隔 °",
               "lidar_dense_hz":"密集模式扫描 Hz","lidar_fast_rays":"快速模式光束数",
               "lidar_mount_x_mm":"雷达前向偏移 mm","lidar_mount_y_mm":"雷达左向偏移 mm",
               "lidar_mount_yaw_deg":"雷达安装偏航 °","latency_s":"传输延迟 s"})
LABELS.update({
    "lidar_fast_fov_deg":"快速扫描视场 °", "lidar_fast_hz":"快速扫描频率 Hz",
    "lidar_fast_min_mm":"快速模式最近量程 mm", "lidar_fast_max_mm":"快速模式最远量程 mm",
    "lidar_dense_fov_deg":"密集扫描视场 °", "lidar_min_mm":"密集模式最近量程 mm",
    "lidar_max_mm":"密集模式最远量程 mm", "lidar_height_mm":"雷达离地高度 mm",
    "lidar_noise_mm":"测距标准差 mm", "lidar_bias_mm":"测距固定偏差 mm",
    "lidar_quantum_mm":"距离量化步长 mm", "lidar_angle_error_deg":"角度标准差 °",
    "lidar_dropout":"单束丢点概率", "lidar_frame_dropout":"整帧丢失概率",
    "lidar_outlier":"异常距离概率", "lidar_latency_s":"雷达传输延迟 s",
    "lidar_blind_sectors_deg":"盲区列表 [[起角, 止角], …] °",
    "lidar_clutter":"遮挡圆柱 [[x, y, 半径, 高度], …] mm",
    "lidar_stress_blind_deg":"Stress 额外盲区 °", "lidar_stress_frame_loss":"Stress 最低整帧丢失概率",
    "lidar_stress_factor":"雷达干扰倍率", "stress_factor":"IMU 干扰倍率",
    "stress_latency_s":"Stress 编码器延迟 s", "mount_rpy_deg":"安装滚转、俯仰、偏航 °",
    "gyro_bias_dps":"三轴陀螺零偏 °/s", "accel_bias_g":"三轴加速度零偏 g",
    "gyro_noise_dps":"三轴陀螺标准差 °/s", "accel_noise_g":"三轴加速度标准差 g",
    "gyro_walk_dps_sqrt_s":"陀螺零偏随机游走 (°/s)/√s", "accel_walk_g_sqrt_s":"加速度零偏随机游走 g/√s",
    "gyro_range_dps":"陀螺量程 ±°/s", "accel_range_g":"加速度量程 ±g",
    "dps_per_count":"陀螺量化步长 (°/s)/计数", "g_per_count":"加速度量化步长 g/计数",
    "gyro_scale":"三轴陀螺比例系数", "accel_scale":"三轴加速度比例系数"})
LABELS['recovery'] = '启用停稳重新定位'
CHOICES = {'recovery':('true','false'),"mode":("Ideal","Nominal","Stress"),"lidar_model":("fast","dense"),"zero_mode":("brake","coast"),"bumper":("flat","u","custom"),"spec_mode":("constants","rated")}
CHOICES.update(push_setup236.CHOICES)
LABELS.update(variant="对照组 A～E",scenario="布棋场景",fixture="挡板结构",strategy="目标策略",
              free_speed="空载速度 mm/s",approach_speed="绕行速度 mm/s",contact_speed="接触速度 mm/s",
              push_speed="稳定推速 mm/s",goal_speed="门前速度 mm/s",depth_mm="参考挡板深度 mm",
              deadband_mm="横向死区 mm",hysteresis_mm="纠偏迟滞 mm")
CHOICES.update(gyro_range_dps=tuple(GYRO_SENSITIVITY), motion_compensation=("odometry", "off"))
LABELS["motion_compensation"] = "密扫逐束运动补偿"
SURFACES = (("普通",0.72,0.105,0.012),("低附着",0.08,0.05,0.008),("粗糙",0.9,0.35,0.025))
SOURCES = ("假设","理论","厂商标称","实测")
VEHICLE = ("mass","length","breadth","car_height","cg_x","cg_y","inertia_si","track","wheel","counts",
           "battery_v","zero_mode","tire_mu","rolling_mu","long_stiffness","side_stiffness","bumper",
           "bumper_mass","bumper_height","bumper_depth","bumper_width","bumper_radius","custom_outline")


def encode(value):
    return value if isinstance(value,str) else json.dumps(value,ensure_ascii=False)


ACTION_NAMES = {"pose_segmented":"目标位姿 · 分段式","pose_continuous":"目标位姿 · 连续式","velocity":"速度与角速度", "heading":"指定航向行驶", "distance":"行驶指定距离",
                "rotate_by":"相对转角", "rotate_to":"绝对航向", "arc":"圆弧", "stop":"停车"}
MOTION_FIELDS = {"velocity": ("speed","omega","duration","accel","angular_accel"),
                 "heading": ("speed","angle","duration","accel","angular_accel"),
                 "distance": ("distance","speed","accel"), "rotate_by": ("angle","turn_speed","angular_accel"),
                 "rotate_to": ("angle","turn_speed","angular_accel"), "arc": ("radius","angle","speed","turn_speed","accel","angular_accel"),
                 "stop": ()}
for name in ("pose_segmented","pose_continuous"):
    MOTION_FIELDS[name] = ("x","y","angle","speed","turn_speed","accel")
MOTION_VALUES = {"x":1100,"y":800,"speed":200,"omega":0,"duration":2,"accel":500,"angular_accel":180,
                 "distance":500,"angle":90,"turn_speed":150,"radius":300,"timeout":""}
MOTION_LABELS = {"x":"目标 X mm","y":"目标 Y mm","speed":"线速度 mm/s","omega":"角速度 °/s","duration":"持续时间 s","accel":"线加速度 mm/s²",
                 "angular_accel":"角加速度 °/s²","distance":"距离 mm","angle":"角度 °",
                 "turn_speed":"转速 °/s","radius":"半径 mm","timeout":"超时 s（可留空）"}


def validate_motion(test):
    from motion import validate_actions
    if type(test["team"]) is not int or test["team"] not in (0, 1):
        raise ValueError("请选择甲车或乙车")
    validate_actions(test["actions"])


class MotionEditor:
    def __init__(self, workbench):
        self.ui = workbench
        self.win = tk.Toplevel(workbench.root)
        self.win.title("运动动作测试")
        self.win.transient(workbench.root)
        self.win.resizable(True, True)
        box = ttk.Frame(self.win, padding=12)
        box.pack(fill="both", expand=True)
        config = workbench.base.get("motion_test", {})
        self.actions = copy.deepcopy(config.get("actions", []))
        self.team = tk.StringVar(value=("甲车","乙车")[config.get("team", 0)])
        self.mode = tk.StringVar(value="动作序列" if len(self.actions)>1 else "单个动作")
        self.kind = tk.StringVar(value=ACTION_NAMES["distance"])
        for row, (label, variable, choices) in enumerate((
                ("车辆",self.team,("甲车","乙车")), ("执行方式",self.mode,("单个动作","动作序列")),
                ("动作类型",self.kind,tuple(ACTION_NAMES.values())))):
            ttk.Label(box,text=label).grid(row=row,column=0,sticky="w")
            combo = ttk.Combobox(box,textvariable=variable,values=choices,state="readonly")
            combo.grid(row=row,column=1,sticky="ew",pady=2)
            if variable is self.kind:
                combo.bind("<<ComboboxSelected>>",lambda _:self.edit_fields())
        self.params = ttk.Frame(box)
        self.params.grid(row=3,column=0,columnspan=2,sticky="ew",pady=5)
        self.listbox = tk.Listbox(box,height=5,exportselection=False)
        self.listbox.grid(row=4,column=0,columnspan=2,sticky="nsew")
        self.listbox.bind("<<ListboxSelect>>", self.select)
        box.columnconfigure(1,weight=1)
        box.rowconfigure(4,weight=1)
        bar = ttk.Frame(box)
        bar.grid(row=5,column=0,columnspan=2,pady=5,sticky="w")
        for name,fn in (("加入序列",self.append),("更新选中项",self.replace),("删除选中项",self.remove)):
            ttk.Button(bar,text=name,command=fn).pack(side="left",padx=2)
        footer = ttk.Frame(box)
        footer.grid(row=6,column=0,columnspan=2,sticky="ew",pady=5)
        ttk.Button(footer,text="应用到方案",command=lambda:self.apply(False)).pack(side="left")
        ttk.Button(footer,text="启动并录制",command=lambda:self.apply(True)).pack(side="left",padx=5)
        ttk.Button(footer,text="关闭",command=self.win.destroy).pack(side="right")
        self.refresh()
        self.edit_fields(self.actions[0] if self.actions else None)

    def edit_fields(self, action=None):
        for child in self.params.winfo_children(): child.destroy()
        if action is not None:
            self.kind.set(ACTION_NAMES[action["kind"]])
        kind = self.action_kind()
        self.values = {}
        fields = (*MOTION_FIELDS[kind],"timeout") if kind!="stop" else ()
        self.extra = {k:v for k,v in (action or {}).items() if k not in ("kind", *fields)}
        for i,key in enumerate(fields):
            optional = key in ("timeout","duration") or (kind=="heading" and key=="angle")
            value = action.get(key,"" if optional else MOTION_VALUES[key]) if action else MOTION_VALUES[key]
            if kind.startswith("pose_") and key=="angle":
                value = (action or {}).get(key,"")
            var = tk.StringVar(value=value)
            self.values[key] = var
            title = MOTION_LABELS[key]
            if kind.startswith("pose_") and key=="angle": title = "终点航向 °（可留空）"
            if key=="duration": title += "（留空持续运行）"
            if kind=="heading" and key=="angle": title += "（留空保持当前航向）"
            ttk.Label(self.params,text=title).grid(row=i,column=0,sticky="w",pady=2)
            ttk.Entry(self.params,textvariable=var).grid(row=i,column=1,sticky="ew",padx=6)
        self.params.columnconfigure(1,weight=1)

    def action_kind(self):
        return next(k for k,v in ACTION_NAMES.items() if v == self.kind.get())

    def action(self):
        value = {"kind":self.action_kind(), **self.extra}
        for key,var in self.values.items():
            if not var.get().strip() and (key in ("timeout","duration") or
                                         ((value["kind"]=="heading" or value["kind"].startswith("pose_")) and key=="angle")): continue
            try:
                number = float(var.get())
                if not math.isfinite(number): raise ValueError
            except ValueError:
                raise ValueError(f"请检查{MOTION_LABELS[key]}") from None
            value[key] = number
        return value

    def select(self, _):
        selection = self.listbox.curselection()
        if selection: self.edit_fields(self.actions[selection[0]])

    def refresh(self):
        self.listbox.delete(0,"end")
        for i,action in enumerate(self.actions,1):
            brief = "  ".join(f"{MOTION_LABELS[k]} {v:g}" for k,v in action.items() if k in MOTION_LABELS)
            self.listbox.insert("end",f"{i}. {ACTION_NAMES[action['kind']]}  {brief}")

    def append(self):
        try: self.actions.append(self.action())
        except ValueError as exc: return messagebox.showerror("动作参数",str(exc),parent=self.win)
        self.mode.set("动作序列")
        self.refresh()

    def replace(self):
        selection = self.listbox.curselection()
        if selection:
            try: self.actions[selection[0]] = self.action()
            except ValueError as exc: return messagebox.showerror("动作参数",str(exc),parent=self.win)
            self.refresh()

    def remove(self):
        selection = self.listbox.curselection()
        if selection:
            del self.actions[selection[0]]
            self.refresh()

    def apply(self, launch):
        try:
            actions = self.actions if self.mode.get()=="动作序列" else [self.action()]
            if not actions: raise ValueError("请先加入至少一个动作")
            test = dict(team=("甲车","乙车").index(self.team.get()),actions=copy.deepcopy(actions))
            validate_motion(test)
        except (KeyError,TypeError,ValueError) as exc:
            return messagebox.showerror("动作参数",str(exc),parent=self.win)
        self.ui.base["motion_test"] = test
        self.ui.motion_info.set(f"{self.team.get()} · {len(actions)} 个动作")
        self.win.destroy()
        if launch: self.ui.launch(False, motion=True)


def validate_profile(o):
    c = o["config"]
    if "motion_test" in o:
        validate_motion(o["motion_test"])
        if not o.get("safety") or not o.get("sensors"):
            raise ValueError("动作测试需要启用传感器和底盘安全控制的方案")
    if "safety" in o:
        timeout = o["safety"]["command_timeout_s"]
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("命令有效期须为有限正数")
    if c.get("speed_integral_limit", 0) < 0:
        raise ValueError("积分上限须非负")
    if "sensors" in o:
        imu = o["sensors"]["imu"]
        if imu["gyro_range_dps"] > 32768 * imu["dps_per_count"]:
            raise ValueError("陀螺量程超出 16 位计数可表示范围，请核对量化步长")
    if len(o["teams"]) != 2: raise ValueError("方案需要两辆车")
    if type(o["fps"]) is not int or o["fps"] < 1: raise ValueError("帧率须为正整数")
    if min(c[k] for k in ("piece_mass","range_mm","speed","gravity_mm_s2")) <= 0 or c["rays"] < 2:
        raise ValueError("请检查质量、速度和雷达参数")
    if min(c[k] for k in ("piece_mu","contact_friction","elasticity","laser_height")) < 0:
        raise ValueError("摩擦、弹性系数和雷达高度须非负")
    run = o.get("run",{"seed":42,"seconds":120,"speed_factor":1.})
    if min(run["seconds"],run["speed_factor"]) <= 0: raise ValueError("时长和倍率须大于零")
    vehicles = [vehicle_config(c,team,o["dynamics"],i) for i,team in enumerate(o["teams"])]
    Plant(c,run["seed"],o["scene"],vehicles,o.get("sensors"),[t.get("camera") for t in o["teams"]])


class Workbench:
    def __init__(self,root):
        self.root = root
        root.title("光电象棋 V2.3.6 · 运动控制实验台")
        root.geometry("940x710")
        root.minsize(800,540)
        self.note = tk.StringVar(value="修改参数后开始实验；每次运行独立保存配置和记录。")
        ttk.Label(root,textvariable=self.note,padding=8).pack(fill="x")
        self.book = ttk.Notebook(root)
        self.book.pack(fill="both",expand=True,padx=10)
        self.book.enable_traversal()
        bar = ttk.Frame(root,padding=8)
        bar.pack(fill="x")
        for name,key,callback in (("切换地面","F4",self.surface),("手动驾驶","F5",lambda:self.launch(True)),("算法实验","F6",lambda:self.launch(False)),
                                  ("保存方案","F7",self.save),("载入方案","F8",self.load),("回放日志","F9",self.replay)):
            ttk.Button(bar,text=f"{name} [{key}]",command=callback).pack(side="left",padx=3)
            root.bind(f"<{key}>",lambda e,fn=callback:fn())
        root.bind("<F12>",lambda _:self.launch(False,push=True))
        root.bind("<Shift-F12>",lambda _:self.launch(False,continuous=True))
        root.bind("<F11>",lambda _:self.launch(False,search=True))
        root.bind("<F10>",lambda _:self.motion_editor())
        self.populate(settings(CONTINUOUS_REFERENCE))

    def motion_editor(self):
        if not self.base.get("safety") or not self.base.get("sensors"):
            return messagebox.showinfo("动作测试","请载入带传感器和安全控制的实验方案")
        MotionEditor(self)

    def surface(self):
        self.surface_index = (self.surface_index+1)%len(SURFACES)
        name,tire,piece,roll = SURFACES[self.surface_index]
        changes = {"piece_mu":piece,"tire_mu":tire,"rolling_mu":roll}
        for path,_,var,src in self.fields:
            if path[-1] in changes:
                var.set(str(changes[path[-1]]))
                src.set("假设")
        self.note.set(f"地面预设：{name}。两车轮胎 μ={tire}，棋子 μ={piece}，滚阻系数={roll}。")

    def page(self,name):
        frame = ttk.Frame(self.book)
        self.book.add(frame,text=name)
        canvas = tk.Canvas(frame,highlightthickness=0)
        scroll = ttk.Scrollbar(frame,command=canvas.yview)
        canvas.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right",fill="y")
        canvas.pack(fill="both",expand=True)
        inner = ttk.Frame(canvas,padding=10)
        window = canvas.create_window(0,0,anchor="nw",window=inner)
        inner.bind("<Configure>",lambda e:canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.bind("<Configure>",lambda e:canvas.itemconfigure(window,width=e.width))
        inner.columnconfigure(1,weight=1)
        return inner

    def field(self,page,path,key,value,source=True):
        row = page.grid_size()[1]
        ttk.Label(page,text=LABELS.get(key,key)).grid(row=row,column=0,sticky="w",pady=3,padx=4)
        var = tk.StringVar(value=encode(value))
        if key in CHOICES:
            entry = ttk.Combobox(page,textvariable=var,values=CHOICES[key],state="readonly")
        else:
            entry = ttk.Entry(page,textvariable=var)
        entry.grid(row=row,column=1,sticky="ew",padx=8)
        tag = ".".join(map(str,path))
        src = tk.StringVar(value=self.base.get("sources",{}).get(tag,"假设"))
        if source:
            ttk.Combobox(page,textvariable=src,values=SOURCES,state="readonly",width=9).grid(row=row,column=2)
        self.fields.append((path,value,var,src if source else None))
        return var

    def populate(self,options):
        for tab in self.book.tabs(): self.root.nametowidget(tab).destroy()
        self.base = copy.deepcopy(options)
        if "sensors" in self.base:
            self.base["sensors"]["lidar"].setdefault("motion_compensation", "off")
            self.base["sensors"]["lidar"].setdefault("recovery", False)
        self.fields = []
        self.surface_index = 0
        run = options.get("run",{"seed":42,"seconds":120,"speed_factor":1.0})
        self.base["run"] = dict(run)
        page = self.page("实验与场地")
        if options.get("safety") and options.get("sensors"):
            test = options.get("motion_test")
            summary = f"{'甲乙'[test['team']]}车 · {len(test['actions'])} 个动作" if test else "尚未配置动作"
            self.motion_info = tk.StringVar(value=summary)
            ttk.Button(page,text="动作测试 [F10]",command=self.motion_editor).grid(row=0,column=0,sticky="w")
            ttk.Label(page,textvariable=self.motion_info).grid(row=0,column=1,sticky="w",padx=8)
        if any("camera" in t for t in options["teams"]):
            ttk.Button(page,text="甲车单棋寻棋 [F11]",command=lambda:self.launch(False,search=True)).grid(
                row=page.grid_size()[1],column=0,sticky="w")
        if "push" in options:
            ttk.Button(page,text="甲车单棋推送 [F12]",command=lambda:self.launch(False,push=True)).grid(
                row=page.grid_size()[1],column=0,sticky="w")
            self.field(page,("push","speed"),"推送速度 mm/s",options["push"]["speed"],False)
        if "push_experiment" in options:
            experiment = ttk.LabelFrame(page,text="V2.3.6 连续推棋实验",padding=6)
            experiment.grid(row=page.grid_size()[1],column=0,columnspan=3,sticky="ew")
            experiment.columnconfigure(1,weight=1)
            ttk.Button(experiment,text="启动连续推棋 [Shift+F12]",
                       command=lambda:self.launch(False,continuous=True)).grid(row=0,column=0,sticky="w")
            for key,value in options["push_experiment"].items():
                self.field(experiment,("push_experiment",key),key,value,False)
        if "safety" in options:
            if "speed_integral_limit" in options["config"]:
                self.field(page,("config","speed_integral_limit"),"轮速误差积分上限 mm",
                           options["config"]["speed_integral_limit"])
            key = "command_timeout_s"
            self.field(page,("safety",key),"命令有效期 s",options["safety"][key],False)
        for key,value in run.items(): self.field(page,("run",key),key,value,False)
        self.field(page,("fps",),"fps",options["fps"],False)
        self.field(page,("scene",),"scene",options["scene"],False)
        for key in ("piece_mass","piece_mu","contact_friction","elasticity","rate","motor_hz","pid_hz",
                    "encoder_hz","imu_hz","control_hz","navigation_hz","scan_rate","speed_kp","speed_ki","speed_kd",
                    "fov","range_mm","rays","laser_height","gyro_bias","speed","arrival","approach_gain","turn_gain"):
            if "sensors" in options and key in ("fov","range_mm","rays","laser_height","gyro_bias","scan_rate"):
                continue
            self.field(page,("config",key),key,options["config"][key])
        if "sensors" in options:
            sensors = self.base["sensors"]
            page = self.page("传感器")
            self.field(page,("sensors","mode"),"mode",sensors["mode"],False)
            for group, title in (("lidar","PAVO 雷达"),("imu","LSM6DS3TR-C"),("encoder","TIM3 / TIM8")):
                ttk.Label(page,text=title).grid(row=page.grid_size()[1],column=0,sticky="w",pady=8)
                variables = {}
                for key,value in sensors[group].items():
                    if key == "bridge_center":
                        continue
                    variables[key] = self.field(page,("sensors",group,key),key,value,
                                                key not in ("lidar_model", "motion_compensation","recovery"))
                if group == "imu":
                    scale, step = variables["gyro_range_dps"], variables["dps_per_count"]
                    scale.trace_add("write", lambda *_: step.set(GYRO_SENSITIVITY[float(scale.get())]))
        for i,team in enumerate(options["teams"]):
            name = "甲乙"[i]
            v,motors = vehicle_config(options["config"],team,options["dynamics"],i)
            page = self.page(name+"车")
            self.field(page,("teams",i,"controller"),"controller",team["controller"],False)
            self.field(page,("teams",i,"options"),"options",team.get("options",{}),False)
            if "camera" in team:
                ttk.Label(page,text="虚拟相机 · 驾驶窗口按 V 启动寻棋").grid(row=page.grid_size()[1],column=0)
                for key,value in team["camera"].items():
                    self.field(page,("teams",i,"camera",key),key,value,False)
                self.field(page,("teams",i,"target_team"),"寻棋阵营（0 甲 / 1 乙）",team.get("target_team",i),False)
            for key in VEHICLE: self.field(page,("teams",i,"vehicle",key),key,v[key])
            for side,motor in zip(("left","right"),motors):
                page = self.page(name+("左" if side=="left" else "右")+"电机")
                for key,value in motor.items(): self.field(page,("teams",i,side,key),key,value)

    def collect(self, push=False):
        o = copy.deepcopy(self.base)
        for path,base,var,src in self.fields:
            try:
                text = var.get()
                if isinstance(base,(list,tuple,dict)): value = json.loads(text)
                elif isinstance(base,bool): value = json.loads(text.lower())
                elif isinstance(base,str): value = text
                elif path[0] == "sensors" and type(base) is int: value = int(text)
                elif path[-1] in ("seed","rate","fps","counts","rays"): value = int(text)
                else: value = float(text)
                if isinstance(value,float) and not math.isfinite(value): raise ValueError("finite value required")
            except (TypeError,ValueError) as exc:
                raise ValueError(f"{LABELS.get(path[-1],path[-1])}：{exc}") from exc
            dest = o
            for k in path[:-1]:
                dest = dest[k] if isinstance(dest,list) else dest.setdefault(k,{})
            dest[path[-1]] = value
            if src: o.setdefault("sources",{})[".".join(map(str,path))] = src.get()
        if push:
            configure_push_test(o,0,o["run"]["seed"])
        validate_profile(o)
        return o

    def save(self):
        try:
            o = self.collect()
            path = filedialog.asksaveasfilename(defaultextension=".json",filetypes=[("实验方案","*.json")])
            if path: Path(path).write_text(json.dumps(o,ensure_ascii=False,indent=2),encoding="utf8")
        except (ValueError,OSError,TypeError,KeyError) as exc: messagebox.showerror("保存方案",str(exc))

    def load(self):
        path = filedialog.askopenfilename(filetypes=[("实验方案","*.json *.toml")])
        if not path: return
        try:
            o = settings(path) if path.endswith(".toml") else json.loads(Path(path).read_text(encoding="utf8"))
            if "dynamics" not in o: raise ValueError("请选择 V2.1 方案")
            o.setdefault("safety", {"command_timeout_s": 0.15})
            validate_profile(o)
            self.populate(o)
        except (ValueError,OSError,TypeError,KeyError) as exc: messagebox.showerror("载入方案",str(exc))

    def spawn(self,args):
        process = subprocess.Popen([sys.executable,str(ROOT/"sil.py"),*map(str,args)],cwd=ROOT)
        def poll():
            if process.poll() is None: self.root.after(500,poll)
            elif process.returncode: self.note.set(f"实验进程退出，错误码 {process.returncode}。请检查参数和控制器。")
        self.root.after(500,poll)

    def launch(self,manual,motion=False,search=False,push=False,continuous=False):
        try:
            o = self.collect(push=True) if push else self.collect()
            if not motion: o.pop("motion_test",None)
            o.pop("search_test",None)
            if not push: o.pop("push_test",None)
            o.pop("continuous_push",None)
            if continuous:
                push_setup236.configure(o,o.get("push_experiment",{}),0,o["run"]["seed"])
                validate_profile(o)
            if search:
                if not o["teams"][0].get("camera",{}).get("enabled"):
                    raise ValueError("请先启用甲车相机")
                o["scene"] = dict(pieces=[[int(o["teams"][0].get("target_team",0)),6,1350,950]])
                o["search_test"] = 0
            folder = ROOT/"runs"/datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            folder.mkdir(parents=True)
            profile = folder/"profile.json"
            profile.write_text(json.dumps(o,ensure_ascii=False,indent=2),encoding="utf8")
            r = o["run"]
            args = ["--profile",profile,"--gui","--record",folder/"run.jsonl","--seconds",r["seconds"],
                    "--speed",r["speed_factor"],"--seed",r["seed"]]
            if manual: args.append("--manual")
            self.spawn(args)
            self.note.set(f"本次实验记录：{folder.name}/run.jsonl")
        except (OSError,ValueError,TypeError,KeyError) as exc: messagebox.showerror("启动实验",str(exc))

    def replay(self):
        path = filedialog.askopenfilename(initialdir=ROOT/"runs",filetypes=[("实验日志","*.jsonl")])
        if path: self.spawn(["--gui","--replay",path])


if __name__ == "__main__":
    root = tk.Tk()
    Workbench(root)
    root.mainloop()
