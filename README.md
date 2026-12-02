# 光电象棋智能车

手动驾驶时，地图点击目标要求定位有效。单个摄像头的实际视场随车身转动。短时超量程后，定位模块可用连续围挡扫描重新确认车身位姿。[录像误差图](simulator/experiments/manual_recovery.png)

当前版本 **V2.3.6**。工作台按 **Shift+F12** 启动 120 秒连续推棋，查看多棋选择、车体轨迹及终场得分。[使用手册](simulator/V2.3.6手册.md) · [配对实验](simulator/experiments/v236_results/report.md)

**V2.3.5 单棋对照**。运行工作台按 F12 可验证从寻棋、绕到棋后到推送入区的完整过程。[推棋手册](simulator/V2.3.5手册.md) · [实验报告](simulator/experiments/v235_results/report.md)

**V2.3.4a**。在中央布棋区停车时，已有可靠航向的小车可继续用雷达确认定位。[中心定位手册](simulator/V2.3.4a手册.md) · [三种模式实验](simulator/experiments/v234a_results.md)

V2.3.4 寻棋入口。运行 `py -3.12 simulator/studio.py`，按 F11 观察甲车从发现棋子到停车的过程。[寻棋手册](simulator/V2.3.4手册.md) · [30 组实验结果](simulator/experiments/v234_results/report.md)

**V2.3.3b**。在工作台按 F10，选择分段式或连续式目标位姿导航，输入目标坐标和可选终点航向。实时窗口和回放均可查看参考线、目标与车辆轨迹。[导航手册](simulator/V2.3.3b手册.md) · [轨迹对照图](simulator/experiments/pose_navigation.png)

**V2.3.3a**。高速旋转导致定位失锁后可停稳重新定位，驾驶窗口按 L 手动触发。[使用说明与定量验证](simulator/V2.3.3a手册.md)

V2.3.2。在工作台按 F10 可验证定距、连续多圈转向、圆弧及动作序列。 [操作手册](simulator/V2.3.2手册.md) · [75 组运动实验](simulator/experiments/motion_results.md)

V2.3.1。控制指令按仿真时钟到期，急停后由操作者复位。工作台和命令行均可运行新版本。[操作手册](simulator/V2.3.1手册.md) · [实测与仿真实验记录](simulator/TESTING.md)

V2.2.2 同时显示原始里程计 `Estimated xy` 和点击导航使用的 `Nav xy mm`。顶墙时可直接观察轮子空转造成的定位误差。

当前交付为二维仿真平台和 STM32 底盘控制基线。真实相机识别和自主对弈策略待开发。[雷达采集分析](lidar_analysis/README.md) · [接线与调试入口](开发基本调线.md)

[二维仿真运行说明](simulator/README.md) · [仿真测试记录](simulator/TESTING.md) · [STM32 小车工程说明](AMR_NEW_CodingDay4/README-CodingDay4.md)

V2.2 将 LSM6DS3TR-C 六轴实测数据和四段 PAVO 抓包用于传感器建模，提供带时间戳的雷达、IMU 和编码器接口。[V2.2 操作手册](simulator/V2.2手册.md) · [IMU 标定与独立验证](imu_analysis/README.md)

首次使用可运行 `py -3.12 simulator/studio.py`，在同一个工作台调车、手动驾驶或比较两套算法。[V2.1 操作与动力学说明书](simulator/V2.1手册.md) · [控制器接口](simulator/CONTROLLERS.md)

## 仿真开发基准

常用实验参数集中在图形工作台，保留手动驾驶。每个操作按钮在界面上显示对应快捷键。每次物理升级同步更新操作说明、参数单位和标准实验结果。

## 提交规则

代码、文档和复现实验所需的派生样本随版本提交。大体积原始采集可保存在本地，公开的数据集在说明中列出来源及校验信息。

每次完成项目更改后，自动创建 Git 提交并推送到对应分支。提交说明应写清本次改动的内容。

每次提交后，自动推送到 GitHub 仓库 `llikkm/guangsaitiyi` 的对应分支。当前主分支为 `main`。
