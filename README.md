# Eco-ACC MPC · 电动汽车节能自适应巡航

前车减速时，后车能否通过提前调整车轮力，既维持约 3 秒的跟车时差，又减少用电和顿挫？这个 MATLAB/Simulink 项目用同一套距离域模型预测控制器（MPC）比较两种电耗权重。

在 1.2 km 平路单次减速仿真中，电耗权重从 0.05 提高到 1 后，净电耗降低 **0.80%**，加加速度均方根（RMS jerk）降低 **55.4%**。行程多用 0.011 秒，速度跟踪误差随之增大。

[英文项目报告](docs/Eco-ACC-Report.pdf) · [MPC 源码](acc_mpc.m) · [8 次仿真汇总](results/summary.csv)

![平路单次减速时两种权重下的速度、跟车时差、车轮力、制动力分配、电耗与加加速度](results/lead_braking.png)

## 复现实验

已在 MATLAB R2022b、Simulink 和 Optimization Toolbox 下运行。将 MATLAB 当前目录切换至仓库根目录，执行

```matlab
S = run_eco_acc;
disp(S(:, {'scenario', 'controller', 'net_Wh', 'trip_s', 'jerk_rms_mps3', 'violating_nodes'}))
```

脚本依次运行四种工况，每种各测试跟踪优先和节能优先两套权重。运行时会检查速度与时差边界、车轮力分配、累计用时和终点速度，并更新 [results](results) 中的 CSV 和图像。可用 `open_system('eco_acc_loop')` 查看闭环连线。

## 控制逻辑

![Simulink 闭环模型与信号记录路径](docs/simulink.png)

- [道路模型](acc_road.m) 给出前车经过每个位置时的速度，以及后车遇到的实际坡度。跟车时差是后车与前车经过同一位置的时刻之差，目标为 3 s，约束为 1–8 s。
- [控制器](acc_mpc.m) 每行驶 3 m 更新一次，最多预看 40 段（120 m）。它用动能递推预测车速，再用速度倒数计算时差。求解器采用带解析梯度的 SQP，并用上一轮平移后的力序列热启动。每轮只执行第一段指令。
- [车辆模型](acc_vehicle.m) 将车轮力分配给电机和机械制动，按分段做功更新动能，同时计算电池净电耗。Simulink 的时钟在此表示路程（m），实际行驶时间记录在 CSV 的 `time_s` 列。

[参数文件](acc_parameters.m) 集中定义车辆参数、边界和权重。[批处理入口](run_eco_acc.m) 直接加载仓库中的 [Simulink 模型](eco_acc_loop.slx)。[建模脚本](build_eco_acc.m) 可以另行生成一个同名模型，如需运行请在单独目录中操作。

## 实验结果

两种权重下的车辆质量均为 1200 kg，起点和终点车速均为 18 m/s。每次仿真记录 401 个位置节点，净电耗按 400 个实际行驶路段求和。表中节电率以同工况的跟踪优先策略为基准。

| 工况 | 跟踪优先 (Wh) | 节能优先 (Wh) | 节电率 |
|---|---:|---:|---:|
| [恒速行驶](results/steady.png) | 118.946 | 118.941 | 0.004% |
| [平路单次减速](results/lead_braking.png) | 119.044 | 118.095 | 0.797% |
| [减速并遇到未预告的上坡](results/grade_error.png) | 128.156 | 127.249 | 0.707% |
| [平路两次减速](results/two_slowdowns.png) | 115.921 | 115.113 | 0.697% |

在平路单次减速工况下，前车在 270–342 m 从 18 降至 10 m/s。节能策略在放电路段少用 2.608 Wh，在充电路段少回收 1.659 Wh，合计净省 0.949 Wh。速度跟踪 RMSE 从 0.0079 增至 0.0644 m/s。详见[跟踪优先轨迹](results/lead_braking_tracking.csv)和[节能优先轨迹](results/lead_braking_eco.csv)。

## 适用范围与参考文献

这是 EE528 系统建模与最优控制课程的名义 MPC 仿真。前车速度预览已知，车辆持续向前行驶。坡度实验在 300–600 m 给车辆模型施加 0.5° 上坡，预测模型仍假设平路。8 次仿真的所有采样点均满足速度与时差约束。上述结果仅适用于所列合成工况。

距离域建模和电池能耗拟合参考 S. Yu 等人的论文。课程实验比较同一名义 MPC 的两组权重，原论文还研究了鲁棒优化和实时计算。[IEEE Transactions on Transportation Electrification, 2024](https://doi.org/10.1109/TTE.2023.3340670)
