# 仓储实验记录与数据口径 | Experiment records and unresolved presentation differences

[中文](#zh-cn) · [English](#en)

<a id="zh-cn"></a>

## 中文

本目录记录实验来源、指标定义及尚未解决的差异，便于将演示图与实际运行记录对应起来。

### 来源与展示

来源为项目归档 `dorabot_minions-python3.zip` 及 21 页 “IP Meeting 3” 演示文稿。[README 中的图片](../README.md)分别来自第 2、5、8、16、21 页，保留原始图像。本次文档整理未重新运行仿真。

### 配对交通协调实验：结果待核实

已归档运行条件：30 台机器人、45 × 20 地图、36 个障碍物、4 个装载口与 4 个卸载口；采用 LayeredAStar + RVOPlanner，每轮 5 分钟仿真时间，配对种子 42–44。

| 种子 | PPT OFF PPH | PPT ON PPH | CSV OFF PPH | CSV ON PPH |
|---:|---:|---:|---:|---:|
| 42 | 1800 | 1672 | 1800 | 672 |
| 43 | 1836 | 772 | 1836 | 72 |
| 44 | 1740 | 660 | 1740 | 660 |

项目作者确认 PPT 包含更新结果，但对应的新运行记录尚未加入仓库。第 17 页 ON 平均值写为 1368，其三项可见数据的算术平均约为 1034.7；旧 CSV 的平均值为 468。上述数据仍待核对，暂不形成统一吞吐量结论。

第 18 页将 4650/3266/4901 放在低进展相关标签下，旧 CSV 中这些数值实际对应 OFF 的机器人接触事件数；ON 接触数为零。CSV 的低进展时间则为 OFF 542/536/580、ON 3862/6674/4280 机器人秒。需先明确新实验与指标定义，再判断停滞是否改善。

第 9 页“保持吞吐量”的表述是初步展示结论，不能直接由旧配对记录证明。

### 数据文件

- [配对实验指标](paired_on_off_20261203_043542/run_results.csv)
- [规模扩展指标](scaling_on_20261203_054429/run_results.csv)

CSV 保留归档指标值，省略机器特定的命令与路径列。完整日志和隔离实验副本仍以原始归档为准。

规模实验只有单种子，70 台机器人没有已完成结果；原报告的一致性检查标为 false，原因仍需核查。因此图表用于探索，不作为已经确认的容量边界。接触事件、低进展机器人秒和最大停滞秒是不同指标；低进展是诊断代理量，不是形式化死锁证明。

---

<a id="en"></a>

## English

Sources: the owner-supplied `dorabot_minions-python3.zip` and the 21-slide “IP Meeting 3” presentation. Images in `docs/images/` are unmodified embedded images from slides 2, 5, 8, 16 and 21 respectively. No simulation was rerun for this documentation update.

### Paired coordination study — do not treat the two sources as reconciled

Archived run conditions: 30 robots, 45 × 20 map with 36 obstacles, 4 loading and 4 unloading ports, LayeredAStar + RVOPlanner, five simulated minutes, paired seeds 42–44.

| Seed | PPT OFF PPH | PPT ON PPH | Archived CSV OFF PPH | Archived CSV ON PPH |
|---:|---:|---:|---:|---:|
| 42 | 1800 | 1672 | 1800 | 672 |
| 43 | 1836 | 772 | 1836 | 72 |
| 44 | 1740 | 660 | 1740 | 660 |

The owner states that the PPT includes updated results. The corresponding updated run records are not yet available here. Slide 17 also prints an ON average of 1368; its three visible ON entries average approximately 1034.7. The archived CSV mean is 468. These figures remain unresolved; no consolidated throughput conclusion is claimed.

Slide 18 labels 4650/3266/4901 as low-progress-related values, while the archived CSV assigns those exact values to `robot_robot_contact_events` (OFF), with zero ON contacts. Its actual low-progress robot-seconds are OFF 542/536/580 and ON 3862/6674/4280. Clarify the updated experiment and metric definition before using the slide to claim reduced stagnation.

The slide 9 statement about retaining throughput is preliminary presentation wording, not a conclusion established by the archived paired runs.

### Data retained

- [Paired run metrics](paired_on_off_20261203_043542/run_results.csv)
- [Scaling run metrics](scaling_on_20261203_054429/run_results.csv)

These compact CSVs preserve metric values from the ZIP. Machine-specific command, log-directory and telemetry-directory columns were omitted. The full original archive remains the source for raw logs and isolated experiment snapshots.

The scaling study has one seed and no completed 70-robot run. Its original report marks consistency checks as false, so the plotted results should remain exploratory until those checks are investigated. Contact episodes, low-progress robot-seconds and stagnation seconds are different measures; low-progress is a diagnostic proxy, not formal deadlock proof.
