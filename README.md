# 多机器人仓储仿真与交通协调 | Warehouse Robotics Project

[中文](#zh-cn) · [English](#en)

<a id="zh-cn"></a>

## 中文

基于 **Dorabot Minions** 的仓储多机器人研究项目，围绕共享装卸口附近的路径冲突与拥堵，结合全局路径规划、局部避障和同步速度协调，分析安全性、通行效率与计算开销之间的关系。

![30 台机器人仓储仿真](docs/images/image1.png)

*演示文稿第 2 页的运行截图：黑色区域为障碍物，编号机器人在上下装卸口之间移动。截图中的即时吞吐量不是完整实验结果。*

**技术栈：** Python、Pygame、Box2D、NumPy；LayeredAStar 全局规划、RVO 局部规划与 TrafficCoordinator 速度协调。

### 方法与实现

| 层次 | 实现 | 作用 |
|---|---|---|
| 全局路径 | `LayeredAStar` | 规划至目标点的路线，支持动态重规划 |
| 局部运动 | `RVOPlanner` | 根据周边机器人选择局部运动 |
| 交通协调 | `TrafficCoordinator` | 汇总运动状态、调整候选速度，再同步提交至物理引擎 |
| 实验记录 | 配对与规模实验脚本 | 记录吞吐量、接触、低进展时间、停滞、回退和计算耗时 |

项目保留 Python 3 迁移说明、配置和实验入口。研究重点是不同控制机制对共享区域拥堵的影响，而非仅比较单条路径长度。

![同步交通协调流程](docs/images/image4.png)

### 模拟与实验展示

#### 动态全局重规划

![10、20、30 台机器人的动态重规划对照](docs/images/image2.png)

该图来自演示文稿第 5 页，比较动态重规划开关。这里的 ON/OFF **不等同于**后续 TrafficCoordinator 的开关实验。

#### 地图变化

![原始地图与随机障碍地图对照](docs/images/image14.png)

演示文稿第 16 页将左右两列标为原始地图与随机障碍地图，报告吞吐量分别为 1728 与 1656 PPH（每小时包裹数）。这是演示文稿中的记录，不是本次重新运行的结果。

#### 机器人数量扩展

![机器人规模扩展实验](docs/images/image21.png)

已有 CSV 记录了 20–60 台机器人、单随机种子、每轮 5 分钟仿真时间的探索性实验；70 台机器人没有已完成记录。零接触不代表没有拥堵：已保存的 50/60 台机器人实验中，包裹交付量为零。

**实验状态：** 较新演示文稿与已归档 CSV 的部分吞吐量及指标标签尚未核对一致，因此暂不据此宣称“协调提高吞吐量”或“消除停滞”。两套数据及差异均保留在[实验记录说明](results/README.md)。

### 本地运行

建议使用独立环境。原迁移记录基于 Windows / Python 3.12；本次文档维护没有重新验证全部依赖安装。

```bash
python -m venv .venv
# 激活虚拟环境后：
python -m pip install -r requirements.txt
cd src
python simulator.py
# 或运行 5 分钟仿真时间：
python simulator.py -t 5
```

按 Q 退出。配置位于 `src/config.json`；参考[安装说明](PYTHON3_MIGRATION.md)与[操作手册](USER_MANUAL.md)。

在仓库根目录查看实验入口及迁移检查：

```bash
python src/run_paired_coordination_experiments.py --help
python src/run_paired_coordination_experiments.py --dry-run
python src/run_scaling_experiments.py --help
python test_python3.py
```

`--dry-run` 检查隔离副本中的实验插桩，不代表已经完成仿真或性能验证。

### 代码导航与来源

- `src/simulator.py`：仿真主循环；`src/traffic_coordination.py`：速度协调。
- `src/agents/`：机器人状态机与感知；`src/global_planners/`、`src/local_planners/`：规划器。
- `src/run_*experiments.py`：实验编排；`results/`：精简指标与结果说明。
- `docs/images/`：演示文稿原始图片；`uml/`：上游架构和状态机图。

本项目在 Dorabot Minions 上扩展，并非从零原创整个仿真平台。保留上游 [LICENSE](LICENSE)，使用或再分发前请阅读其条款。单种子探索结果与待核实数据不用于泛化性能承诺。

---

<a id="en"></a>

## English

Multi-robot warehouse simulation with global path planning, local collision avoidance, and synchronous traffic coordination. Built on **Dorabot Minions**, with Python 3 migration and experiments on congestion around shared loading/unloading ports.

![Thirty-robot simulation from presentation slide 2](docs/images/image1.png)

*An in-progress simulation screenshot, not a final throughput measurement. Black blocks are obstacles; numbered robots move between the upper and lower ports.*

### Research focus

How do dynamic global replanning and coordinated velocity execution affect robot contacts, congestion, throughput, and computation time?

- **LayeredAStar** computes global routes and supports dynamic replanning.
- **RVOPlanner** selects local motion based on neighboring robots.
- **TrafficCoordinator** adjusts proposed velocities before synchronous physics execution.
- Experiment runners instrument contacts, low-progress duration, stagnation, fallback and throughput.

![Coordination workflow from slide 8](docs/images/image4.png)

### Run locally

Use a dedicated Python environment. The supplied migration notes document the original Windows/Python 3.12 environment; dependency installation has not been revalidated during documentation cleanup.

```bash
python -m venv .venv
# Activate .venv for your shell, then:
python -m pip install -r requirements.txt
cd src
python simulator.py
# Five simulated minutes:
python simulator.py -t 5
```

Use Q to exit. See [installation notes](PYTHON3_MIGRATION.md) and [controls](USER_MANUAL.md). Configuration lives in `src/config.json`.

From the repository root, inspect the controlled experiment runner before launching long simulations:

```bash
python src/run_paired_coordination_experiments.py --help
python src/run_paired_coordination_experiments.py --dry-run
python src/run_scaling_experiments.py --help
python test_python3.py
```

The dry run checks isolated instrumentation; it is not a completed simulation or a performance benchmark.

### Experiments and presentation figures

**Result reconciliation is pending.** The owner identifies the presentation as containing updated results, but the supplied ZIP's recorded runs differ. Both versions are retained in [results and provenance](results/README.md); neither is silently substituted for the other.

#### Preliminary dynamic-replanning comparison

![Replanning ON/OFF at 10, 20 and 30 robots, presentation slide 5](docs/images/image2.png)

This figure concerns dynamic global replanning. Its ON/OFF comparison must not be conflated with the later TrafficCoordinator experiment.

#### Original versus random-obstacle map

![Thirty-robot map comparison from slide 16](docs/images/image14.png)

The presentation labels the left/right columns as original/random-obstacle maps. Reported throughput is 1,728/1,656 PPH. These are presentation results, not a newly executed benchmark.

#### Exploratory robot-count scaling

![Scaling experiment from slide 21](docs/images/image21.png)

The saved scaling CSV records 20–60 robots, one seed, five simulated minutes per run. The 70-robot point has no completed result. Zero recorded contacts do not establish freedom from congestion: the recorded 50/60-robot runs deliver no packages. See [recorded metrics](results/scaling_on_20261203_054429/run_results.csv).

### Repository map

| Path | Purpose |
|---|---|
| `src/simulator.py` | Simulation entry point |
| `src/traffic_coordination.py` | Velocity coordination |
| `src/agents/` | Agent state machine and sensing |
| `src/global_planners/`, `src/local_planners/` | Route and motion planners |
| `src/run_*experiments.py` | Experiment orchestration |
| `results/` | Compact recorded metrics and result caveats |
| `docs/images/` | Original images extracted from the supplied presentation |
| `uml/` | Upstream architecture and state-machine diagrams |

Runtime logs, copied experiment workspaces and backup source files are excluded from the maintained source tree. Empty package initializers remain intentional.

### Attribution and licence

This is an extension of Dorabot Minions, not an entirely original simulator. The upstream [LICENSE](LICENSE) is retained; this repository does not replace it with a permissive licence. Consult its terms before reuse or redistribution.
