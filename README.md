# Warehouse Robotics Project

Multi-robot warehouse simulation with global path planning, local collision avoidance, and synchronous traffic coordination. Built on **Dorabot Minions**, with Python 3 migration and experiments on congestion around shared loading/unloading ports.

![Thirty-robot simulation from presentation slide 2](docs/images/image1.png)

*An in-progress simulation screenshot, not a final throughput measurement. Black blocks are obstacles; numbered robots move between the upper and lower ports.*

## Research focus

How do dynamic global replanning and coordinated velocity execution affect robot contacts, congestion, throughput, and computation time?

- **LayeredAStar** computes global routes and supports dynamic replanning.
- **RVOPlanner** selects local motion based on neighboring robots.
- **TrafficCoordinator** adjusts proposed velocities before synchronous physics execution.
- Experiment runners instrument contacts, low-progress duration, stagnation, fallback and throughput.

![Coordination workflow from slide 8](docs/images/image4.png)

## Run locally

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

## Experiments and presentation figures

**Result reconciliation is pending.** The owner identifies the presentation as containing updated results, but the supplied ZIP's recorded runs differ. Both versions are retained in [results and provenance](results/README.md); neither is silently substituted for the other.

### Preliminary dynamic-replanning comparison

![Replanning ON/OFF at 10, 20 and 30 robots, presentation slide 5](docs/images/image2.png)

This figure concerns dynamic global replanning. Its ON/OFF comparison must not be conflated with the later TrafficCoordinator experiment.

### Original versus random-obstacle map

![Thirty-robot map comparison from slide 16](docs/images/image14.png)

The presentation labels the left/right columns as original/random-obstacle maps. Reported throughput is 1,728/1,656 PPH. These are presentation results, not a newly executed benchmark.

### Exploratory robot-count scaling

![Scaling experiment from slide 21](docs/images/image21.png)

The saved scaling CSV records 20–60 robots, one seed, five simulated minutes per run. The 70-robot point has no completed result. Zero recorded contacts do not establish freedom from congestion: the recorded 50/60-robot runs deliver no packages. See [recorded metrics](results/scaling_on_20261203_054429/run_results.csv).

## Repository map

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

## Attribution and licence

This is an extension of Dorabot Minions, not an entirely original simulator. The upstream [LICENSE](LICENSE) is retained; this repository does not replace it with a permissive licence. Consult its terms before reuse or redistribution.
