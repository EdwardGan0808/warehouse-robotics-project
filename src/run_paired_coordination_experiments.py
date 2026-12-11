#!/usr/bin/env python3
"""Paired ON/OFF experiment runner for Dorabot warehouse traffic coordination.

Put this file in the project's src directory and run it there.

Design:
- 30 robots, 45x20 map, 4 loading + 4 unloading ports.
- LayeredAStar + RVOPlanner; dynamic global replanning remains enabled.
- Three paired seeds (42, 43, 44), each with one Coordination ON and one OFF run.
- Pair order alternates ON/OFF, OFF/ON, ON/OFF.
- Runs execute sequentially for 5 simulated minutes each.

Safety and reproducibility:
- The original project is never edited. A temporary instrumented copy is made
  under experiment_logs/paired_on_off_<timestamp>/workspace.
- Only the temporary copy gets: an environment-controlled coordination flag,
  environment-controlled spawn seed, independent per-loading-port task RNG,
  and passive telemetry hooks. Planner/agent/coordination algorithm logic is
  not changed.
- The per-port task RNG is important: the current NaiveAgent has an unused
  randrange() call, and dynamic replanning changes how often it consumes the
  module-global RNG. Separating task generation from that RNG prevents ON/OFF
  runs from receiving different future random item destinations merely because
  the treatment consumed a different number of random draws.
- The script verifies initial spawn positions and initial loading-port item
  queues match within each pair before accepting the pair as matched.

No simulation is launched by --dry-run.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import time
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
SIMULATOR = ROOT / "simulator.py"
COORDINATOR = ROOT / "traffic_coordination.py"
NAIVE_AGENT = ROOT / "agents" / "naive_agent.py"
SENSOR = ROOT / "agents" / "sensor.py"
LOADING_PORT = ROOT / "setup_environment" / "loading_port.py"
CONFIG = ROOT / "config.json"

SIM_MINUTES_DEFAULT = 5.0
TIMEOUT_MINUTES_DEFAULT = 60.0
PAIR_SEEDS_DEFAULT = [42, 43, 44]

# The exact 36-obstacle layout used in the user's structured-map experiments.
ORIGINAL_OBSTACLES = (
    "(6,4,2),(10,4,2),(14,4,2),(18,4,2),(22,4,2),(26,4,2),"
    "(30,4,2),(34,4,2),(38,4,2),"
    "(6,7,2),(10,7,2),(14,7,2),(18,7,2),(22,7,2),(26,7,2),"
    "(30,7,2),(34,7,2),(38,7,2),"
    "(6,12,2),(10,12,2),(14,12,2),(18,12,2),(22,12,2),(26,12,2),"
    "(30,12,2),(34,12,2),(38,12,2),"
    "(6,15,2),(10,15,2),(14,15,2),(18,15,2),(22,15,2),(26,15,2),"
    "(30,15,2),(34,15,2),(38,15,2)"
)

# This module is injected into the isolated workspace. It records telemetry
# without changing the planner's selected velocities or the physics response.
TELEMETRY_MODULE = r'''from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path
from agents.sensor import SensorContactListener


class ExperimentTelemetry:
    LOW_PROGRESS_WINDOW_SECONDS = 2.0
    LOW_PROGRESS_DISTANCE_METERS = 0.10
    GOAL_TOLERANCE_METERS = 0.20
    ACTIVE_TRAVEL_STATES = {"CRUISE", "EXITING"}

    def __init__(self, simulator):
        self.simulator = simulator
        self.output_dir = Path(os.environ.get("DORABOT_TELEMETRY_DIR", "experiment_telemetry"))
        self.output_dir.mkdir(parents=True, exist_ok=True)
        self.contact_active = {}
        self.contact_events = []
        self.contact_pair_seconds = 0.0
        self.max_contact_duration = 0.0
        self.progress_state = {}
        self.low_progress_episodes = []
        self.low_progress_robot_seconds = 0.0
        self.max_stagnation_duration = 0.0
        self.queue_wait_robot_seconds = 0.0
        self.coordination_durations = []
        self._finalized = False
        self.initial_conditions = None

    def now(self):
        sim = self.simulator
        try:
            return max(0.0, float(sim.get_simulator_time()))
        except Exception:
            return max(0.0, float(getattr(sim, "time", 0.0)))

    @staticmethod
    def _agent_id_from_fixture(fixture):
        try:
            if bool(fixture.sensor):
                return None
            user_data = fixture.body.userData
            value = getattr(user_data, "id", None)
            return int(value) if value is not None else None
        except Exception:
            return None

    def contact_begin(self, contact):
        a = self._agent_id_from_fixture(contact.fixtureA)
        b = self._agent_id_from_fixture(contact.fixtureB)
        if a is None or b is None or a == b:
            return
        pair = tuple(sorted((a, b)))
        if pair in self.contact_active:
            return
        body_a = self.simulator.b2_objects.get(pair[0])
        body_b = self.simulator.b2_objects.get(pair[1])
        pos_a = list(map(float, body_a.position)) if body_a is not None else None
        pos_b = list(map(float, body_b.position)) if body_b is not None else None
        event = {
            "robot_id_1": pair[0],
            "robot_id_2": pair[1],
            "start_time_s": self.now(),
            "end_time_s": None,
            "duration_s": None,
            "start_position_1": pos_a,
            "start_position_2": pos_b,
        }
        self.contact_active[pair] = event
        self.contact_events.append(event)

    def contact_end(self, contact):
        a = self._agent_id_from_fixture(contact.fixtureA)
        b = self._agent_id_from_fixture(contact.fixtureB)
        if a is None or b is None or a == b:
            return
        pair = tuple(sorted((a, b)))
        event = self.contact_active.pop(pair, None)
        if event is not None:
            self._close_contact(event, self.now())

    def _close_contact(self, event, end_time):
        if event.get("end_time_s") is not None:
            return
        duration = max(0.0, float(end_time) - float(event["start_time_s"]))
        event["end_time_s"] = float(end_time)
        event["duration_s"] = duration
        self.contact_pair_seconds += duration
        self.max_contact_duration = max(self.max_contact_duration, duration)

    def record_coordination_runtime(self, elapsed_seconds):
        self.coordination_durations.append(max(0.0, float(elapsed_seconds)))

    @staticmethod
    def _distance_to_box(x, y, box):
        x0, y0, x1, y1 = box
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        return math.hypot(dx, dy)

    def record_fallback_from_coordinator(self, sim, coordinator):
        context = getattr(coordinator, "last_fallback_context", None)
        diagnostics = getattr(coordinator, "last_diagnostics", None)
        if not context or not diagnostics or not diagnostics.get("fallback"):
            return
        agents, positions, preferred, velocities, radii, limits, boxes = context
        now = self.now()
        near_pairs = []
        nearest_pair = None
        nearest_distance = None
        n = len(agents)
        for i in range(n):
            for j in range(i + 1, n):
                dx = float(positions[i][0]) - float(positions[j][0])
                dy = float(positions[i][1]) - float(positions[j][1])
                distance = math.hypot(dx, dy)
                if nearest_distance is None or distance < nearest_distance:
                    nearest_distance = distance
                    nearest_pair = [int(agents[i].id), int(agents[j].id)]
                interaction_range = float(radii[i]) + float(radii[j]) + 0.04 + 0.6 * (float(limits[i]) + float(limits[j]))
                if distance <= interaction_range:
                    near_pairs.append({
                        "robot_id_1": int(agents[i].id),
                        "robot_id_2": int(agents[j].id),
                        "distance_m": distance,
                        "interaction_range_m": interaction_range,
                    })
        agent_rows = []
        for i, agent in enumerate(agents):
            x, y = float(positions[i][0]), float(positions[i][1])
            obstacle_distances = [self._distance_to_box(x, y, box) for box in boxes]
            agent_rows.append({
                "robot_id": int(agent.id),
                "state": getattr(getattr(agent, "state", None), "name", "UNKNOWN"),
                "position": [x, y],
                "preferred_velocity": [float(v) for v in preferred[i]],
                "coordinated_velocity": [float(v) for v in velocities[i]],
                "nearest_obstacle_distance_m": min(obstacle_distances) if obstacle_distances else None,
            })
        event = {
            "simulation_time_s": now,
            "residual": float(diagnostics.get("residual", 0.0)),
            "nearest_pair": nearest_pair,
            "nearest_pair_distance_m": nearest_distance,
            "nearby_pairs": near_pairs,
            "agents": agent_rows,
        }
        with (self.output_dir / "fallback_events.jsonl").open("a", encoding="utf-8") as f:
            f.write(json.dumps(event, ensure_ascii=False) + "\n")

    def capture_initial_state(self, sim):
        agents = []
        for agent in sorted(sim.agents, key=lambda a: a.id):
            body = sim.b2_objects[agent.id]
            agents.append({
                "id": int(agent.id),
                "x": float(body.position[0]),
                "y": float(body.position[1]),
            })
        loading_ports = []
        for port in sorted(sim.environment.loading_ports.values(), key=lambda p: p.id):
            loading_ports.append({
                "id": int(port.id),
                "initial_item_destinations": [int(item.destination_port_id) for item in port.items],
            })
        obstacles = []
        for obstacle in sim.environment.obstacles.values():
            obstacles.append({
                "x": float(obstacle.location.x),
                "y": float(obstacle.location.y),
                "width": float(obstacle.dimension[0]),
                "height": float(obstacle.dimension[1]),
            })
        obstacles.sort(key=lambda x: (x["x"], x["y"], x["width"], x["height"]))
        config = {}
        try:
            with open("config.json", "r", encoding="utf-8") as f:
                raw = json.load(f)
            config = {
                "agents": raw.get("agents", {}),
                "environment": raw.get("environment", {}),
                "simulator": raw.get("simulator", {}),
            }
        except Exception:
            pass
        self.initial_conditions = {
            "spawn_seed": int(os.environ.get("DORABOT_SPAWN_SEED", "200")),
            "task_seed": int(os.environ.get("DORABOT_TASK_SEED", "200")),
            "agents": agents,
            "loading_ports": loading_ports,
            "obstacles": obstacles,
            "config": config,
        }
        with (self.output_dir / "initial_conditions.json").open("w", encoding="utf-8") as f:
            json.dump(self.initial_conditions, f, indent=2)

    def _close_progress_episode(self, robot_id, state):
        if not state or state.get("low_start_s") is None:
            return
        end = state.get("low_last_end_s")
        if end is None:
            return
        start = float(state["low_start_s"])
        duration = max(0.0, float(end) - start)
        if duration <= 0.0:
            return
        self.low_progress_episodes.append({
            "robot_id": int(robot_id),
            "start_time_s": start,
            "end_time_s": float(end),
            "duration_s": duration,
            "goal_x": state["goal"][0],
            "goal_y": state["goal"][1],
        })
        self.max_stagnation_duration = max(self.max_stagnation_duration, duration)
        state["low_start_s"] = None
        state["low_last_end_s"] = None

    def after_step(self, sim):
        now = float(sim.get_simulator_time())
        dt = float(sim.TIME_STEP)
        for agent in sim.agents:
            state_name = getattr(getattr(agent, "state", None), "name", "UNKNOWN")
            body = sim.b2_objects[agent.id]
            speed = math.hypot(float(body.linearVelocity[0]), float(body.linearVelocity[1]))
            if state_name in ("QUEUING", "PREQUEUE") and speed < 0.05:
                self.queue_wait_robot_seconds += dt

            destination = getattr(agent, "destination_location", None)
            active = (
                state_name in self.ACTIVE_TRAVEL_STATES
                and destination is not None
            )
            if not active:
                old = self.progress_state.pop(agent.id, None)
                self._close_progress_episode(agent.id, old)
                continue

            goal = (float(destination.x), float(destination.y))
            x, y = float(body.position[0]), float(body.position[1])
            distance = math.hypot(goal[0] - x, goal[1] - y)
            if distance <= self.GOAL_TOLERANCE_METERS:
                old = self.progress_state.pop(agent.id, None)
                self._close_progress_episode(agent.id, old)
                continue

            state = self.progress_state.get(agent.id)
            if state is None or state.get("goal") != goal:
                self._close_progress_episode(agent.id, state)
                self.progress_state[agent.id] = {
                    "goal": goal,
                    "window_start_s": now,
                    "window_start_distance_m": distance,
                    "low_start_s": None,
                    "low_last_end_s": None,
                }
                continue

            window = self.LOW_PROGRESS_WINDOW_SECONDS
            if now - state["window_start_s"] + 1e-9 < window:
                continue
            progress = state["window_start_distance_m"] - distance
            window_end = state["window_start_s"] + window
            if progress < self.LOW_PROGRESS_DISTANCE_METERS:
                if state["low_start_s"] is None:
                    state["low_start_s"] = state["window_start_s"]
                state["low_last_end_s"] = window_end
                self.low_progress_robot_seconds += window
            else:
                self._close_progress_episode(agent.id, state)
            state["window_start_s"] = now
            state["window_start_distance_m"] = distance

    def finalize(self):
        if self._finalized:
            return self.summary()
        end_time = float(getattr(self.simulator, "time", self.now()))
        for pair, event in list(self.contact_active.items()):
            self._close_contact(event, end_time)
            self.contact_active.pop(pair, None)
        for robot_id, state in list(self.progress_state.items()):
            self._close_progress_episode(robot_id, state)
        self._finalized = True
        return self.summary()

    def summary(self):
        durations_ms = sorted(x * 1000.0 for x in self.coordination_durations)
        count = len(durations_ms)
        total_s = sum(self.coordination_durations)
        p95 = durations_ms[max(0, math.ceil(0.95 * count) - 1)] if count else 0.0
        fallback_path = self.output_dir / "fallback_events.jsonl"
        fallback_count = 0
        if fallback_path.exists():
            with fallback_path.open("r", encoding="utf-8") as f:
                fallback_count = sum(1 for _ in f)
        return {
            "robot_robot_contact_events": len(self.contact_events),
            "robot_robot_contact_pair_seconds": self.contact_pair_seconds,
            "maximum_robot_robot_contact_duration_s": self.max_contact_duration,
            "low_progress_robot_seconds": self.low_progress_robot_seconds,
            "low_progress_episodes": len(self.low_progress_episodes),
            "maximum_stagnation_duration_s": self.max_stagnation_duration,
            "queue_wait_robot_seconds": self.queue_wait_robot_seconds,
            "coordination_calls": count,
            "coordination_runtime_total_s": total_s,
            "coordination_runtime_average_ms": (total_s * 1000.0 / count) if count else 0.0,
            "coordination_runtime_p95_ms": p95,
            "coordination_runtime_maximum_ms": max(durations_ms) if durations_ms else 0.0,
            "fallback_event_records": fallback_count,
        }

    def write(self):
        self.output_dir.mkdir(parents=True, exist_ok=True)
        contact_fields = ["robot_id_1", "robot_id_2", "start_time_s", "end_time_s", "duration_s", "start_position_1", "start_position_2"]
        with (self.output_dir / "contacts.csv").open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=contact_fields)
            writer.writeheader()
            writer.writerows(self.contact_events)
        progress_fields = ["robot_id", "start_time_s", "end_time_s", "duration_s", "goal_x", "goal_y"]
        with (self.output_dir / "low_progress_episodes.csv").open("w", newline="", encoding="utf-8-sig") as f:
            writer = csv.DictWriter(f, fieldnames=progress_fields)
            writer.writeheader()
            writer.writerows(self.low_progress_episodes)
        summary = self.summary()
        with (self.output_dir / "telemetry_summary.json").open("w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2)
        return summary


class ExperimentContactListener(SensorContactListener):
    def __init__(self, telemetry):
        super().__init__()
        self.telemetry = telemetry

    def BeginContact(self, contact):
        self.telemetry.contact_begin(contact)
        super().BeginContact(contact)

    def EndContact(self, contact):
        self.telemetry.contact_end(contact)
        super().EndContact(contact)
'''

METRIC_PATTERNS = {
    "sim_time_seconds": r"Time in seconds:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "packages_delivered": r"Number of Packages Delivered:\s*(\d+)",
    "throughput_pph": r"Throughput \(PPH\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "dynamic_replanning_calls": r"Total dynamic replanning calls:\s*(\d+)",
    "total_dynamic_planning_seconds": r"Total dynamic planning time \(seconds\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "coordination_fallback_steps": r"Traffic coordination fallback steps:\s*(\d+)",
    "coordination_max_residual": r"Traffic coordination maximum constraint residual:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "robot_robot_contact_events": r"Robot-Robot Contact Events:\s*(\d+)",
    "robot_robot_contact_pair_seconds": r"Robot-Robot Contact Pair-seconds:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "maximum_robot_robot_contact_duration_s": r"Maximum Robot-Robot Contact Duration \(s\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "low_progress_robot_seconds": r"Low-progress Robot-seconds:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "low_progress_episodes": r"Low-progress Episodes:\s*(\d+)",
    "maximum_stagnation_duration_s": r"Maximum Stagnation Duration \(s\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "queue_wait_robot_seconds": r"Queue-wait Robot-seconds:\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "coordination_calls": r"Coordination Calls:\s*(\d+)",
    "coordination_runtime_total_s": r"Coordination Runtime Total \(s\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "coordination_runtime_average_ms": r"Coordination Runtime Average \(ms\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "coordination_runtime_p95_ms": r"Coordination Runtime P95 \(ms\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "coordination_runtime_maximum_ms": r"Coordination Runtime Maximum \(ms\):\s*([-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?)",
    "fallback_event_records": r"Fallback Event Records:\s*(\d+)",
}

INTEGER_METRICS = {
    "packages_delivered", "dynamic_replanning_calls", "coordination_fallback_steps",
    "robot_robot_contact_events", "low_progress_episodes", "coordination_calls",
    "fallback_event_records",
}


def replace_once(text: str, old: str, new: str, label: str) -> str:
    count = text.count(old)
    if count != 1:
        raise RuntimeError(f"Patch precondition failed for {label}: expected one match, found {count}.")
    return text.replace(old, new, 1)


def validate_project(root: Path) -> dict[str, Path]:
    paths = {
        "simulator": root / "simulator.py",
        "coordinator": root / "traffic_coordination.py",
        "naive": root / "agents" / "naive_agent.py",
        "sensor": root / "agents" / "sensor.py",
        "loading_port": root / "setup_environment" / "loading_port.py",
        "config": root / "config.json",
        "rvo": root / "local_planners" / "rvo_planner.py",
    }
    missing = [str(p) for p in paths.values() if not p.is_file()]
    if missing:
        raise RuntimeError("Missing required project files:\n  " + "\n  ".join(missing))

    sim = paths["simulator"].read_text(encoding="utf-8", errors="replace")
    coord = paths["coordinator"].read_text(encoding="utf-8", errors="replace")
    naive = paths["naive"].read_text(encoding="utf-8", errors="replace")
    lp = paths["loading_port"].read_text(encoding="utf-8", errors="replace")
    config = json.loads(paths["config"].read_text(encoding="utf-8"))

    required_sim = [
        "ENABLE_TRAFFIC_COORDINATION = True",
        "from traffic_coordination import TrafficCoordinator",
        "self.traffic_coordinator = TrafficCoordinator()",
        "contactListener = SensorContactListener()",
        "self.traffic_coordinator.apply(self)",
        "spawn_agents_random_seed = 200",
        "Simulator.step_counter += 1",
        "simulator.run(show_visualisation)",
        'print("Traffic coordination maximum constraint residual:", simulator.traffic_coordinator.max_residual)',
    ]
    for marker in required_sim:
        if sim.count(marker) != 1:
            raise RuntimeError(f"Expected exactly one simulator.py marker {marker!r}; found {sim.count(marker)}.")
    if not re.search(r"(?m)^\s*ENABLE_DYNAMIC_REPLANNING\s*=\s*True\s*$", naive):
        raise RuntimeError("Dynamic global replanning is not visibly enabled in agents/naive_agent.py. Aborting.")
    if lp.count("random.randrange(0, self.num_unloading_ports)") != 2:
        raise RuntimeError("Unexpected LoadingPort task RNG implementation; refusing to patch blindly.")
    if "self.id = LoadingPort.counter" not in lp:
        raise RuntimeError("LoadingPort ID initialization marker not found.")

    env = config.get("environment", {})
    agents = config.get("agents", {})
    simulator = config.get("simulator", {})
    if float(agents.get("cruise_speed", -1)) != 1.5:
        raise RuntimeError(f"Expected cruise_speed=1.5 in config.json, found {agents.get('cruise_speed')}.")
    if int(env.get("resolution", -1)) != 1:
        raise RuntimeError(f"Expected resolution=1 in config.json, found {env.get('resolution')}.")
    if int(simulator.get("steps_per_sec", -1)) != 60:
        raise RuntimeError(f"Expected steps_per_sec=60 in config.json, found {simulator.get('steps_per_sec')}.")
    return paths


def patch_workspace(workspace: Path) -> None:
    sim_path = workspace / "simulator.py"
    sim = sim_path.read_text(encoding="utf-8")
    sim = replace_once(
        sim,
        "ENABLE_TRAFFIC_COORDINATION = True",
        'import os as _experiment_os\nENABLE_TRAFFIC_COORDINATION = _experiment_os.environ.get("DORABOT_ENABLE_TRAFFIC_COORDINATION", "1").strip().lower() in ("1", "true", "yes", "on")',
        "environment-controlled coordination flag",
    )
    sim = replace_once(
        sim,
        "from traffic_coordination import TrafficCoordinator",
        "from traffic_coordination import TrafficCoordinator\nfrom experiment_telemetry import ExperimentTelemetry, ExperimentContactListener",
        "telemetry import",
    )
    sim = replace_once(
        sim,
        "self.traffic_coordinator = TrafficCoordinator()",
        "self.telemetry = ExperimentTelemetry(self)\n        self.traffic_coordinator = TrafficCoordinator()",
        "telemetry initialization",
    )
    sim = replace_once(
        sim,
        "contactListener = SensorContactListener()",
        "contactListener = ExperimentContactListener(self.telemetry)",
        "instrumented contact listener",
    )
    sim = replace_once(
        sim,
        "            self.traffic_coordinator.apply(self)",
        "            _coordination_start = time.perf_counter()\n            self.traffic_coordinator.apply(self)\n            self.telemetry.record_coordination_runtime(time.perf_counter() - _coordination_start)\n            self.telemetry.record_fallback_from_coordinator(self, self.traffic_coordinator)",
        "coordination runtime instrumentation",
    )
    sim = replace_once(
        sim,
        "        Simulator.step_counter += 1",
        "        Simulator.step_counter += 1\n        self.telemetry.after_step(self)",
        "per-step progress instrumentation",
    )
    sim = replace_once(
        sim,
        "    spawn_agents_random_seed = 200",
        '    spawn_agents_random_seed = int(os.environ.get("DORABOT_SPAWN_SEED", "200"))',
        "spawn seed injection",
    )
    sim = replace_once(
        sim,
        "            port.get_random_item(simulator.environment.num_unloading_ports)\n    \n    simulator.run(show_visualisation)",
        "            port.get_random_item(simulator.environment.num_unloading_ports)\n\n    simulator.telemetry.capture_initial_state(simulator)\n    simulator.run(show_visualisation)\n    simulator.telemetry.finalize()\n    simulator.telemetry.write()",
        "initial-state snapshot and telemetry finalization",
    )
    telemetry_prints = '''\n    telemetry = simulator.telemetry.summary()\n    print("Robot-Robot Contact Events:", telemetry["robot_robot_contact_events"])\n    print("Robot-Robot Contact Pair-seconds:", round(telemetry["robot_robot_contact_pair_seconds"], 6))\n    print("Maximum Robot-Robot Contact Duration (s):", round(telemetry["maximum_robot_robot_contact_duration_s"], 6))\n    print("Low-progress Robot-seconds:", round(telemetry["low_progress_robot_seconds"], 6))\n    print("Low-progress Episodes:", telemetry["low_progress_episodes"])\n    print("Maximum Stagnation Duration (s):", round(telemetry["maximum_stagnation_duration_s"], 6))\n    print("Queue-wait Robot-seconds:", round(telemetry["queue_wait_robot_seconds"], 6))\n    print("Coordination Calls:", telemetry["coordination_calls"])\n    print("Coordination Runtime Total (s):", round(telemetry["coordination_runtime_total_s"], 6))\n    print("Coordination Runtime Average (ms):", round(telemetry["coordination_runtime_average_ms"], 6))\n    print("Coordination Runtime P95 (ms):", round(telemetry["coordination_runtime_p95_ms"], 6))\n    print("Coordination Runtime Maximum (ms):", round(telemetry["coordination_runtime_maximum_ms"], 6))\n    print("Fallback Event Records:", telemetry["fallback_event_records"])\n'''
    sim = replace_once(
        sim,
        '    print("Traffic coordination maximum constraint residual:", simulator.traffic_coordinator.max_residual)\n',
        '    print("Traffic coordination maximum constraint residual:", simulator.traffic_coordinator.max_residual)\n' + telemetry_prints,
        "telemetry summary output",
    )
    sim_path.write_text(sim, encoding="utf-8")

    # Add passive fallback context capture. The actual coordinate() algorithm
    # and all velocity calculations remain unchanged.
    coord_path = workspace / "traffic_coordination.py"
    coord = coord_path.read_text(encoding="utf-8")
    coord = replace_once(
        coord,
        "        self.max_residual = max(self.max_residual, diagnostics['residual'])\n",
        "        self.max_residual = max(self.max_residual, diagnostics['residual'])\n"
        "        self.last_diagnostics = diagnostics\n"
        "        self.last_fallback_context = (agents, positions, preferred, velocities, radii, limits, boxes) if diagnostics['fallback'] else None\n",
        "fallback context instrumentation",
    )
    coord_path.write_text(coord, encoding="utf-8")

    # Isolate task generation RNG per loading port. Without this, NaiveAgent's
    # unused randrange() call consumes the same global RNG used by LoadingPort,
    # so ON/OFF runs can diverge in future task destinations.
    lp_path = workspace / "setup_environment" / "loading_port.py"
    lp = lp_path.read_text(encoding="utf-8")
    lp = replace_once(lp, "import random\n", "import random\nimport os\n", "task RNG os import")
    lp = replace_once(
        lp,
        "        self.id = LoadingPort.counter\n",
        "        self.id = LoadingPort.counter\n        self._task_rng = random.Random(int(os.environ.get(\"DORABOT_TASK_SEED\", \"200\")) + self.id)\n",
        "per-port task RNG initialization",
    )
    lp = lp.replace("random.randrange(0, self.num_unloading_ports)", "self._task_rng.randrange(0, self.num_unloading_ports)")
    lp_path.write_text(lp, encoding="utf-8")

    (workspace / "experiment_telemetry.py").write_text(TELEMETRY_MODULE, encoding="utf-8")


def ignore_project_copy(directory: str, names: list[str]) -> set[str]:
    ignored = {
        "experiment_logs", "backups", "__pycache__", ".git", ".venv", "venv",
        ".pytest_cache", ".mypy_cache", ".idea", ".vscode",
    }
    return {name for name in names if name in ignored}


def copy_and_patch_workspace(source_root: Path, workspace: Path) -> None:
    shutil.copytree(source_root, workspace, ignore=ignore_project_copy)
    patch_workspace(workspace)
    files = [
        workspace / "simulator.py",
        workspace / "traffic_coordination.py",
        workspace / "setup_environment" / "loading_port.py",
        workspace / "experiment_telemetry.py",
    ]
    for path in files:
        py_compile_cmd = [sys.executable, "-m", "py_compile", str(path)]
        completed = subprocess.run(py_compile_cmd, cwd=workspace, capture_output=True, text=True)
        if completed.returncode != 0:
            raise RuntimeError(
                f"Compile check failed for {path}:\n{completed.stdout}\n{completed.stderr}"
            )


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def parse_metrics(output: str) -> dict[str, Any]:
    result: dict[str, Any] = {}
    for key, pattern in METRIC_PATTERNS.items():
        matches = re.findall(pattern, output, flags=re.IGNORECASE | re.MULTILINE)
        raw = matches[-1] if matches else None
        if raw is None:
            result[key] = None
        elif key in INTEGER_METRICS:
            result[key] = int(raw)
        else:
            result[key] = float(raw)
    enabled = re.findall(
        r"Shared traffic coordination enabled:\s*(True|False)",
        output,
        flags=re.IGNORECASE,
    )
    result["coordination_enabled"] = enabled[-1].lower() == "true" if enabled else None
    return result


def build_command(workspace: Path, minutes: float) -> list[str]:
    return [
        sys.executable, "-u", str(workspace / "simulator.py"),
        "-t", str(minutes),
        "--agent", "30",
        "--port", "4", "4",
        "--size", "45", "20",
        "--gp", "LayeredAStar",
        "--lp", "RVOPlanner",
        "--obstacle", ORIGINAL_OBSTACLES,
    ]


def terminate_process(proc: subprocess.Popen | None) -> None:
    if proc is None or proc.poll() is not None:
        return
    try:
        proc.terminate()
        proc.wait(timeout=10)
    except Exception:
        try:
            proc.kill()
            proc.wait(timeout=5)
        except Exception:
            pass


def run_one(
    workspace: Path,
    output_dir: Path,
    baseline_config: bytes,
    pair_id: int,
    seed: int,
    mode: str,
    minutes: float,
    timeout_minutes: float,
) -> dict[str, Any]:
    run_id = f"pair{pair_id}_seed{seed}_{mode.lower()}"
    run_dir = output_dir / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    telemetry_dir = run_dir / "telemetry"
    telemetry_dir.mkdir()
    log_path = run_dir / f"{run_id}.log"
    command = build_command(workspace, minutes)

    # Restore the exact baseline config before each run; process_cmd() edits it.
    (workspace / "config.json").write_bytes(baseline_config)
    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    env["DORABOT_ENABLE_TRAFFIC_COORDINATION"] = "1" if mode == "ON" else "0"
    env["DORABOT_SPAWN_SEED"] = str(seed)
    env["DORABOT_TASK_SEED"] = str(seed)
    env["DORABOT_TELEMETRY_DIR"] = str(telemetry_dir)

    command_text = subprocess.list2cmdline(command)
    print(f"\n[START] {run_id}", flush=True)
    print(f"        seed={seed} mode={mode} duration={minutes:g} simulated minutes", flush=True)
    print(f"        log={log_path}", flush=True)
    start = time.perf_counter()
    return_code = None
    error = ""
    proc = None
    try:
        with log_path.open("w", encoding="utf-8", errors="replace") as log:
            log.write("[COMMAND] " + command_text + "\n")
            log.write(f"[ENV] DORABOT_ENABLE_TRAFFIC_COORDINATION={env['DORABOT_ENABLE_TRAFFIC_COORDINATION']}\n")
            log.write(f"[ENV] DORABOT_SPAWN_SEED={seed}\n")
            log.write(f"[ENV] DORABOT_TASK_SEED={seed}\n\n")
            log.flush()
            proc = subprocess.Popen(
                command,
                cwd=str(workspace),
                env=env,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
            deadline = start + timeout_minutes * 60.0
            last_notice = start
            while proc.poll() is None:
                now = time.perf_counter()
                if now >= deadline:
                    terminate_process(proc)
                    error = f"Timed out after {timeout_minutes:g} wall-clock minutes."
                    break
                if now - last_notice >= 60.0:
                    print(f"        {run_id}: still running ({(now-start)/60.0:.1f} wall minutes)", flush=True)
                    last_notice = now
                time.sleep(1.0)
            return_code = proc.poll()
    except KeyboardInterrupt:
        terminate_process(proc)
        raise
    except Exception as exc:
        terminate_process(proc)
        error = f"Runner exception: {type(exc).__name__}: {exc}"

    wall_seconds = round(time.perf_counter() - start, 3)
    output = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    metrics = parse_metrics(output)
    expected_enabled = mode == "ON"
    required = list(METRIC_PATTERNS) + ["coordination_enabled"]
    missing = [key for key in required if metrics.get(key) is None]
    initial_path = telemetry_dir / "initial_conditions.json"
    telemetry_summary_path = telemetry_dir / "telemetry_summary.json"
    if not initial_path.is_file():
        missing.append("initial_conditions.json")
    if not telemetry_summary_path.is_file():
        missing.append("telemetry_summary.json")

    if error:
        status = "TIMEOUT" if error.startswith("Timed out") else "FAILED"
    elif return_code != 0:
        status = "FAILED"
        error = f"Simulator exited with return code {return_code}."
    elif missing:
        status = "FAILED"
        error = "Missing required metrics/files: " + ", ".join(missing)
    elif metrics["coordination_enabled"] is not expected_enabled:
        status = "FAILED"
        error = f"Coordination flag mismatch: expected {expected_enabled}, got {metrics['coordination_enabled']}."
    elif metrics["sim_time_seconds"] < minutes * 60.0 * 0.98:
        status = "FAILED"
        error = f"Simulation ended early at {metrics['sim_time_seconds']} seconds."
    else:
        status = "PASS"

    initial_hash = sha256_file(initial_path) if initial_path.is_file() else ""
    row = {
        "run_id": run_id,
        "pair_id": pair_id,
        "seed": seed,
        "mode": mode,
        "status": status,
        "agents": 30,
        "map": "original_36_obstacle_map",
        "simulated_minutes_requested": minutes,
        "return_code": return_code,
        "wall_time_seconds": wall_seconds,
        "initial_conditions_sha256": initial_hash,
        "missing_metrics": ";".join(missing),
        "log_file": str(log_path),
        "telemetry_dir": str(telemetry_dir),
        "command": command_text,
        "error": error,
        **metrics,
    }
    print(
        f"[DONE] {run_id}: {status} | delivered={metrics.get('packages_delivered')} | "
        f"PPH={metrics.get('throughput_pph')} | contacts={metrics.get('robot_robot_contact_events')} | "
        f"low-progress={metrics.get('low_progress_robot_seconds')} robot-s | "
        f"coord-runtime={metrics.get('coordination_runtime_total_s')} s",
        flush=True,
    )
    if error:
        print("       " + error, flush=True)
    return row


def load_initial_conditions(row: dict[str, Any]) -> Any:
    path = Path(row["telemetry_dir"]) / "initial_conditions.json"
    if not path.is_file():
        return None
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def paired_rows(run_rows: list[dict[str, Any]], seeds: list[int]) -> list[dict[str, Any]]:
    output = []
    for pair_id, seed in enumerate(seeds, start=1):
        pair = [r for r in run_rows if r["pair_id"] == pair_id]
        on = next((r for r in pair if r["mode"] == "ON"), None)
        off = next((r for r in pair if r["mode"] == "OFF"), None)
        on_initial = load_initial_conditions(on) if on else None
        off_initial = load_initial_conditions(off) if off else None
        matched = on_initial is not None and off_initial is not None and on_initial == off_initial
        row: dict[str, Any] = {
            "pair_id": pair_id,
            "seed": seed,
            "on_status": on["status"] if on else "MISSING",
            "off_status": off["status"] if off else "MISSING",
            "initial_conditions_match": matched,
        }
        metrics = [
            "packages_delivered", "throughput_pph", "robot_robot_contact_events",
            "robot_robot_contact_pair_seconds", "low_progress_robot_seconds",
            "low_progress_episodes", "maximum_stagnation_duration_s",
            "queue_wait_robot_seconds", "coordination_fallback_steps",
            "coordination_runtime_total_s", "coordination_runtime_average_ms",
            "coordination_runtime_p95_ms", "coordination_runtime_maximum_ms",
        ]
        for metric in metrics:
            on_value = on.get(metric) if on else None
            off_value = off.get(metric) if off else None
            row[f"on_{metric}"] = on_value
            row[f"off_{metric}"] = off_value
            row[f"delta_on_minus_off_{metric}"] = (
                float(on_value) - float(off_value)
                if on_value is not None and off_value is not None else None
            )
        off_contacts = off.get("robot_robot_contact_events") if off else None
        on_contacts = on.get("robot_robot_contact_events") if on else None
        row["contact_reduction_percent"] = (
            (float(off_contacts) - float(on_contacts)) / float(off_contacts) * 100.0
            if off_contacts not in (None, 0) and on_contacts is not None else None
        )
        off_lp = off.get("low_progress_robot_seconds") if off else None
        on_lp = on.get("low_progress_robot_seconds") if on else None
        row["low_progress_reduction_percent"] = (
            (float(off_lp) - float(on_lp)) / float(off_lp) * 100.0
            if off_lp not in (None, 0) and on_lp is not None else None
        )
        row["throughput_change_percent"] = (
            (float(on.get("throughput_pph")) - float(off.get("throughput_pph")))
            / float(off.get("throughput_pph")) * 100.0
            if on and off and off.get("throughput_pph") not in (None, 0)
            and on.get("throughput_pph") is not None else None
        )
        row["pair_valid"] = bool(
            on and off and on["status"] == "PASS" and off["status"] == "PASS" and matched
        )
        output.append(row)
    return output


def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = list(dict.fromkeys(key for row in rows for key in row.keys()))
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def mean_sd(values: list[float]) -> tuple[float | None, float | None]:
    if not values:
        return None, None
    return statistics.mean(values), (statistics.stdev(values) if len(values) >= 2 else 0.0)


def write_report(path: Path, run_rows: list[dict[str, Any]], pairs: list[dict[str, Any]], seeds: list[int], minutes: float) -> None:
    lines = [
        "# 30-Robot Traffic Coordination ON/OFF Paired Experiment",
        "",
        "## Experimental conditions",
        "",
        "- Robots: 30",
        "- Map: original fixed 36-obstacle map, 45 x 20 m",
        "- Ports: 4 loading + 4 unloading",
        "- Global planner: LayeredAStar",
        "- Local planner: RVOPlanner",
        "- Dynamic global replanning: ON in both conditions",
        "- Simulation duration: %.1f simulated minutes per run" % minutes,
        "- Treatment variable: synchronous Traffic Coordination ON/OFF only",
        "- Pair seeds: %s" % ", ".join(map(str, seeds)),
        "- Each seed uses the same spawn positions and per-port initial item sequence in its ON/OFF pair; the runner checks the saved initial-state files for exact equality.",
        "",
        "## Paired results (ON minus OFF)",
        "",
        "| Pair | Seed | Initial state matched | Valid | Delivered Δ | PPH Δ | Contacts Δ | Low-progress robot-s Δ | Max stagnation Δ (s) | ON fallback | ON coordination runtime (s) |",
        "|---:|---:|---|---|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for p in pairs:
        def fmt(k):
            v = p.get(k)
            return "N/A" if v is None else f"{float(v):.3f}" if isinstance(v, (float, int)) else str(v)
        lines.append(
            f"| {p['pair_id']} | {p['seed']} | {p['initial_conditions_match']} | {p['pair_valid']} | "
            f"{fmt('delta_on_minus_off_packages_delivered')} | {fmt('delta_on_minus_off_throughput_pph')} | "
            f"{fmt('delta_on_minus_off_robot_robot_contact_events')} | "
            f"{fmt('delta_on_minus_off_low_progress_robot_seconds')} | "
            f"{fmt('delta_on_minus_off_maximum_stagnation_duration_s')} | "
            f"{fmt('on_coordination_fallback_steps')} | {fmt('on_coordination_runtime_total_s')} |"
        )

    valid = [p for p in pairs if p.get("pair_valid")]
    lines.extend(["", "## Paired mean differences", "", "| Metric (ON - OFF) | Mean | SD across valid pairs |", "|---|---:|---:|"])
    for metric, label in [
        ("packages_delivered", "Packages delivered"),
        ("throughput_pph", "Throughput (PPH)"),
        ("robot_robot_contact_events", "Robot-robot contact events"),
        ("robot_robot_contact_pair_seconds", "Robot-pair contact seconds"),
        ("low_progress_robot_seconds", "Low-progress robot-seconds"),
        ("maximum_stagnation_duration_s", "Maximum stagnation duration (s)"),
        ("queue_wait_robot_seconds", "Queue-wait robot-seconds"),
    ]:
        vals = [float(p[f"delta_on_minus_off_{metric}"]) for p in valid if p.get(f"delta_on_minus_off_{metric}") is not None]
        avg, sd = mean_sd(vals)
        lines.append(f"| {label} | {'N/A' if avg is None else f'{avg:.4f}'} | {'N/A' if sd is None else f'{sd:.4f}'} |")

    lines.extend([
        "",
        "## Metric definitions and caveats",
        "",
        "- Robot-robot contact event: one continuous Box2D physical contact episode for a unique robot pair. Repeated frames in one continuous contact are not counted as separate events.",
        "- Robot-pair contact seconds: sum of the durations of all pairwise contact episodes. If three robots contact pairwise, each pair contributes separately.",
        "- Low-progress robot-seconds: for agents in CRUISE or EXITING states only, a 2-second window is counted when goal distance decreases by less than 0.10 m. LOADING, IDLE, HALT, QUEUING and PREQUEUE are excluded from this metric; QUEUING/PREQUEUE stationary time is reported separately as queue-wait robot-seconds.",
        "- Maximum stagnation: longest consecutive sequence of qualifying low-progress windows for one robot. It is a diagnostic proxy, not a formal proof of deadlock.",
        "- Coordination runtime measures the synchronous coordinator.apply() call only. It is N/A for OFF in interpretation, although the raw log prints zero calls/time.",
        "- Fallback event snapshots record time, nearby robot pairs, robot positions/states, preferred and returned velocities, and nearest obstacle distances.",
        "- The runner instruments an isolated project copy. The original source files and config.json are not modified.",
        "- Spawn and task seeds are injected into the isolated copy. LoadingPort uses a separate per-port RNG so random draws in agent code cannot desynchronize future item destinations between ON/OFF runs.",
        "- With only three pairs, report paired means and standard deviations descriptively. Do not claim statistical significance from n=3.",
        "",
        "## Run-level status",
        "",
        "| Run | Pair | Seed | Mode | Status | Sim time (s) | Delivered | PPH | Contacts | Low-progress robot-s | Fallback |",
        "|---|---:|---:|---|---|---:|---:|---:|---:|---:|---:|",
    ])
    for r in run_rows:
        lines.append(
            f"| {r['run_id']} | {r['pair_id']} | {r['seed']} | {r['mode']} | {r['status']} | "
            f"{r.get('sim_time_seconds')} | {r.get('packages_delivered')} | {r.get('throughput_pph')} | "
            f"{r.get('robot_robot_contact_events')} | {r.get('low_progress_robot_seconds')} | {r.get('coordination_fallback_steps')} |"
        )
    lines.extend(["", "## Files", "", "- `run_results.csv`: all run-level metrics", "- `paired_deltas.csv`: paired ON-minus-OFF comparisons", "- Each run folder contains a full log and telemetry CSV/JSON files.", ""])
    path.write_text("\n".join(lines), encoding="utf-8")


def parse_seeds(value: str) -> list[int]:
    try:
        seeds = [int(x.strip()) for x in value.split(",") if x.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid seed list: {exc}")
    if not seeds or len(set(seeds)) != len(seeds):
        raise argparse.ArgumentTypeError("Provide one or more unique comma-separated integer seeds.")
    return seeds


def main() -> int:
    parser = argparse.ArgumentParser(description="Run matched 30-robot Traffic Coordination ON/OFF experiments.")
    parser.add_argument("--dry-run", action="store_true", help="Validate and compile the isolated instrumentation; print planned runs without simulating.")
    parser.add_argument("--minutes", type=float, default=SIM_MINUTES_DEFAULT, help="Simulated minutes per run (default: 5).")
    parser.add_argument("--timeout-minutes", type=float, default=TIMEOUT_MINUTES_DEFAULT, help="Wall-clock timeout per run (default: 60).")
    parser.add_argument("--seeds", type=parse_seeds, default=PAIR_SEEDS_DEFAULT, help="Comma-separated matched spawn/task seeds (default: 42,43,44).")
    args = parser.parse_args()
    if args.minutes <= 0 or args.timeout_minutes <= 0:
        parser.error("--minutes and --timeout-minutes must be positive.")

    try:
        source_paths = validate_project(ROOT)
    except Exception as exc:
        print(f"[ABORT] Source validation failed: {exc}")
        return 2

    # Check that the only algorithm switch under treatment is present and that
    # dynamic global replanning stays enabled for both conditions.
    print("[SOURCE CHECK] Traffic Coordination flag: ENABLE_TRAFFIC_COORDINATION = True")
    print("[SOURCE CHECK] Dynamic Global Replanning: ENABLE_DYNAMIC_REPLANNING = True")
    print("[SOURCE CHECK] Original map: 36 fixed obstacles")

    pair_orders = [("ON", "OFF") if i % 2 == 0 else ("OFF", "ON") for i in range(len(args.seeds))]
    planned = []
    for pair_id, (seed, order) in enumerate(zip(args.seeds, pair_orders), start=1):
        for mode in order:
            planned.append((pair_id, seed, mode))

    if args.dry_run:
        try:
            with tempfile.TemporaryDirectory(prefix="dorabot_pair_check_") as tmp:
                workspace = Path(tmp) / "workspace"
                copy_and_patch_workspace(ROOT, workspace)
        except Exception as exc:
            print(f"[ABORT] Instrumentation preparation/compile check failed: {exc}")
            return 2
        print("[DRY RUN] Instrumented temporary copy compiled successfully. No simulation was launched.")
        print(f"[DRY RUN] Planned runs: {len(planned)} ({len(args.seeds)} matched pairs x 2 conditions)")
        for pair_id, seed, mode in planned:
            print(f"  Pair {pair_id} | seed={seed} | Coordination {mode} | 30 robots | {args.minutes:g} simulated min")
        return 0

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = ROOT / "experiment_logs" / f"paired_on_off_{timestamp}"
    output_dir.mkdir(parents=True, exist_ok=False)
    workspace = output_dir / "workspace"
    baseline_config = CONFIG.read_bytes()
    (output_dir / "config.original.json").write_bytes(baseline_config)

    manifest = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "project_root": str(ROOT),
        "simulation_minutes": args.minutes,
        "robot_count": 30,
        "map_size": [45, 20],
        "ports": [4, 4],
        "global_planner": "LayeredAStar",
        "local_planner": "RVOPlanner",
        "dynamic_global_replanning": True,
        "pair_seeds": args.seeds,
        "pair_orders": pair_orders,
        "obstacle_string": ORIGINAL_OBSTACLES,
        "source_sha256": {key: sha256_file(path) for key, path in source_paths.items()},
        "note": "Original source/config are not modified; instrumented workspace is isolated under this result folder.",
    }
    (output_dir / "experiment_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    run_rows: list[dict[str, Any]] = []
    active_proc = None
    interrupted = False
    try:
        print(f"[PREPARE] Creating isolated workspace: {workspace}", flush=True)
        copy_and_patch_workspace(ROOT, workspace)
        print("[PREPARE] Instrumentation compile check passed.", flush=True)
        print(f"[RUN PLAN] {len(planned)} runs, {len(args.seeds)} paired seeds, {args.minutes:g} simulated minutes each.", flush=True)
        for pair_id, seed, mode in planned:
            row = run_one(
                workspace=workspace,
                output_dir=output_dir,
                baseline_config=baseline_config,
                pair_id=pair_id,
                seed=seed,
                mode=mode,
                minutes=args.minutes,
                timeout_minutes=args.timeout_minutes,
            )
            run_rows.append(row)
            write_csv(output_dir / "run_results.csv", run_rows)
            pairs_so_far = paired_rows(run_rows, args.seeds)
            write_csv(output_dir / "paired_deltas.csv", pairs_so_far)
            write_report(output_dir / "report.md", run_rows, pairs_so_far, args.seeds, args.minutes)
    except KeyboardInterrupt:
        interrupted = True
        print("\n[INTERRUPTED] Current child process stopped; original source remains untouched.", flush=True)
        terminate_process(active_proc)
    except Exception as exc:
        print(f"[ERROR] Batch stopped: {type(exc).__name__}: {exc}", flush=True)
        (output_dir / "runner_error.txt").write_text(f"{type(exc).__name__}: {exc}\n", encoding="utf-8")
    finally:
        # Restore workspace config too; original project config was never touched.
        try:
            (workspace / "config.json").write_bytes(baseline_config)
        except Exception:
            pass
        if run_rows:
            pairs = paired_rows(run_rows, args.seeds)
            write_csv(output_dir / "run_results.csv", run_rows)
            write_csv(output_dir / "paired_deltas.csv", pairs)
            write_report(output_dir / "report.md", run_rows, pairs, args.seeds, args.minutes)

    print("\n" + "=" * 72)
    print("PAIRED ON/OFF EXPERIMENT BATCH FINISHED" if not interrupted else "PAIRED ON/OFF EXPERIMENT BATCH INTERRUPTED")
    print("=" * 72)
    print(f"Results: {output_dir}")
    print(f"Run CSV: {output_dir / 'run_results.csv'}")
    print(f"Paired CSV: {output_dir / 'paired_deltas.csv'}")
    print(f"Report: {output_dir / 'report.md'}")
    for row in run_rows:
        print(f"{row['run_id']}: {row['status']}")
    if interrupted:
        return 130
    return 0 if run_rows and all(row["status"] == "PASS" for row in run_rows) and all(p["pair_valid"] for p in paired_rows(run_rows, args.seeds)) else 1


if __name__ == "__main__":
    raise SystemExit(main())
