#!/usr/bin/env python3
"""Robot-count scaling experiments for the Dorabot warehouse simulator.

Default exploratory matrix: 20, 30, 40, 50 robots; Traffic Coordination ON;
original 45x20 map with 36 fixed obstacles; 4 loading + 4 unloading ports;
LayeredAStar + RVOPlanner; Dynamic Global Replanning ON; 5 simulated minutes.

The runner never edits the original project. It builds an instrumented source
snapshot and launches each run in its own isolated workspace. The only injected
changes are passive telemetry, experiment RNG control, and a seeded stable
spawn ordering; the planner/coordinator/agent motion algorithms are untouched.

Use --parallel 1 for final runtime measurements. --parallel 2 is optional for
exploratory runs, but CPU contention can distort measured coordinator runtime.
"""
from __future__ import annotations
import argparse
import concurrent.futures
import csv
import hashlib
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
AGENT_COUNTS_DEFAULT = [20, 30, 40, 50]
SEEDS_DEFAULT = [42]  # one exploratory seed; use 42,43,44 for replication
SIM_MINUTES_DEFAULT = 5.0
TIMEOUT_MINUTES_DEFAULT = 180.0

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

_ACTIVE_PROCESSES: set[subprocess.Popen] = set()
_PROCESS_LOCK = threading.Lock()
_STOP_REQUESTED = threading.Event()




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
            # Ports also expose an id in this codebase; count only Agent bodies.
            if getattr(user_data, "type", None) != "agent":
                return None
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



def mean_sd(values: list[float]) -> tuple[float | None, float | None]:
    if not values:
        return None, None
    return statistics.mean(values), (statistics.stdev(values) if len(values) >= 2 else 0.0)



def write_csv(path: Path, rows: list[dict[str, Any]]) -> None:
    if not rows:
        path.write_text("", encoding="utf-8")
        return
    fields = list(dict.fromkeys(key for row in rows for key in row.keys()))
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)



REQUIRED_METRICS = set(METRIC_PATTERNS) | {"coordination_enabled"}


def hash_json(value: Any) -> str:
    raw = json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    return hashlib.sha256(raw).hexdigest()


def copy_and_patch_workspace(source_root: Path, target: Path) -> None:
    shutil.copytree(source_root, target, ignore=ignore_project_copy)
    patch_workspace(target)

    # For scaling, make initial locations nested across N: the first 20 spawn
    # locations are identical to the first 20 of 30/40/50 for the same seed.
    sim_path = target / "simulator.py"
    sim = sim_path.read_text(encoding="utf-8")
    sim = replace_once(
        sim,
        "random_agent_spawn_location = random.sample(available_index_list,\n        agents_number)",
        "_spawn_rng = random.Random(spawn_agents_random_seed)\n"
        "    _spawn_order = list(available_index_list)\n"
        "    _spawn_rng.shuffle(_spawn_order)\n"
        "    random_agent_spawn_location = _spawn_order[:agents_number]",
        "stable nested spawn ordering",
    )
    sim_path.write_text(sim, encoding="utf-8")

    for rel in ["simulator.py", "traffic_coordination.py", "setup_environment/loading_port.py", "experiment_telemetry.py"]:
        path = target / rel
        proc = subprocess.run([sys.executable, "-m", "py_compile", str(path)], cwd=target, capture_output=True, text=True)
        if proc.returncode:
            raise RuntimeError(f"py_compile failed for {rel}:\n{proc.stdout}\n{proc.stderr}")


def build_command(workspace: Path, agents: int, minutes: float) -> list[str]:
    return [
        sys.executable, "-u", str(workspace / "simulator.py"),
        "-t", str(minutes), "--agent", str(agents),
        "--port", "4", "4", "--size", "45", "20",
        "--gp", "LayeredAStar", "--lp", "RVOPlanner",
        "--obstacle", ORIGINAL_OBSTACLES,
    ]


def terminate_all_processes() -> None:
    _STOP_REQUESTED.set()
    with _PROCESS_LOCK:
        procs = list(_ACTIVE_PROCESSES)
    for proc in procs:
        terminate_process(proc)


def load_json(path: Path) -> Any:
    with path.open("r", encoding="utf-8") as f:
        return json.load(f)


def run_one(template: Path, output_root: Path, agents: int, seed: int, minutes: float,
            timeout_minutes: float, parallelism: int, keep_workspace: bool) -> dict[str, Any]:
    run_id = f"agents{agents}_seed{seed}"
    run_dir = output_root / "runs" / run_id
    run_dir.mkdir(parents=True, exist_ok=False)
    telemetry_dir = run_dir / "telemetry"
    telemetry_dir.mkdir()
    workspace = run_dir / "workspace"
    log_path = run_dir / f"{run_id}.log"
    (run_dir / "config.original.json").write_bytes((template / "config.json").read_bytes())
    command = build_command(workspace, agents, minutes)

    env = os.environ.copy()
    env["PYTHONUNBUFFERED"] = "1"
    env["DORABOT_ENABLE_TRAFFIC_COORDINATION"] = "1"
    env["DORABOT_SPAWN_SEED"] = str(seed)
    env["DORABOT_TASK_SEED"] = str(seed)
    env["DORABOT_TELEMETRY_DIR"] = str(telemetry_dir)

    print(f"[PREPARE] {run_id}: creating isolated workspace", flush=True)
    shutil.copytree(template, workspace, ignore=ignore_project_copy)
    start = time.perf_counter()
    proc = None
    return_code = None
    error = ""
    try:
        with log_path.open("w", encoding="utf-8", errors="replace") as log:
            log.write("[COMMAND] " + subprocess.list2cmdline(command) + "\n")
            log.write(f"[ENV] DORABOT_ENABLE_TRAFFIC_COORDINATION=1\n")
            log.write(f"[ENV] DORABOT_SPAWN_SEED={seed}\n[ENV] DORABOT_TASK_SEED={seed}\n")
            log.write(f"[ENV] MAX_PARALLEL_RUNS={parallelism}\n\n")
            log.flush()
            if _STOP_REQUESTED.is_set():
                error = "Interrupted before simulator launch."
                return_code = None
            else:
                popen_kwargs = {}
                if os.name == "nt":
                    popen_kwargs["creationflags"] = getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)
                proc = subprocess.Popen(command, cwd=str(workspace), env=env, stdout=log, stderr=subprocess.STDOUT, **popen_kwargs)
                with _PROCESS_LOCK:
                    _ACTIVE_PROCESSES.add(proc)
                if _STOP_REQUESTED.is_set():
                    terminate_process(proc)
                deadline = start + timeout_minutes * 60.0
                last_notice = start
                while proc.poll() is None:
                    now = time.perf_counter()
                    if now >= deadline:
                        terminate_process(proc)
                        error = f"Timed out after {timeout_minutes:g} wall-clock minutes."
                        break
                    if now - last_notice >= 60:
                        print(f"[RUNNING] {run_id}: {(now-start)/60.0:.1f} wall minutes", flush=True)
                        last_notice = now
                    time.sleep(1)
                return_code = proc.poll()
    except KeyboardInterrupt:
        terminate_process(proc)
        raise
    except Exception as exc:
        terminate_process(proc)
        error = f"Runner exception: {type(exc).__name__}: {exc}"
    finally:
        if proc is not None:
            with _PROCESS_LOCK:
                _ACTIVE_PROCESSES.discard(proc)

    wall_seconds = round(time.perf_counter() - start, 3)
    output = log_path.read_text(encoding="utf-8", errors="replace") if log_path.exists() else ""
    metrics = parse_metrics(output)
    telemetry_path = telemetry_dir / "telemetry_summary.json"
    initial_path = telemetry_dir / "initial_conditions.json"
    telemetry = load_json(telemetry_path) if telemetry_path.is_file() else None
    if telemetry:
        for key in [
            "robot_robot_contact_events", "robot_robot_contact_pair_seconds",
            "maximum_robot_robot_contact_duration_s", "low_progress_robot_seconds",
            "low_progress_episodes", "maximum_stagnation_duration_s", "queue_wait_robot_seconds",
            "coordination_calls", "coordination_runtime_total_s", "coordination_runtime_average_ms",
            "coordination_runtime_p95_ms", "coordination_runtime_maximum_ms", "fallback_event_records",
        ]:
            if key in telemetry:
                metrics[key] = telemetry[key]

    missing = [key for key in REQUIRED_METRICS if metrics.get(key) is None]
    if not initial_path.is_file():
        missing.append("initial_conditions.json")
    if telemetry is None:
        missing.append("telemetry_summary.json")

    if error:
        status = "TIMEOUT" if error.startswith("Timed out") else "FAILED"
    elif return_code != 0:
        status = "FAILED"
        error = f"Simulator exited with return code {return_code}."
    elif missing:
        status = "INCOMPLETE"
        error = "Missing metrics/files: " + ", ".join(sorted(set(missing)))
    elif metrics.get("coordination_enabled") is not True:
        status = "FAILED"
        error = "Traffic Coordination ON was not confirmed in simulator output."
    elif metrics.get("sim_time_seconds", 0) < minutes * 60.0 * 0.98:
        status = "FAILED"
        error = f"Simulation ended early at {metrics.get('sim_time_seconds')} seconds."
    elif metrics.get("coordination_calls", 0) <= 0:
        status = "FAILED"
        error = "No coordinator.apply() calls were recorded."
    else:
        status = "PASS"

    initial = load_json(initial_path) if initial_path.is_file() else {}
    row = {
        "run_id": run_id,
        "agents": agents,
        "seed": seed,
        "coordination": "ON",
        "status": status,
        "requested_simulation_minutes": minutes,
        "return_code": return_code,
        "wall_time_seconds": wall_seconds,
        "per_robot_throughput_pph": (metrics["throughput_pph"] / agents) if metrics.get("throughput_pph") is not None else None,
        "spawn_positions_sha256": hash_json(initial.get("agents", [])) if initial else "",
        "task_queue_sha256": hash_json(initial.get("loading_ports", [])) if initial else "",
        "map_sha256": hash_json(initial.get("obstacles", [])) if initial else "",
        "initial_conditions_file": str(initial_path),
        "log_file": str(log_path),
        "telemetry_dir": str(telemetry_dir),
        "parallelism": parallelism,
        "workspace_retained": keep_workspace,
        "error": error,
        **metrics,
    }
    (run_dir / "run_result.json").write_text(json.dumps(row, indent=2, ensure_ascii=False), encoding="utf-8")
    try:
        (workspace / "config.json").write_bytes((run_dir / "config.original.json").read_bytes())
    except Exception:
        pass
    if not keep_workspace:
        shutil.rmtree(workspace, ignore_errors=True)
    print(
        f"[DONE] {run_id}: {status} | delivered={metrics.get('packages_delivered')} | "
        f"PPH={metrics.get('throughput_pph')} | PPH/robot={row['per_robot_throughput_pph']} | "
        f"contacts={metrics.get('robot_robot_contact_events')} | low-progress={metrics.get('low_progress_robot_seconds')} | "
        f"fallback={metrics.get('coordination_fallback_steps')} | coord-time={metrics.get('coordination_runtime_total_s')} s",
        flush=True,
    )
    if error:
        print(f"        {error}", flush=True)
    return row


def parse_int_list(value: str, label: str, minimum: int) -> list[int]:
    try:
        values = [int(x.strip()) for x in value.split(",") if x.strip()]
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"Invalid {label}: {exc}")
    if not values or len(set(values)) != len(values) or any(v < minimum for v in values):
        raise argparse.ArgumentTypeError(f"{label} must be unique comma-separated integers >= {minimum}.")
    return values


def scale_summary(rows: list[dict[str, Any]], counts: list[int]) -> list[dict[str, Any]]:
    metrics = [
        "packages_delivered", "throughput_pph", "per_robot_throughput_pph",
        "robot_robot_contact_events", "robot_robot_contact_pair_seconds",
        "maximum_robot_robot_contact_duration_s", "low_progress_robot_seconds",
        "low_progress_episodes", "maximum_stagnation_duration_s", "queue_wait_robot_seconds",
        "coordination_fallback_steps", "coordination_runtime_total_s",
        "coordination_runtime_average_ms", "coordination_runtime_p95_ms",
        "coordination_runtime_maximum_ms", "dynamic_replanning_calls",
        "total_dynamic_planning_seconds",
    ]
    result = []
    for n in counts:
        group = [r for r in rows if r["agents"] == n and r["status"] == "PASS"]
        row: dict[str, Any] = {"agents": n, "runs_total": sum(r["agents"] == n for r in rows), "runs_pass": len(group)}
        for metric in metrics:
            values = [float(r[metric]) for r in group if r.get(metric) is not None]
            avg, sd = mean_sd(values)
            row[f"{metric}_mean"] = avg
            row[f"{metric}_sd"] = sd
        result.append(row)
    for i, row in enumerate(result):
        prev = result[i - 1] if i else None
        now = row.get("throughput_pph_mean")
        before = prev.get("throughput_pph_mean") if prev else None
        if prev and now is not None and before not in (None, 0):
            row["throughput_gain_vs_previous_percent"] = (now - before) / before * 100.0
            row["marginal_pph_per_added_robot"] = (now - before) / (row["agents"] - prev["agents"])
        else:
            row["throughput_gain_vs_previous_percent"] = None
            row["marginal_pph_per_added_robot"] = None
    return result


def consistency_checks(rows: list[dict[str, Any]], seeds: list[int], counts: list[int]) -> list[dict[str, Any]]:
    checks = []
    for seed in seeds:
        snapshots = {}
        for row in rows:
            if row["seed"] == seed and row["status"] == "PASS":
                p = Path(row["initial_conditions_file"])
                if p.is_file():
                    snapshots[row["agents"]] = load_json(p)
        complete = len(snapshots) == len(counts)
        maps = {hash_json(x.get("obstacles", [])) for x in snapshots.values()}
        tasks = {hash_json(x.get("loading_ports", [])) for x in snapshots.values()}
        fixed_configs = []
        for snap in snapshots.values():
            config = json.loads(json.dumps(snap.get("config", {})))
            config.get("agents", {}).pop("number", None)
            fixed_configs.append(hash_json(config))
        prefix_ok = complete
        ordered = sorted(snapshots)
        for small, large in zip(ordered, ordered[1:]):
            a = snapshots[small].get("agents", [])
            b = snapshots[large].get("agents", [])
            prefix_ok = prefix_ok and len(a) == small and len(b) == large and a == b[:small]
        checks.append({
            "seed": seed,
            "successful_counts": ",".join(map(str, ordered)),
            "all_counts_completed": complete,
            "same_map": complete and len(maps) == 1,
            "same_initial_task_queues": complete and len(tasks) == 1,
            "same_fixed_config_except_robot_count": complete and len(set(fixed_configs)) == 1,
            "spawn_positions_nested_prefix": bool(prefix_ok),
        })
    return checks


def write_report(path: Path, rows: list[dict[str, Any]], summary: list[dict[str, Any]], checks: list[dict[str, Any]],
                 counts: list[int], seeds: list[int], minutes: float, parallel: int) -> None:
    def f(value, digits=2):
        return "N/A" if value is None else f"{float(value):.{digits}f}"
    lines = [
        "# Warehouse Robot-Count Scaling Experiment", "", "## Configuration", "",
        f"- Robot counts: {', '.join(map(str, counts))}",
        f"- Seeds: {', '.join(map(str, seeds))}",
        f"- Duration: {minutes:g} simulated minutes per run",
        "- Map: original 36-obstacle map, 45 x 20 m; 4 loading + 4 unloading ports",
        "- Global/local planners: LayeredAStar / RVOPlanner",
        "- Dynamic global replanning: ON; Traffic Coordination: ON",
        f"- Maximum concurrent runs: {parallel}",
        "- The simulator --seed option controls obstacle generation only; this runner does not pass it.",
        "- Spawn positions are created from one seeded shuffle and are nested prefixes across robot counts; loading-port task RNG is independently seeded per port.",
        "",
        "## Scaling summary (mean; sample SD when n >= 2)", "",
        "| Robots | Pass/Total | Delivered | PPH | PPH/robot | Contacts | Low-progress robot-s | Max stagnation s | Fallback | Coord runtime s | Dynamic replans |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in summary:
        lines.append(
            f"| {r['agents']} | {r['runs_pass']}/{r['runs_total']} | {f(r.get('packages_delivered_mean'))} | "
            f"{f(r.get('throughput_pph_mean'))} | {f(r.get('per_robot_throughput_pph_mean'))} | "
            f"{f(r.get('robot_robot_contact_events_mean'))} | {f(r.get('low_progress_robot_seconds_mean'))} | "
            f"{f(r.get('maximum_stagnation_duration_s_mean'))} | {f(r.get('coordination_fallback_steps_mean'))} | "
            f"{f(r.get('coordination_runtime_total_s_mean'))} | {f(r.get('dynamic_replanning_calls_mean'), 0)} |"
        )
    lines += ["", "## Marginal throughput", "", "| Robots | Throughput gain vs previous | Marginal PPH per additional robot |", "|---:|---:|---:|"]
    for r in summary:
        lines.append(f"| {r['agents']} | {f(r.get('throughput_gain_vs_previous_percent'))}% | {f(r.get('marginal_pph_per_added_robot'))} |")
    lines += ["", "## Same-seed consistency", "", "| Seed | Completed counts | Same map | Same task queues | Fixed config same | Spawn prefix same |", "|---:|---|---|---|---|---|"]
    for c in checks:
        lines.append(f"| {c['seed']} | {c['successful_counts']} | {c['same_map']} | {c['same_initial_task_queues']} | {c['same_fixed_config_except_robot_count']} | {c['spawn_positions_nested_prefix']} |")
    lines += [
        "", "## Interpretation cautions", "",
        "- This first pass is exploratory. One seed per robot count is not enough for a research-level capacity claim.",
        "- A capacity boundary should be inferred from diminishing marginal total throughput together with rising contacts, low-progress time, stagnation or fallback—not from PPH alone.",
        "- Contact events are continuous Box2D contact episodes for each robot pair, not per-frame counts.",
        "- Low-progress is a diagnostic proxy: CRUISE/EXITING only, 2-second windows, less than 0.10 m goal-distance reduction. It is not formal deadlock proof.",
        "- Coordination runtime measures coordinator.apply() only. Parallel runs contend for CPU and make timing values unsuitable for final runtime claims; use --parallel 1 for final runs.",
        "- The original project source and config are not modified. All source patches are confined to isolated copies.",
        "", "## Individual runs", "",
        "| Run | Robots | Seed | Status | Sim time s | Delivered | PPH | PPH/robot | Contacts | Low-progress robot-s | Fallback | Coord runtime s | Wall min |",
        "|---|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for r in rows:
        lines.append(
            f"| {r['run_id']} | {r['agents']} | {r['seed']} | {r['status']} | {f(r.get('sim_time_seconds'))} | "
            f"{f(r.get('packages_delivered'), 0)} | {f(r.get('throughput_pph'))} | {f(r.get('per_robot_throughput_pph'))} | "
            f"{f(r.get('robot_robot_contact_events'), 0)} | {f(r.get('low_progress_robot_seconds'))} | "
            f"{f(r.get('coordination_fallback_steps'), 0)} | {f(r.get('coordination_runtime_total_s'))} | "
            f"{f((r.get('wall_time_seconds') or 0)/60.0)} |"
        )
    lines += ["", "## Files", "", "- `run_results.csv`: run-level raw metrics", "- `scaling_summary.csv`: grouped means and SDs", "- `seed_consistency.csv`: initial map/task/spawn consistency", "- `runs/<run_id>/`: full log and telemetry", ""]
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    _STOP_REQUESTED.clear()
    parser = argparse.ArgumentParser(description="Explore throughput and congestion as warehouse robot count increases (Coordination ON).")
    parser.add_argument("--project-root", type=Path, default=ROOT, help="Project src directory (default: this script's directory).")
    parser.add_argument("--dry-run", action="store_true", help="Validate and compile instrumentation only; launch no simulations.")
    parser.add_argument("--agents", type=lambda x: parse_int_list(x, "agent counts", 1), default=AGENT_COUNTS_DEFAULT,
                        help="Comma-separated robot counts (default: 20,30,40,50).")
    parser.add_argument("--seeds", type=lambda x: parse_int_list(x, "seeds", 0), default=SEEDS_DEFAULT,
                        help="Comma-separated seeds (default: 42; for replication use 42,43,44).")
    parser.add_argument("--minutes", type=float, default=SIM_MINUTES_DEFAULT, help="Simulated minutes per run (default: 5).")
    parser.add_argument("--timeout-minutes", type=float, default=TIMEOUT_MINUTES_DEFAULT, help="Wall-clock timeout per run (default: 180).")
    parser.add_argument("--parallel", type=int, choices=(1, 2), default=1,
                        help="Concurrent simulations: 1 recommended; 2 exploratory only (CPU timing interference).")
    parser.add_argument("--keep-workspaces", action="store_true", help="Keep each run's working source copy for debugging.")
    args = parser.parse_args()
    if args.minutes <= 0 or args.timeout_minutes <= 0:
        parser.error("--minutes and --timeout-minutes must be positive.")
    if len(args.agents) < 2:
        parser.error("Specify at least two robot counts.")
    root = args.project_root.resolve()
    try:
        source_paths = validate_project(root)
    except Exception as exc:
        print(f"[ABORT] Source validation failed: {exc}")
        return 2

    print("[SOURCE CHECK] Traffic Coordination = ON")
    print("[SOURCE CHECK] Dynamic Global Replanning = ON")
    print("[SOURCE CHECK] Fixed original map = 45x20, 36 obstacles")
    print("[SOURCE CHECK] Ports = 4 loading + 4 unloading")
    print("[SOURCE CHECK] --seed controls obstacle generation only; it is not used for this fixed map.")
    planned = [(n, seed) for seed in args.seeds for n in args.agents]

    if args.dry_run:
        try:
            with tempfile.TemporaryDirectory(prefix="dorabot_scaling_dryrun_") as tmp:
                copy_and_patch_workspace(root, Path(tmp) / "workspace")
        except Exception as exc:
            print(f"[ABORT] Instrumentation compile check failed: {type(exc).__name__}: {exc}")
            return 2
        print("[DRY RUN] Isolated instrumentation copy compiled successfully. No simulations launched.")
        print(f"[DRY RUN] Planned runs: {len(planned)}")
        for n, seed in planned:
            print(f"  {n} robots | seed={seed} | Coordination ON | {args.minutes:g} simulated minutes")
        return 0

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output = root / "experiment_logs" / f"scaling_on_{stamp}"
    output.mkdir(parents=True, exist_ok=False)
    (output / "config.original.json").write_bytes((root / "config.json").read_bytes())
    manifest = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "project_root": str(root), "robot_counts": args.agents, "seeds": args.seeds,
        "simulation_minutes": args.minutes, "timeout_minutes_per_run": args.timeout_minutes,
        "parallelism": args.parallel, "traffic_coordination": True,
        "dynamic_global_replanning": True, "map_size": [45, 20], "ports": [4, 4],
        "global_planner": "LayeredAStar", "local_planner": "RVOPlanner",
        "obstacle_string": ORIGINAL_OBSTACLES,
        "source_sha256": {k: sha256_file(v) for k, v in source_paths.items()},
        "note": "Original project untouched. Spawn/task RNG control and telemetry are injected only in isolated experiment workspaces.",
    }
    (output / "experiment_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")

    rows: list[dict[str, Any]] = []
    interrupted = False
    try:
        template = output / "instrumented_source_snapshot"
        print(f"[PREPARE] Creating instrumented source snapshot: {template}", flush=True)
        copy_and_patch_workspace(root, template)
        print("[PREPARE] Instrumentation and Python compile checks passed.", flush=True)
        print(f"[RUN PLAN] {len(planned)} runs; parallel={args.parallel}; {args.minutes:g} simulated minutes each.", flush=True)
        if args.parallel == 2:
            print("[WARNING] Two runs will compete for CPU. Do not use these coordinator-runtime timings as final benchmark values.", flush=True)

        def save_progress() -> None:
            ordered = sorted(rows, key=lambda r: (args.seeds.index(r["seed"]), args.agents.index(r["agents"])))
            summary = scale_summary(ordered, args.agents)
            checks = consistency_checks(ordered, args.seeds, args.agents)
            write_csv(output / "run_results.csv", ordered)
            write_csv(output / "scaling_summary.csv", summary)
            write_csv(output / "seed_consistency.csv", checks)
            write_report(output / "report.md", ordered, summary, checks, args.agents, args.seeds, args.minutes, args.parallel)

        if args.parallel == 1:
            for n, seed in planned:
                rows.append(run_one(template, output, n, seed, args.minutes, args.timeout_minutes, args.parallel, args.keep_workspaces))
                save_progress()
        else:
            pool = concurrent.futures.ThreadPoolExecutor(max_workers=args.parallel)
            futures = [pool.submit(run_one, template, output, n, seed, args.minutes, args.timeout_minutes, args.parallel, args.keep_workspaces) for n, seed in planned]
            try:
                for future in concurrent.futures.as_completed(futures):
                    rows.append(future.result())
                    save_progress()
            except KeyboardInterrupt:
                terminate_all_processes()
                for future in futures:
                    future.cancel()
                pool.shutdown(wait=True, cancel_futures=True)
                raise
            except Exception:
                terminate_all_processes()
                for future in futures:
                    future.cancel()
                pool.shutdown(wait=True, cancel_futures=True)
                raise
            else:
                pool.shutdown(wait=True)
    except KeyboardInterrupt:
        interrupted = True
        print("\n[INTERRUPTED] Terminating active simulator processes...", flush=True)
        terminate_all_processes()
    except Exception as exc:
        print(f"[ERROR] Batch stopped: {type(exc).__name__}: {exc}", flush=True)
        (output / "runner_error.txt").write_text(f"{type(exc).__name__}: {exc}\n", encoding="utf-8")
        terminate_all_processes()
    finally:
        ordered = sorted(rows, key=lambda r: (args.seeds.index(r["seed"]), args.agents.index(r["agents"])))
        summary = scale_summary(ordered, args.agents)
        checks = consistency_checks(ordered, args.seeds, args.agents)
        write_csv(output / "run_results.csv", ordered)
        write_csv(output / "scaling_summary.csv", summary)
        write_csv(output / "seed_consistency.csv", checks)
        write_report(output / "report.md", ordered, summary, checks, args.agents, args.seeds, args.minutes, args.parallel)

    print("\n" + "=" * 72)
    print("SCALING EXPERIMENT FINISHED" if not interrupted else "SCALING EXPERIMENT INTERRUPTED")
    print("=" * 72)
    print(f"Results: {output}")
    print(f"Run results: {output / 'run_results.csv'}")
    print(f"Scaling summary: {output / 'scaling_summary.csv'}")
    print(f"Seed checks: {output / 'seed_consistency.csv'}")
    print(f"Report: {output / 'report.md'}")
    for row in rows:
        print(f"{row['run_id']}: {row['status']}")
    if interrupted:
        return 130
    return 0 if len(rows) == len(planned) and all(r["status"] == "PASS" for r in rows) else 1


if __name__ == "__main__":
    raise SystemExit(main())
