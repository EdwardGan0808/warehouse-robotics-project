#!/usr/bin/env python3
"""
Final warehouse traffic-coordination validation runner.

Place this file in the same `src` directory as simulator.py and config.json.
Runs a small 3-condition headless experiment matrix sequentially:
  1) 20 robots, original structured obstacle map, 5 simulated minutes
  2) 30 robots, original structured obstacle map, 5 simulated minutes
  3) 30 robots, seeded random obstacle map (target 28%), 5 simulated minutes

The script does NOT edit algorithm source files. The simulator itself rewrites
config.json when processing CLI arguments, so this runner backs it up and
restores it after the experiment batch.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Any

ROOT = Path(__file__).resolve().parent
SIMULATOR = ROOT / "simulator.py"
CONFIG = ROOT / "config.json"
COORDINATOR = ROOT / "traffic_coordination.py"

# Exact manually specified obstacle layout used in the user's 30-robot GUI demo.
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

SIM_MINUTES = 5.0
PORTS = (4, 4)
MAP_SIZE = (45, 20)
GLOBAL_PLANNER = "LayeredAStar"
LOCAL_PLANNER = "RVOPlanner"
RANDOM_MAP_TARGET = "0.28"
RANDOM_MAP_SEED = 42
DEFAULT_TIMEOUT_MINUTES = 60

# Regex labels are matched against the current simulator.py output.
METRIC_PATTERNS = {
    "sim_time_seconds": r"Time in seconds:\s*([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)",
    "packages_delivered": r"Number of Packages Delivered:\s*(\d+)",
    "throughput_pph": r"Throughput \(PPH\):\s*([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)",
    "dynamic_replanning_calls": r"Total dynamic replanning calls:\s*(\d+)",
    "high_density_replans": r"High density replans:\s*(\d+)",
    "waypoint_blocked_replans": r"Waypoint blocked replans:\s*(\d+)",
    "successful_planning_calls": r"Successful planning calls:\s*(\d+)",
    "failed_planning_calls": r"Failed planning calls:\s*(\d+)",
    "unaccounted_planning_calls": r"Unaccounted calls:\s*(\d+)",
    "total_dynamic_planning_ms": r"Total dynamic planning time \(ms\):\s*([0-9]+(?:\.[0-9]+)?)",
    "total_dynamic_planning_seconds": r"Total dynamic planning time \(seconds\):\s*([0-9]+(?:\.[0-9]+)?)",
    "average_planning_ms": r"Average planning time \(ms\):\s*([0-9]+(?:\.[0-9]+)?)",
    "maximum_planning_ms": r"Maximum planning time \(ms\):\s*([0-9]+(?:\.[0-9]+)?)",
    "coordination_fallback_steps": r"Traffic coordination fallback steps:\s*(\d+)",
    "coordination_max_residual": r"Traffic coordination maximum constraint residual:\s*([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)",
}
COORDINATION_ENABLED_PATTERN = r"Shared traffic coordination enabled:\s*(True|False)"


def parse_last(pattern: str, text: str) -> str | None:
    matches = re.findall(pattern, text, flags=re.IGNORECASE | re.MULTILINE)
    return matches[-1] if matches else None


def parse_metrics(text: str) -> dict[str, Any]:
    parsed: dict[str, Any] = {}
    for key, pattern in METRIC_PATTERNS.items():
        raw = parse_last(pattern, text)
        if raw is None:
            parsed[key] = None
        elif key in {
            "packages_delivered",
            "dynamic_replanning_calls",
            "high_density_replans",
            "waypoint_blocked_replans",
            "successful_planning_calls",
            "failed_planning_calls",
            "unaccounted_planning_calls",
            "coordination_fallback_steps",
        }:
            parsed[key] = int(raw)
        else:
            parsed[key] = float(raw)

    enabled = parse_last(COORDINATION_ENABLED_PATTERN, text)
    parsed["coordination_enabled"] = (
        enabled.lower() == "true" if enabled is not None else None
    )
    return parsed


def build_runs() -> list[dict[str, Any]]:
    return [
        {
            "run_id": "20_agents_original_map",
            "agents": 20,
            "map_name": "original_structured_map",
            "obstacle": ORIGINAL_OBSTACLES,
            "seed": None,
        },
        {
            "run_id": "30_agents_original_map",
            "agents": 30,
            "map_name": "original_structured_map",
            "obstacle": ORIGINAL_OBSTACLES,
            "seed": None,
        },
        {
            "run_id": "30_agents_random_28pct_seed42",
            "agents": 30,
            "map_name": "random_obstacle_target_28pct",
            "obstacle": RANDOM_MAP_TARGET,
            "seed": RANDOM_MAP_SEED,
        },
    ]


def build_command(run: dict[str, Any], minutes: float) -> list[str]:
    cmd = [
        sys.executable,
        "-u",
        str(SIMULATOR),
        "-t",
        str(minutes),
        "--agent",
        str(run["agents"]),
        "--port",
        str(PORTS[0]),
        str(PORTS[1]),
        "--size",
        str(MAP_SIZE[0]),
        str(MAP_SIZE[1]),
        "--gp",
        GLOBAL_PLANNER,
        "--lp",
        LOCAL_PLANNER,
        "--obstacle",
        run["obstacle"],
    ]
    if run["seed"] is not None:
        cmd.extend(["--seed", str(run["seed"])])
    return cmd


def write_csv(path: Path, results: list[dict[str, Any]]) -> None:
    fields = [
        "run_id", "status", "agents", "map_name", "simulated_minutes",
        "seed", "return_code", "wall_time_seconds", "sim_time_seconds",
        "packages_delivered", "throughput_pph", "coordination_enabled",
        "coordination_fallback_steps", "coordination_max_residual",
        "dynamic_replanning_calls", "high_density_replans",
        "waypoint_blocked_replans", "successful_planning_calls",
        "failed_planning_calls", "unaccounted_planning_calls",
        "total_dynamic_planning_ms", "total_dynamic_planning_seconds",
        "average_planning_ms", "maximum_planning_ms", "missing_metrics",
        "log_file", "command", "error",
    ]
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.DictWriter(f, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(results)


def write_report(path: Path, results: list[dict[str, Any]], minutes: float) -> None:
    lines = [
        "# Final Traffic Coordination Validation",
        "",
        f"- Project: `{ROOT}`",
        f"- Simulated duration per run: {minutes:g} minutes",
        f"- Ports: {PORTS[0]} loading / {PORTS[1]} unloading",
        f"- Map size: {MAP_SIZE[0]} x {MAP_SIZE[1]}",
        f"- Planners: {GLOBAL_PLANNER} + {LOCAL_PLANNER}",
        "- Traffic coordination: required to report `True` for a run to pass",
        "",
        "## Results",
        "",
        "| Run | Robots | Map | Sim time (s) | Delivered | PPH | Fallback steps | Max residual | Status |",
        "|---|---:|---|---:|---:|---:|---:|---:|---|",
    ]
    for r in results:
        def fmt(key: str) -> str:
            value = r.get(key)
            return "N/A" if value is None else str(value)

        lines.append(
            f"| {r['run_id']} | {r['agents']} | {r['map_name']} | "
            f"{fmt('sim_time_seconds')} | {fmt('packages_delivered')} | "
            f"{fmt('throughput_pph')} | {fmt('coordination_fallback_steps')} | "
            f"{fmt('coordination_max_residual')} | {r['status']} |"
        )

    lines.extend([
        "",
        "## Interpretation notes",
        "",
        "- The original structured map is the exact 36-obstacle layout used in the GUI demo.",
        "- The random-map condition uses the simulator's obstacle generator with target congestion 0.28 and seed 42. This is a different map topology, not a perfectly matched obstacle layout.",
        "- The simulator hard-codes the robot spawn seed to 200. The `--seed 42` option in the random-map condition seeds obstacle generation; it is not a general run-seed control.",
        "- Repeating the same condition with the same code and hard-coded seeds would not constitute independent statistical replications. This runner uses distinct conditions rather than pretending identical repeats are independent.",
        "- The current simulator summary prints throughput, dynamic replanning statistics, coordination fallback steps, and maximum constraint residual.",
        "- The current simulator output does NOT directly report robot-to-robot contact counts, deadlock duration, or low-progress robot-seconds. Do not infer those metrics from fallback steps or constraint residual.",
        "- A run is marked PASS only if the process exits successfully, the summary metrics are present, simulated time reaches at least 98% of the requested duration, and shared traffic coordination reports True.",
        "",
        "## Per-run details",
        "",
    ])
    for r in results:
        lines.extend([
            f"### {r['run_id']}",
            "",
            f"- Status: **{r['status']}**",
            f"- Command: `{r.get('command', '')}`",
            f"- Log: `{r.get('log_file', '')}`",
            f"- Missing metrics: `{r.get('missing_metrics', '')}`",
            f"- Error: `{r.get('error', '')}`",
            "",
        ])
    path.write_text("\n".join(lines), encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Run final 20/30-robot traffic-coordination validation."
    )
    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned commands without launching simulations.",
    )
    parser.add_argument(
        "--minutes",
        type=float,
        default=SIM_MINUTES,
        help=f"Simulated minutes per run (default: {SIM_MINUTES:g}).",
    )
    parser.add_argument(
        "--timeout-minutes",
        type=float,
        default=DEFAULT_TIMEOUT_MINUTES,
        help=f"Wall-clock timeout for each run (default: {DEFAULT_TIMEOUT_MINUTES}).",
    )
    args = parser.parse_args()

    if args.minutes <= 0 or args.timeout_minutes <= 0:
        parser.error("--minutes and --timeout-minutes must be positive.")

    required = [SIMULATOR, CONFIG, COORDINATOR]
    missing = [str(p) for p in required if not p.is_file()]
    if missing:
        print("[ERROR] Required project files are missing:")
        for p in missing:
            print("  ", p)
        print("Place this script in the same src directory as simulator.py.")
        return 2

    source = SIMULATOR.read_text(encoding="utf-8", errors="replace")
    if not re.search(r"ENABLE_TRAFFIC_COORDINATION\s*=\s*True", source):
        print("[ERROR] simulator.py does not visibly enable ENABLE_TRAFFIC_COORDINATION = True.")
        print("No experiments were started.")
        return 2
    if "self.traffic_coordinator.apply(self)" not in source:
        print("[ERROR] TrafficCoordinator.apply(self) call was not found in simulator.py.")
        print("No experiments were started.")
        return 2

    # Validate config before starting and preserve the user's exact original file.
    try:
        json.loads(CONFIG.read_text(encoding="utf-8"))
    except Exception as exc:
        print(f"[ERROR] config.json is not valid JSON: {exc}")
        return 2

    stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    output_dir = ROOT / "experiment_logs" / f"final_validation_{stamp}"
    output_dir.mkdir(parents=True, exist_ok=False)
    config_backup = output_dir / "config.json.original"
    shutil.copy2(CONFIG, config_backup)

    runs = build_runs()
    print("=" * 72)
    print("FINAL TRAFFIC COORDINATION VALIDATION")
    print("=" * 72)
    print(f"Project: {ROOT}")
    print(f"Output:  {output_dir}")
    print(f"Runs:    {len(runs)} x {args.minutes:g} simulated minutes")
    print("Coordination source check: ENABLED")
    print("The original config.json will be restored after the batch.")
    print()

    if args.dry_run:
        for i, run in enumerate(runs, 1):
            cmd = build_command(run, args.minutes)
            print(f"[DRY RUN {i}/{len(runs)}] {run['run_id']}")
            print(subprocess.list2cmdline(cmd))
        print()
        print("Dry run only. No simulator process was started.")
        return 0

    results: list[dict[str, Any]] = []
    interrupted = False
    timeout_seconds = int(args.timeout_minutes * 60)

    try:
        for index, run in enumerate(runs, 1):
            cmd = build_command(run, args.minutes)
            log_path = output_dir / f"{run['run_id']}.log"
            command_text = subprocess.list2cmdline(cmd)
            print(f"[{index}/{len(runs)}] START {run['run_id']}", flush=True)
            print(f"    Log: {log_path}", flush=True)
            start = time.perf_counter()
            return_code: int | None = None
            error = ""

            try:
                with log_path.open("w", encoding="utf-8", errors="replace") as log:
                    log.write("[COMMAND] " + command_text + "\n\n")
                    log.flush()
                    completed = subprocess.run(
                        cmd,
                        cwd=str(ROOT),
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        timeout=timeout_seconds,
                        check=False,
                    )
                    return_code = completed.returncode
            except subprocess.TimeoutExpired:
                error = f"Timed out after {args.timeout_minutes:g} wall-clock minutes."
            except OSError as exc:
                error = f"Could not launch simulator: {exc}"

            wall_seconds = round(time.perf_counter() - start, 2)
            log_text = (
                log_path.read_text(encoding="utf-8", errors="replace")
                if log_path.exists() else ""
            )
            metrics = parse_metrics(log_text)

            required_metrics = [
                "sim_time_seconds",
                "packages_delivered",
                "throughput_pph",
                "dynamic_replanning_calls",
                "successful_planning_calls",
                "failed_planning_calls",
                "total_dynamic_planning_ms",
                "average_planning_ms",
                "maximum_planning_ms",
                "coordination_enabled",
                "coordination_fallback_steps",
                "coordination_max_residual",
            ]
            missing_metrics = [
                key for key in required_metrics if metrics.get(key) is None
            ]

            if error:
                status = "TIMEOUT" if "Timed out" in error else "FAILED"
            elif return_code != 0:
                status = "FAILED"
                error = f"Simulator exited with return code {return_code}."
            elif missing_metrics:
                status = "FAILED"
                error = "Required output metrics missing."
            elif metrics["coordination_enabled"] is not True:
                status = "FAILED"
                error = "Simulator output says shared traffic coordination is not enabled."
            elif metrics["sim_time_seconds"] < args.minutes * 60 * 0.98:
                status = "FAILED"
                error = (
                    f"Simulated time {metrics['sim_time_seconds']}s is below "
                    f"98% of requested {args.minutes * 60:g}s."
                )
            else:
                status = "PASS"

            row = {
                "run_id": run["run_id"],
                "status": status,
                "agents": run["agents"],
                "map_name": run["map_name"],
                "simulated_minutes": args.minutes,
                "seed": run["seed"],
                "return_code": return_code,
                "wall_time_seconds": wall_seconds,
                "missing_metrics": ";".join(missing_metrics),
                "log_file": str(log_path),
                "command": command_text,
                "error": error,
                **metrics,
            }
            results.append(row)

            print(
                f"[{index}/{len(runs)}] {status} | "
                f"robots={run['agents']} | "
                f"delivered={metrics.get('packages_delivered')} | "
                f"PPH={metrics.get('throughput_pph')} | "
                f"fallback={metrics.get('coordination_fallback_steps')} | "
                f"wall={wall_seconds}s",
                flush=True,
            )
            if error:
                print("    " + error, flush=True)

    except KeyboardInterrupt:
        interrupted = True
        print("\n[INTERRUPTED] Batch interrupted by user.", flush=True)
    finally:
        try:
            shutil.copy2(config_backup, CONFIG)
            print(f"[RESTORE] Original config.json restored from {config_backup}", flush=True)
        except Exception as exc:
            print(f"[WARNING] Could not restore config.json automatically: {exc}", flush=True)

    csv_path = output_dir / "summary.csv"
    report_path = output_dir / "report.md"
    write_csv(csv_path, results)
    write_report(report_path, results, args.minutes)

    print()
    print("=" * 72)
    print("BATCH FINISHED" if not interrupted else "BATCH INTERRUPTED")
    print("=" * 72)
    print(f"CSV:    {csv_path}")
    print(f"Report: {report_path}")
    print(f"Logs:   {output_dir}")
    for row in results:
        print(
            f"{row['run_id']}: {row['status']} "
            f"(delivered={row.get('packages_delivered')}, "
            f"PPH={row.get('throughput_pph')})"
        )

    if interrupted:
        return 130
    return 0 if results and all(r["status"] == "PASS" for r in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
