
import csv
import re
import sys
import os
import subprocess
from pathlib import Path
from datetime import datetime


# ============================================================
# 1. Configuration
# ============================================================

ROOT = Path(__file__).resolve().parent

AGENT_FILE = ROOT / "agents" / "naive_agent.py"
SIMULATOR_FILE = ROOT / "simulator.py"

RESULT_DIR = ROOT / "experiment_logs"

SIMULATION_MINUTES = "5"

# Same obstacle map used in previous experiments
OBSTACLES = (
    "(6,4,2),(10,4,2),(14,4,2),(18,4,2),"
    "(22,4,2),(26,4,2),(30,4,2),(34,4,2),(38,4,2),"
    "(6,7,2),(10,7,2),(14,7,2),(18,7,2),"
    "(22,7,2),(26,7,2),(30,7,2),(34,7,2),(38,7,2),"
    "(6,12,2),(10,12,2),(14,12,2),(18,12,2),"
    "(22,12,2),(26,12,2),(30,12,2),(34,12,2),(38,12,2),"
    "(6,15,2),(10,15,2),(14,15,2),(18,15,2),"
    "(22,15,2),(26,15,2),(30,15,2),(34,15,2),(38,15,2)"
)

# Experiment order
# 20 Agents ON completed previously and is intentionally not rerun.
EXPERIMENTS = [
    (20, False),
    (30, True),
    (30, False),
]

# ============================================================
# 2. Dynamic replanning switch
# ============================================================

FLAG_PATTERN = re.compile(
    r"(?m)^([ \t]*ENABLE_DYNAMIC_REPLANNING[ \t]*=[ \t]*)(True|False)([ \t]*(?:#.*)?)$"
)

if not AGENT_FILE.exists():
    raise FileNotFoundError(AGENT_FILE)

if not SIMULATOR_FILE.exists():
    raise FileNotFoundError(SIMULATOR_FILE)

original_source = AGENT_FILE.read_text(encoding="utf-8")

matches = list(FLAG_PATTERN.finditer(original_source))

if len(matches) != 1:
    raise RuntimeError(
        "Expected exactly one ENABLE_DYNAMIC_REPLANNING setting. "
        f"Found {len(matches)}. No experiments started."
    )

original_flag = matches[0].group(2)


def set_replanning(enabled):

    source = AGENT_FILE.read_text(encoding="utf-8")

    new_value = "True" if enabled else "False"

    updated, count = FLAG_PATTERN.subn(
        lambda m: m.group(1) + new_value + m.group(3),
        source,
        count=1
    )

    if count != 1:
        raise RuntimeError("Failed to update replanning switch.")

    AGENT_FILE.write_text(updated, encoding="utf-8")

    check = FLAG_PATTERN.search(
        AGENT_FILE.read_text(encoding="utf-8")
    )

    if check is None or check.group(2) != new_value:
        raise RuntimeError("Replanning switch verification failed.")

    print(f"[CONFIG] ENABLE_DYNAMIC_REPLANNING = {new_value}")


# ============================================================
# 3. Output extraction
# ============================================================

INTEGER_PATTERN = r"[+-]?\d+"
NUMBER_PATTERN = (
    r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"
)


def extract(pattern, output):

    matches = re.findall(pattern, output, re.IGNORECASE)

    if matches:
        return matches[-1]

    return ""


def save_summary(rows):

    summary_file = RESULT_DIR / "experiment_summary.csv"

    columns = [
        "agents",
        "mode",
        "status",
        "packages_delivered",
        "throughput_pph",
        "dynamic_replanning_calls",
        "planning_time_seconds",
        "return_code",
        "log_file"
    ]

    with open(
        summary_file,
        "w",
        newline="",
        encoding="utf-8-sig"
    ) as f:

        writer = csv.DictWriter(f, fieldnames=columns)

        writer.writeheader()
        writer.writerows(rows)


# ============================================================
# 4. Run one experiment
# ============================================================

ACTIVE_PROCESS = None


def run_experiment(agent_count, enabled):

    global ACTIVE_PROCESS

    mode = "ON" if enabled else "OFF"

    print("\n" + "=" * 65)
    print(f"START EXPERIMENT: {agent_count} AGENTS | {mode}")
    print("=" * 65)

    set_replanning(enabled)

    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    log_name = f"{timestamp}_{agent_count}agents_{mode}.log"

    log_path = RESULT_DIR / log_name

    command = [
        sys.executable,
        "-u",
        "simulator.py",
        "-t", SIMULATION_MINUTES,
        "--agent", str(agent_count),
        "--port", "4", "4",
        "--size", "45", "20",
        "--gp", "LayeredAStar",
        "--lp", "RVOPlanner",
        "--obstacle", OBSTACLES
    ]

    print("[COMMAND]")
    print(" ".join(command))
    print("[LOG]", log_path)

    env = os.environ.copy()

    env["PYTHONUNBUFFERED"] = "1"

    output_lines = []

    with open(
        log_path,
        "w",
        encoding="utf-8"
    ) as log:

        ACTIVE_PROCESS = subprocess.Popen(
            command,
            cwd=ROOT,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
            bufsize=1,
            env=env
        )

        for line in ACTIVE_PROCESS.stdout:

            print(line, end="", flush=True)

            log.write(line)
            log.flush()

            output_lines.append(line)

        return_code = ACTIVE_PROCESS.wait()

        ACTIVE_PROCESS = None

    output = "".join(output_lines)

    delivered = extract(
        rf"(?:Number of )?Packages Delivered:\s*({INTEGER_PATTERN})",
        output
    )

    pph = extract(
        rf"Throughput \(PPH\):\s*({NUMBER_PATTERN})",
        output
    )

    replans = extract(
        rf"Total dynamic replanning calls:\s*({INTEGER_PATTERN})",
        output
    )

    planning_time = extract(
        rf"Total dynamic planning time \(seconds\):\s*({NUMBER_PATTERN})",
        output
    )

    experiment_completed = bool(
        re.search(r"(?m)^Experiment Summary\s*$", output)
    )

    parsed_metrics = {
        "Number of Packages Delivered": delivered,
        "Throughput (PPH)": pph,
        "Total dynamic replanning calls": replans,
        "Total dynamic planning time": planning_time
    }
    missing_metrics = [
        name for name, value in parsed_metrics.items()
        if value == ""
    ]

    if return_code == 0 and not experiment_completed:
        print(
            "[WARNING] Simulation exited normally, but the Experiment "
            "Summary marker was not found."
        )

    if return_code == 0 and missing_metrics:
        print(
            "[WARNING] Simulation completed, but these metrics could "
            "not be parsed:",
            ", ".join(missing_metrics)
        )

    status = (
        "SUCCESS"
        if return_code == 0
        else "FAILED"
    )

    result = {
        "agents": agent_count,
        "mode": mode,
        "status": status,
        "packages_delivered": delivered,
        "throughput_pph": pph,
        "dynamic_replanning_calls": replans,
        "planning_time_seconds": planning_time,
        "return_code": return_code,
        "log_file": log_name
    }

    print("\n[RESULT]")
    print(result)

    return result


# ============================================================
# 5. Main experiment queue
# ============================================================

def main():

    RESULT_DIR.mkdir(parents=True, exist_ok=True)

    results = []

    print("=" * 65)
    print("DORABOT AUTOMATED EXPERIMENT RUNNER")
    print("=" * 65)

    print("Working directory:", ROOT)
    print("Simulation duration:", SIMULATION_MINUTES, "minutes")
    print("Number of experiments:", len(EXPERIMENTS))
    print("Original replanning setting:", original_flag)

    try:

        for index, (agents, enabled) in enumerate(
            EXPERIMENTS,
            start=1
        ):

            print(
                f"\nExperiment {index}/{len(EXPERIMENTS)}"
            )

            result = run_experiment(
                agents,
                enabled
            )

            results.append(result)

            save_summary(results)

            if result["status"] != "SUCCESS":

                print("\n[ERROR] Experiment failed.")
                print("Remaining experiments cancelled.")

                break

    except KeyboardInterrupt:

        print("\n[INTERRUPTED] Stopping experiment.")

        if ACTIVE_PROCESS is not None:

            ACTIVE_PROCESS.terminate()
            ACTIVE_PROCESS.wait()

    finally:

        print("\n[RESTORE] Restoring original replanning setting.")

        AGENT_FILE.write_text(
            original_source,
            encoding="utf-8"
        )

        print(
            "Original setting restored:",
            original_flag
        )

        save_summary(results)

        print("\n" + "=" * 65)
        print("BATCH EXPERIMENT FINISHED")
        print("=" * 65)

        print("Results directory:", RESULT_DIR)
        print(
            "Summary:",
            RESULT_DIR / "experiment_summary.csv"
        )


if __name__ == "__main__":
    main()
