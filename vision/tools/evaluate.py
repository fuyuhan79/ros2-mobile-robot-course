"""Recompute one complete experiment batch without starting ROS."""

import argparse
import csv
import json
import subprocess
import sys
from pathlib import Path

tools = Path(__file__).resolve().parent
columns = [
    "run",
    "lap_pass",
    "lap_sim_s",
    "lap_wall_s",
    "lap_path_m",
    "lap_return_error_m",
    "lap_max_outer_blue_distance_m",
    "command_stop_delay_s",
    "last_valid_to_zero_s",
    "actual_stop_delay_s",
    "resume_speed80_delay_s",
]


def analyze(batch):
    batch = batch.resolve()
    runs = {p.parent.name for p in batch.glob("*/exit_status.json")}
    laps = {
        f"{case}_guarded_confidence_{i}"
        for case in ("degrade", "drop3")
        for i in (1, 2, 3)
    }
    matrix = {
        f"{case}_{mode}_{i}"
        for case in ("normal", "degrade", "drop3")
        for mode in ("original", "guarded", "guarded_confidence")
        for i in (1, 2, 3)
    }
    if runs != laps and runs != matrix:
        raise SystemExit(
            f"Expected 6 lap runs or 27 windows, found {len(runs)}. Check run names and exit_status.json."
        )
    out = batch / "analysis"
    if out.exists():
        raise SystemExit("Analysis directory already exists. Use a fresh batch copy.")

    def call(script, *args):
        subprocess.run(
            [sys.executable, str(tools / script), str(batch), *args],
            check=True,
            stdout=subprocess.DEVNULL,
        )

    call("analyze.py", str(out))
    if runs == matrix:
        rows = json.loads((out / "summary.json").read_text())
        if len(rows) != 27 or not all(
            r["complete"]
            and r["single_cmd_publisher"]
            and r["world_time_monotonic"]
            and r["window_sim_s"] >= 25.9
            and (r["scenario"] == "normal" or "actual_fault_wall_s" in r)
            for r in rows
        ):
            raise SystemExit(
                "Incomplete window or invalid recording. See summary.json."
            )
        print("27 windows recorded. See", out)
        return
    call("supplement.py")
    rows = json.loads((out / "extended_summary.json").read_text())
    with (out / "vision.csv").open("x", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(
            f, fieldnames=columns, extrasaction="ignore", lineterminator="\n"
        )
        writer.writeheader()
        writer.writerows(rows)
    if all("fault_start_mono" in r for r in rows):
        call("plot_states.py")
    for row in rows:
        print(row["run"], "task_pass", row["task_pass"])
    if len(rows) != 6 or not all(
        r["task_pass"] and r["single_cmd_publisher"] for r in rows
    ):
        raise SystemExit(
            "Check extended_summary.json for failed trials or multiple publishers."
        )
    print("Six laps verified. See", out)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("batch", type=Path)
    analyze(parser.parse_args().batch)
