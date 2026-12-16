import json
import pathlib
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt

b = pathlib.Path(sys.argv[1])
s = json.loads((b / "analysis/extended_summary.json").read_text())
state = {"WAITING": -1, "STOPPED": 0, "CONFIRMING": 1, "RECOVERING": 2, "RUNNING": 3}
for scenario in ["degrade", "drop3"]:
    fig, axes = plt.subplots(3, 2, figsize=(15, 11))
    for row, x in enumerate(
        sorted((v for v in s if v["scenario"] == scenario), key=lambda v: v["rep"])
    ):
        e = [
            json.loads(l)
            for l in (b / x["run"] / "events.jsonl").read_text().splitlines()
        ]
        q = [v for v in e if v["type"] == "confidence"]
        cmd = [v for v in e if v["type"] == "cmd"]
        ref = x["fault_start_mono"]
        end = x["actual_fault_wall_s"]
        world = [
            json.loads(l)
            for l in (b / x["run"] / "world.jsonl").read_text().splitlines()
        ]
        wt = np.array([v["mono"] for v in world])
        sim = np.array([v["sim"] for v in world])
        xy = np.array([[v["position"]["x"], v["position"]["y"]] for v in world])
        speed = np.linalg.norm(np.diff(xy, axis=0), axis=1) / np.diff(sim)
        for col in [0, 1]:
            ax = axes[row, col]
            ax.step(
                [v["mono"] - ref for v in cmd],
                [v["v"] for v in cmd],
                where="post",
                label="command v (m/s)",
                lw=1,
            )
            ax.plot(wt[1:] - ref, speed, label="world speed (m/s)", lw=0.7)
            ax.plot(
                [v["mono"] - ref for v in q],
                [v["data"]["q"] for v in q],
                label="q",
                lw=0.8,
            )
            ax.axvspan(0, end, color="red", alpha=0.12)
            ax.grid(alpha=0.2)
            twin = ax.twinx()
            twin.step(
                [v["mono"] - ref for v in q],
                [state.get(v["data"]["state"], -1) for v in q],
                where="post",
                color="purple",
                alpha=0.4,
                lw=0.8,
            )
            twin.set_ylim(-1.2, 3.4)
            twin.set_yticks(list(state.values()), list(state.keys()), fontsize=7)
            ax.set_title(
                f"{scenario} #{x['rep']}: "
                + ("complete lap" if col == 0 else "fault and recovery")
            )
            ax.set_xlabel("wall seconds from fault start")
            ax.set_ylabel("m/s or engineering score")
            ax.legend(fontsize=7, loc="lower right")
            if col == 1:
                ax.set_xlim(-2, 10)
    fig.tight_layout()
    fig.savefig(b / "analysis" / f"{scenario}_speed_q_state.png", dpi=150)
    plt.close(fig)
from PIL import Image

r = pathlib.Path(__file__).resolve().parents[1]
background = np.array(Image.open(r / "src/trackroad/models/bg.png").convert("RGB"))
center = [1.514161750475461, 18.934892121678242]
fig, axes = plt.subplots(2, 3, figsize=(15, 7), sharex=True, sharey=True)
for x in s:
    ax = axes[0 if x["scenario"] == "degrade" else 1, x["rep"] - 1]
    world = [
        json.loads(l) for l in (b / x["run"] / "world.jsonl").read_text().splitlines()
    ]
    xy = np.array([[v["position"]["x"], v["position"]["y"]] for v in world])
    ax.imshow(
        background,
        extent=[center[0] - 25, center[0] + 25, center[1] - 15, center[1] + 15],
    )
    ax.plot(*xy.T, "r-", lw=1)
    ax.scatter([xy[0, 0]], [xy[0, 1]], c="green", s=20, label="fixed start")
    ax.set_title(
        f"{x['scenario']} #{x['rep']}: " + ("PASS" if x["task_pass"] else "FAIL")
    )
    ax.set_aspect("equal")
    ax.set_xlabel("world x (m)")
    ax.set_ylabel("world y (m)")
fig.tight_layout()
fig.savefig(b / "analysis/all_six_trajectories.png", dpi=150)
plt.close(fig)
