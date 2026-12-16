"""同一冻结窗口统计，失败/未停车保留null，输出目录不能覆盖。"""

import argparse
import hashlib
import json
import pathlib

import matplotlib
import numpy as np
from PIL import Image
from scipy.spatial import cKDTree

matplotlib.use("Agg")
import matplotlib.pyplot as plt

p = argparse.ArgumentParser()
p.add_argument("batch", type=pathlib.Path)
p.add_argument("output", type=pathlib.Path)
a = p.parse_args()
a.output.mkdir(exist_ok=False)
r = pathlib.Path(__file__).resolve().parents[1]
center = np.array([1.514161750475461, 18.934892121678242])
initial = np.array([19.589431818155678, 26.90628910195985])
img = np.array(Image.open(r / "src/trackroad/models/bg.png").convert("RGB")).astype(
    float
)
h, width, _ = img.shape
red, green, blue = img.transpose(2, 0, 1)
v, u = np.where((blue > red + 20) & (blue > green + 20))
u = u / (width - 1)
v = v / (h - 1)
outer = ((u - 0.5) / 0.45) ** 2 + ((v - 0.5) / 0.47) ** 2 > 0.86
tree = cKDTree(
    np.array([center[0] + (u[outer] - 0.5) * 50, center[1] + (0.5 - v[outer]) * 30]).T
)
results = []
series = {}
for run in sorted(a.batch.iterdir()):
    if not run.is_dir() or not (run / "exit_status.json").exists():
        continue
    cfg = json.loads((run / "config.json").read_text(encoding="utf8"))
    e = [
        json.loads(line)
        for line in (run / "events.jsonl").read_text(encoding="utf8").splitlines()
    ]
    world = [
        json.loads(line)
        for line in (run / "world.jsonl").read_text(encoding="utf8").splitlines()
    ]

    def select(kind, events=e):
        return [x for x in events if x["type"] == kind]

    raw = select("image")
    cmd = select("cmd")
    q = select("confidence")
    guard = select("guard")
    start = select("fault_start")
    end = select("fault_end")
    finished = select("finished")
    ex = json.loads((run / "exit_status.json").read_text(encoding="utf8"))
    graph = select("graph")
    first = select("first_camera")[0]
    wt = np.array([x["mono"] for x in world])
    sim = np.array([x["sim"] for x in world])
    xy = np.array([[x["position"]["x"], x["position"]["y"]] for x in world])
    ds = np.linalg.norm(np.diff(xy, axis=0), axis=1)
    speed = ds / np.diff(sim)
    vt = wt[1:]
    dist = tree.query(xy)[0]
    res = {
        "run": run.name,
        "mode": cfg["mode"],
        "scenario": cfg["scenario"],
        "rep": cfg["rep"],
        "phase": cfg["phase"],
        "complete": bool(
            finished
            and finished[-1]["complete"]
            and ex.get("recorder_exit") == 0
            and not ex.get("component_failure")
        ),
        "window_sim_s": float(sim[-1] - sim[0]),
        "window_wall_s": float(wt[-1] - wt[0]),
        "world_time_monotonic": bool(np.all(np.diff(sim) > 0)),
        "world_max_gap_sim_s": float(max(np.diff(sim))),
        "start_error_m": float(np.linalg.norm(xy[0] - initial)),
        "window_path_m": float(ds.sum()),
        "max_outer_blue_distance_m": float(max(dist)),
        "p95_outer_blue_distance_m": float(np.quantile(dist, 0.95)),
        "outside_samples": int((dist > 0.5).sum()),
        "outside_events": int(
            np.sum(np.diff(np.r_[False, dist > 0.5].astype(int)) == 1)
        ),
        "single_cmd_publisher": bool(graph)
        and all(len(x["publishers"]) == 1 for x in graph),
        "raw_frames": len(raw),
        "forwarded_frames": len(select("forwarded")),
    }

    def reason_events(reason, guard=guard):
        values = [x["data"]["reason"] == reason for x in guard]
        return int(np.sum(np.diff(np.r_[False, values].astype(int)) == 1))

    res.update(
        timeout_events=reason_events("receive_timeout"),
        low_q_stop_events=reason_events("low_confidence"),
        invalid_events=reason_events("invalid_format")
        + reason_events("nonincreasing_stamp"),
    )
    if q:
        res.update(
            q_min=float(min(x["data"]["q"] for x in q)),
            q_min_after_startup=float(
                min(x["data"]["q"] for x in q if x["mono"] > first["mono"] + 3)
            ),
            q_median=float(np.median([x["data"]["q"] for x in q])),
            max_q_output_limit_violation=float(
                max(
                    max(0.0, x["data"]["output_v"] - x["data"]["limited_v"])
                    for x in q
                    if x["data"]["state"] in ["RUNNING", "RECOVERING"]
                )
            ),
        )
    t0 = first["mono"]
    reference = t0
    if start and end:
        ts = start[0]["mono"]
        te = end[0]["mono"]
        reference = ts
        # 每个模式都评价相同定义的故障start→end窗口，不与到停车的窗口混用。
        begin = max(0, int(np.searchsorted(wt, ts)) - 1)
        finish = min(len(wt) - 1, int(np.searchsorted(wt, te)))
        window = (wt >= ts) & (wt <= te)
        zero = next(
            (
                x["mono"]
                for x in cmd
                if ts <= x["mono"] < te and x["v"] == 0 and x["w"] == 0
            ),
            None,
        )
        ids = np.where((vt >= ts) & (vt < te) & (speed <= 0.05))[0]
        stop = next(
            (
                int(i)
                for i in ids
                if i + 2 < len(speed)
                and vt[i + 2] < te
                and np.all(speed[i : i + 3] <= 0.05)
            ),
            None,
        )
        stopt = float(vt[stop]) if stop is not None else None
        recover = next(
            (float(t) for t, s in zip(vt, speed) if t >= te and s >= 0.8), None
        )
        resume = next((x["mono"] for x in cmd if x["mono"] >= te and x["v"] > 0), None)
        stopped_window = (vt >= ts) & (vt <= te)
        # 本机monotonic同源；从状态中重建最后实际有效接收时刻。
        last = [
            x["data"]["mono"] - x["data"]["age"]
            for x in guard
            if ts <= x["mono"] < min(te, ts + 0.25) and x["data"]["age"] is not None
        ]
        lv = max(last) if last else None
        res.update(
            fault_start_mono=ts,
            fault_end_mono=te,
            actual_fault_wall_s=te - ts,
            trigger_sim_s=start[0]["relative_sim"],
            fault_displacement_m=float(ds[begin:finish].sum()),
            fault_max_outer_blue_distance_m=float(max(dist[window])),
            fault_outside_samples=int((dist[window] > 0.5).sum()),
            first_zero_mono=zero,
            command_stop_delay_s=zero - ts if zero else None,
            last_valid_to_zero_s=zero - lv
            if zero and lv and cfg["scenario"] == "drop3"
            else None,
            actual_stop_mono=stopt,
            actual_stop_delay_s=stopt - ts if stopt else None,
            min_speed_during_fault_mps=float(min(speed[stopped_window])),
            resume_command_delay_s=resume - te if resume else None,
            resume_speed80_delay_s=recover - te if recover else None,
            raw_during_fault=sum(ts <= x["mono"] < te for x in raw),
            forwarded_during_fault=sum(
                ts <= x["mono"] < te for x in select("forwarded")
            ),
            safe_stop_during_fault=stopt is not None,
            full_task_completed=False,
        )
    else:
        res["full_task_completed"] = False
    angle = np.unwrap(np.arctan2(xy[:, 1] - center[1], xy[:, 0] - center[0]))
    theta0 = np.arctan2(*(initial - center)[::-1])
    angle += round((theta0 - angle[0]) / (2 * np.pi)) * 2 * np.pi
    progress = angle - theta0
    cross = np.flatnonzero(progress >= 2 * np.pi)
    if len(cross):
        j = int(cross[0])
        quadrants = all(
            np.any(
                (progress[: j + 1] >= k * np.pi / 2)
                & (progress[: j + 1] < (k + 1) * np.pi / 2)
            )
            for k in range(4)
        )
        ret = float(np.linalg.norm(xy[j] - initial))
        passed = bool(
            res["start_error_m"] <= 0.5
            and ret <= 0.5
            and quadrants
            and max(dist[: j + 1]) <= 0.5
            and np.all(np.diff(sim) > 0)
            and max(np.diff(sim)) <= 0.5
        )
        res.update(
            lap_crossing=True,
            lap_pass=passed,
            lap_sim_s=float(sim[j] - sim[0]),
            lap_wall_s=float(wt[j] - wt[0]),
            lap_path_m=float(ds[:j].sum()),
            lap_return_error_m=ret,
            lap_max_outer_blue_distance_m=float(max(dist[: j + 1])),
            full_task_completed=passed,
        )
    else:
        res.update(lap_crossing=False, lap_pass=False)
    res["source_sha256"] = {
        n: hashlib.sha256((run / n).read_bytes()).hexdigest()
        for n in ["events.jsonl", "world.jsonl", "config.json", "exit_status.json"]
    }
    results.append(res)
    series[run.name] = (
        wt - reference,
        xy,
        dist,
        vt - reference,
        speed,
        np.array([x["mono"] - reference for x in cmd]),
        np.array([x["v"] for x in cmd]),
        q,
        reference,
        res,
    )
(a.output / "summary.json").write_text(json.dumps(results, ensure_ascii=True, indent=2))
for scenario in (
    ["normal", "degrade", "drop3"]
    if any(x["mode"] == "original" for x in results)
    else []
):
    fig, axes = plt.subplots(3, 3, figsize=(17, 10), sharex=True, sharey=True)
    for row in range(3):
        for col, mode in enumerate(["original", "guarded", "guarded_confidence"]):
            ax = axes[row, col]
            name = f"{scenario}_{mode}_{row + 1}"
            if name not in series:
                ax.axis("off")
                continue
            wt, xy, d, vt, speed, ct, cv, q, reference, res = series[name]
            ax.step(ct, cv, where="post", label="cmd v")
            ax.plot(vt, speed, label="world speed", lw=1)
            if q:
                ax.plot(
                    [x["mono"] - reference for x in q],
                    [x["data"]["q"] for x in q],
                    label="q",
                    lw=0.8,
                )
            if scenario != "normal":
                ax.axvspan(
                    0, res.get("actual_fault_wall_s", 3), color="red", alpha=0.12
                )
            ax.set_title(name)
            ax.grid(alpha=0.3)
            ax.set_ylabel("m/s or q")
            ax.legend(fontsize=7)
            if row == 2:
                ax.set_xlabel(
                    "wall s from first camera"
                    if scenario == "normal"
                    else "wall s from fault start"
                )
    fig.tight_layout()
    fig.savefig(a.output / f"{scenario}_speed_q.png", dpi=140)
    plt.close(fig)
for scenario in (
    ["normal", "degrade", "drop3"]
    if any(x["mode"] == "original" for x in results)
    else []
):
    fig, axes = plt.subplots(3, 3, figsize=(16, 10), sharex=True, sharey=True)
    for row in range(3):
        for col, mode in enumerate(["original", "guarded", "guarded_confidence"]):
            ax = axes[row, col]
            name = f"{scenario}_{mode}_{row + 1}"
            if name not in series:
                ax.axis("off")
                continue
            wt, xy, d, vt, speed, ct, cv, q, ref, res = series[name]
            ax.imshow(
                img.astype(np.uint8),
                extent=[center[0] - 25, center[0] + 25, center[1] - 15, center[1] + 15],
            )
            ax.plot(*xy.T, "r-", lw=1)
            ax.set_title(name)
            ax.set_aspect("equal")
    fig.tight_layout()
    fig.savefig(a.output / f"{scenario}_trajectory.png", dpi=140)
    plt.close(fig)
print(json.dumps(results, ensure_ascii=True, indent=2))
