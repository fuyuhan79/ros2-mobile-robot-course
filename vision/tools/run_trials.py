"""Launch each trial in a fresh Gazebo world on Ubuntu 22.04 / ROS 2 Humble."""

import argparse
import hashlib
import json
import os
import pathlib
import shutil
import signal
import subprocess
import sys
import time

p = argparse.ArgumentParser()
p.add_argument("suite", choices=["laps", "matrix"])
p.add_argument("batch", type=pathlib.Path, help="New output directory")
p.add_argument("--domain", type=int, default=60, choices=range(102), metavar="ID")
p.add_argument(
    "--dry-run",
    action="store_true",
    help="Print trial plan without starting ROS or creating files",
)
a = p.parse_args()
suite = a.suite
b = a.batch.resolve()
r = pathlib.Path(__file__).resolve().parents[1]
os.chdir(r)
share = r / "src/trackroad"
jobs = (
    [
        (rep, scenario, "guarded_confidence", 180.0)
        for scenario in ["degrade", "drop3"]
        for rep in range(1, 4)
    ]
    if suite == "laps"
    else [
        (rep, scenario, mode, 26.0)
        for rep in range(1, 4)
        for scenario in ["normal", "degrade", "drop3"]
        for mode in ["original", "guarded", "guarded_confidence"]
    ]
)


def hashes():
    return {
        str(f.relative_to(r)): hashlib.sha256(f.read_bytes()).hexdigest()
        for root in [r / "tools", share]
        for f in sorted(root.rglob("*"))
        if f.is_file()
        and f.suffix in [".py", ".json", ".yaml", ".sdf", ".png", ".rviz"]
    }


initial = hashes()
if not a.dry_run:
    if (
        sys.platform != "linux"
        or os.environ.get("ROS_DISTRO") != "humble"
        or not os.environ.get("DISPLAY")
    ):
        raise SystemExit("Use a desktop terminal with ROS 2 Humble and DISPLAY.")
    for exe in ["ign", "ros2"]:
        if not shutil.which(exe):
            raise SystemExit("Missing executable: " + exe)
    import importlib

    for module in ("cv2", "rclpy", "scipy", "matplotlib", "PIL", "numpy"):
        importlib.import_module(module)

    for pkg in ("trackroad", "ros_gz_bridge", "ros_gz_image", "tf2_ros", "rviz2"):
        subprocess.run(["ros2", "pkg", "prefix", pkg], check=True)
    b.mkdir(parents=True, exist_ok=False)
    (b / "source_sha256.json").write_text(json.dumps(initial, indent=2))
    print(b, flush=True)


def cleanup(children):
    # Only signal process groups created for this trial.
    for sig, delay in [(signal.SIGINT, 2), (signal.SIGTERM, 2), (signal.SIGKILL, 0)]:
        for _, proc in children:
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                pass
        if delay:
            time.sleep(delay)
        for _, proc in children:
            proc.poll()
    for _, proc in children:
        proc.wait(timeout=5)


signal.signal(signal.SIGTERM, lambda s, f: (_ for _ in ()).throw(KeyboardInterrupt()))
for rep, scenario, mode, duration in jobs:
    out = b / f"{scenario}_{mode}_{rep}"
    if hashes() != initial:
        raise SystemExit("Inputs changed during the batch")
    env = os.environ.copy()
    env.update(
        PYTHONPATH=str(share) + os.pathsep + env.get("PYTHONPATH", ""),
        LIBGL_ALWAYS_SOFTWARE="1",
        ROS_DOMAIN_ID=str(a.domain),
        IGN_PARTITION=f"lap_{os.getpid()}_{out.name}",
        ROS_LOG_DIR=str(out / "ros"),
        IGN_GAZEBO_RESOURCE_PATH=str(share / "models"),
    )
    cmds = [
        (
            "recorder",
            [
                sys.executable,
                "tools/relay_lap.py" if suite == "laps" else "tools/relay_record.py",
                str(out),
                scenario,
                "--duration",
                str(duration),
            ],
        ),
        ("world", [sys.executable, "tools/world_record.py", str(out)]),
        (
            "server",
            [
                "ign",
                "gazebo",
                "-s",
                "-r",
                "-v3",
                str(share / "models/raceworldallinone.sdf"),
            ],
        ),
        (
            "control_bridge",
            [
                "ros2",
                "run",
                "ros_gz_bridge",
                "parameter_bridge",
                "--ros-args",
                "-p",
                "config_file:=" + str(share / "config/track_bridge.yaml"),
            ],
        ),
        ("image_bridge", ["ros2", "run", "ros_gz_image", "image_bridge", "/camera"]),
        (
            "controller",
            ["ros2", "launch", str(r / "tools/control.launch.py"), "mode:=" + mode],
        ),
        ("gui", ["ign", "gazebo", "-g", "-v3"]),
        (
            "tf",
            [
                "ros2",
                "run",
                "tf2_ros",
                "static_transform_publisher",
                "--frame-id",
                "map",
                "--child-frame-id",
                "odom",
            ],
        ),
        (
            "rviz",
            ["ros2", "run", "rviz2", "rviz2", "-d", str(share / "config/rviz.rviz")],
        ),
    ]
    if a.dry_run:
        print(out.name, duration, [name for name, _ in cmds])
        continue
    out.mkdir()
    (out / "config.json").write_text(
        json.dumps(
            {
                "phase": "formal",
                "mode": mode,
                "scenario": scenario,
                "rep": rep,
                "duration": duration,
                "domain": a.domain,
            },
            indent=2,
        )
    )
    children = []
    files = []
    status = {}
    print("START", out.name, flush=True)
    try:
        for name, cmd in cmds:
            f = (out / (name + ".log")).open("x")
            files.append(f)
            children.append(
                (
                    name,
                    subprocess.Popen(
                        cmd,
                        env=env,
                        stdout=f,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    ),
                )
            )
        (out / "pids.json").write_text(
            json.dumps({n: c.pid for n, c in children}, indent=2)
        )
        start = time.monotonic()
        while children[0][1].poll() is None and time.monotonic() - start < max(
            130, duration * 2.7 + 40
        ):
            dead = [(n, c.poll()) for n, c in children[1:] if c.poll() is not None]
            if dead:
                status["component_failure"] = dead
                break
            time.sleep(0.2)
        status.update(
            recorder_exit=children[0][1].poll(), elapsed=time.monotonic() - start
        )
    except KeyboardInterrupt:
        status["interrupted"] = True
    finally:
        cleanup(children)
        for f in files:
            f.close()
        (out / "exit_status.json").write_text(json.dumps(status, indent=2))
        print("END", out.name, status, flush=True)
    if (
        status.get("component_failure")
        or status.get("recorder_exit") != 0
        or status.get("interrupted")
    ):
        raise SystemExit(2)
if a.dry_run:
    raise SystemExit(0)
(b / "completed.json").write_text(
    json.dumps({"jobs_complete": len(jobs), "finished_wall": time.time()}, indent=2)
)
print("FINISHED", b, flush=True)

subprocess.run([sys.executable, "tools/evaluate.py", str(b)], check=True)
