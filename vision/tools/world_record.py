import json
import pathlib
import subprocess
import sys
import time

out = pathlib.Path(sys.argv[1])
f = (out / "world.jsonl").open("x", buffering=1)
err = (out / "world_stderr.log").open("x")
last = -1
c = subprocess.Popen(
    [
        "ign",
        "topic",
        "-e",
        "-t",
        "/world/trackroadworld/pose/info",
        "--json-output",
        "-d",
        "500",
    ],
    stdout=subprocess.PIPE,
    stderr=err,
    text=True,
)
try:
    for line in c.stdout:
        try:
            d = json.loads(line)
        except json.JSONDecodeError:
            continue
        s = d.get("header", {}).get("stamp", {})
        t = float(s.get("sec", 0)) + float(s.get("nsec", 0)) * 1e-9
        if t - last < 0.05:
            continue
        car = next((v for v in d.get("pose", []) if v.get("name") == "car"), None)
        if car:
            f.write(json.dumps(dict(mono=time.monotonic(), sim=t, **car)) + "\n")
            last = t
finally:
    c.terminate()
    f.close()
    err.close()
