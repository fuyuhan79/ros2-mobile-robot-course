"""Prepare a separate ALL trial using a stricter global cost limit."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import sys

def prepare(source):
    code = (source / "search.py").read_text(encoding="utf-8")
    old = "costs[y*width+x]<253"
    if code.count(old) != 1:
        raise RuntimeError("Unexpected search.py version; trial not started")
    code = code.replace(old, "costs[y*width+x] < (140 if enhanced else 253)")
    compile(code, "search.py", "exec")
    trial = Path(tempfile.mkdtemp(prefix="margin140-", dir=source))
    for name in ("mission.py", "run_goal.py", "routing.py", "compare.py",
                 "control.py", "vision.py", "tide_vision_v2.py", "goals.json"):
        shutil.copyfile(source / name, trial / name)
    (trial / "search.py").write_text(code, encoding="utf-8")
    return trial

if __name__ == "__main__":
    trial = prepare(Path.cwd())
    print("ALL global cost < 140 | trial", trial, flush=True)
    runner = Path(__file__).resolve().with_name("tide_vision_run.sh")
    sys.exit(subprocess.call(["bash", str(runner), "all"], cwd=trial))
