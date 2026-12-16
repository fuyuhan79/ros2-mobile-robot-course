"""独立补充整圈验收、接收负载和逐帧视频解码；不改原始文件。"""

import json
import pathlib
import sys

import cv2

b = pathlib.Path(sys.argv[1])
s = json.loads((b / "analysis/summary.json").read_text())
video = []
for res in s:
    p = b / res["run"]
    events = [json.loads(l) for l in (p / "events.jsonl").read_text().splitlines()]
    world = [json.loads(l) for l in (p / "world.jsonl").read_text().splitlines()]
    images = [x for x in events if x["type"] == "image"]
    cross = [x for x in events if x["type"] == "lap_crossing"]
    faultend = [x for x in events if x["type"] == "fault_end"]
    finished = [x for x in events if x["type"] == "finished"]
    res["task_pass"] = bool(
        res["complete"]
        and res["lap_pass"]
        and faultend
        and cross
        and not any(x["type"] == "sim_timeout" for x in events)
        and cross[0]["mono"] > faultend[0]["mono"]
        and res.get("safe_stop_during_fault")
        and res.get("resume_speed80_delay_s") is not None
    )
    res["lap_crossing_event"] = cross
    res["timeout_events_recorded"] = [x for x in events if x["type"] == "sim_timeout"]
    res["received_wall_hz"] = (len(images) - 1) / (
        images[-1]["mono"] - images[0]["mono"]
    )
    res["received_sim_hz"] = (len(images) - 1) / (
        images[-1]["stamp"] - images[0]["stamp"]
    )
    res["unique_raw_hashes"] = len({x["raw_sha256"] for x in images})
    res["saved_png_count"] = len(list((p / "raw").glob("*.png"))) + len(
        list((p / "input").glob("*.png"))
    )
    cap = cv2.VideoCapture(str(p / "demo.avi"))
    n = 0
    advertised = int(cap.get(cv2.CAP_PROP_FRAME_COUNT))
    fps = cap.get(cv2.CAP_PROP_FPS)
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        assert frame.shape == (320, 640, 3)
        n += 1
    cap.release()
    res["video_approx_average_wall_hz"] = (n - 1) / (
        images[-1]["mono"] - images[0]["mono"]
    )
    video.append(
        {
            "run": res["run"],
            "decoded_frames": n,
            "advertised_frames": advertised,
            "fps": fps,
            "pass_decode": n == advertised and n > 0,
            "approx_average_wall_hz_over_camera_span": res[
                "video_approx_average_wall_hz"
            ],
        }
    )
    if not video[-1]["pass_decode"]:
        raise ValueError("Video failed validation: " + res["run"])
(b / "analysis/extended_summary.json").write_text(
    json.dumps(s, ensure_ascii=False, indent=2)
)
(b / "analysis/video_validation.json").write_text(json.dumps(video, indent=2))
print(json.dumps(s, ensure_ascii=False, indent=2))
