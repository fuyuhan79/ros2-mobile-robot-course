"""真实输入记录与故障转发；保留原始及受损PNG。"""

import argparse
import hashlib
import json
import pathlib
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String

p = argparse.ArgumentParser()
p.add_argument("output", type=pathlib.Path)
p.add_argument("scenario", choices=["normal", "degrade", "drop3"])
p.add_argument("--duration", type=float, default=180)
a = p.parse_args()


class Relay(Node):
    def __init__(self):
        super().__init__("confidence_fault_relay")
        self.f = (a.output / "events.jsonl").open("x", buffering=1)
        (a.output / "raw").mkdir()
        (a.output / "input").mkdir()
        self.pub = self.create_publisher(Image, "/camera_control", 10)
        self.origin = None
        self.start = None
        self.end = None
        self.done = False
        self.lastvideo = 0
        self.raw = 0
        self.forwarded = 0
        self.state = "original"
        self.q = None
        self.v = 0.0
        self.w = 0.0
        self.startwall = time.monotonic()
        self.lastforward = None
        self.lastpng = -100.0
        self.worldpos = 0
        self.angle = None
        self.progress = 0.0
        self.quadrants = set()
        self.worldfirst = None
        self.prevworld = None
        self.maxgap = 0.0
        self.start_error = None
        self.video = cv2.VideoWriter(
            str(a.output / "demo.avi"), cv2.VideoWriter_fourcc(*"MJPG"), 5, (640, 320)
        )
        if not self.video.isOpened():
            raise RuntimeError("视频不可写")
        self.subs = [
            self.create_subscription(
                Image, "/camera", self.image, qos_profile_sensor_data
            ),
            self.create_subscription(Twist, "/cmd_vel", self.cmd, 100),
            self.create_subscription(String, "/timeout_guard/status", self.status, 100),
            self.create_subscription(
                String, "/confidence/status", self.confidence, 100
            ),
        ]
        self.create_timer(1.0, self.graph)
        self.create_timer(0.1, self.check_lap)

    def check_lap(self):
        import math

        path = a.output / "world.jsonl"
        if not path.exists():
            return
        with path.open() as f:
            f.seek(self.worldpos)
            while True:
                pos = f.tell()
                line = f.readline()
                if not line or not line.endswith("\n"):
                    self.worldpos = pos
                    break
                self.worldpos = f.tell()
                d = json.loads(line)
                x = d["position"]["x"]
                y = d["position"]["y"]
                theta = math.atan2(y - 18.934892121678242, x - 1.514161750475461)
                if self.worldfirst is None:
                    self.worldfirst = d
                    self.start_error = math.hypot(
                        x - 19.589431818155678, y - 26.90628910195985
                    )
                    self.angle = theta
                    self.progress = theta - math.atan2(
                        26.90628910195985 - 18.934892121678242,
                        19.589431818155678 - 1.514161750475461,
                    )
                else:
                    self.progress += (theta - self.angle + math.pi) % (
                        2 * math.pi
                    ) - math.pi
                    self.angle = theta
                    gap = d["sim"] - self.prevworld["sim"]
                    self.maxgap = max(self.maxgap, gap)
                self.prevworld = d
                if 0 <= self.progress < 2 * math.pi:
                    self.quadrants.add(int(self.progress / (math.pi / 2)))
                if self.progress >= 2 * math.pi:
                    self.log(
                        "lap_crossing",
                        world_sim=d["sim"],
                        world_mono=d["mono"],
                        return_error=math.hypot(
                            x - 19.589431818155678, y - 26.90628910195985
                        ),
                        quadrants=sorted(self.quadrants),
                        start_error=self.start_error,
                        maxgap=self.maxgap,
                    )
                    self.done = True
                    return

    def log(self, kind, **kw):
        self.f.write(json.dumps(dict(type=kind, mono=time.monotonic(), **kw)) + "\n")

    def graph(self):
        self.log(
            "graph",
            publishers=[
                x.node_name for x in self.get_publishers_info_by_topic("/cmd_vel")
            ],
        )

    def cmd(self, m):
        self.v = m.linear.x
        self.w = m.angular.z
        self.log("cmd", v=self.v, w=self.w)

    def status(self, m):
        d = json.loads(m.data)
        self.state = d["state"]
        self.log("guard", data=d)

    def confidence(self, m):
        d = json.loads(m.data)
        self.q = d.get("q")
        self.state = d.get("state", self.state)
        self.log("confidence", data=d)

    def image(self, m):
        now = time.monotonic()
        stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.origin is None:
            self.origin = stamp
            self.log("first_camera", stamp=stamp)
        rel = stamp - self.origin
        self.raw += 1
        if a.scenario != "normal" and rel >= 8 and self.start is None:
            self.start = now
            self.log(
                "fault_start",
                stamp=stamp,
                relative_sim=rel,
                last_forward=self.lastforward,
                duration=3.0,
            )
        active = self.start is not None and self.end is None
        if active and now - self.start >= 3:
            self.end = now
            active = False
            self.log("fault_end", stamp=stamp, relative_sim=rel)
        raw = (
            np.frombuffer(m.data, np.uint8)
            .reshape(m.height, m.step)[:, : m.width * 3]
            .reshape(m.height, m.width, 3)
            .copy()
        )
        damaged = raw.copy()
        # 固定中部竖带灰度遮挡：帧持续合法并递增，原相机/世界不变。
        if active and a.scenario == "degrade":
            left = int(0.25 * m.width)
            right = int(0.75 * m.width)
            gray = np.rint(damaged[:, left:right].mean(axis=2)).astype(np.uint8)
            damaged[:, left:right] = gray[:, :, None]
        blocked = active and a.scenario == "drop3"
        name = f"{self.raw:06d}.png"
        if rel - self.lastpng >= 5 or (active and rel - self.lastpng >= 0.5):
            self.lastpng = rel
            cv2.imwrite(
                str(a.output / "raw" / name), cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
            )
            cv2.imwrite(
                str(a.output / "input" / name), cv2.cvtColor(damaged, cv2.COLOR_RGB2BGR)
            )
        self.log(
            "image",
            stamp=stamp,
            relative_sim=rel,
            index=self.raw,
            active=active,
            forwarded=not blocked,
            raw_sha256=hashlib.sha256(raw.tobytes()).hexdigest(),
            input_sha256=hashlib.sha256(damaged.tobytes()).hexdigest(),
            encoding=m.encoding,
            width=m.width,
            height=m.height,
            step=m.step,
        )
        if not blocked:
            # 保持原stamp、编码、step，逐行重写有效像素，不改变行尾padding。
            data = np.frombuffer(m.data, np.uint8).copy().reshape(m.height, m.step)
            data[:, : m.width * 3] = damaged.reshape(m.height, m.width * 3)
            m.data = data.tobytes()
            self.pub.publish(m)
            self.forwarded += 1
            self.lastforward = time.monotonic()
            self.log("forwarded", stamp=stamp, index=self.raw)
        if now - self.lastvideo >= 0.2:
            self.lastvideo = now
            frame = np.zeros((320, 640, 3), np.uint8)
            frame[:240, :320] = cv2.cvtColor(raw, cv2.COLOR_RGB2BGR)
            frame[:240, 320:] = cv2.cvtColor(damaged, cv2.COLOR_RGB2BGR)
            cv2.putText(
                frame,
                f"{a.scenario} sim={rel:.2f} input={'BLOCKED' if blocked else 'LIVE'}",
                (8, 265),
                0,
                0.5,
                (255, 255, 255),
                1,
            )
            cv2.putText(
                frame,
                f"{self.state} q={self.q} v={self.v:.3f} w={self.w:.3f}",
                (8, 291),
                0,
                0.46,
                (255, 255, 255),
                1,
            )
            self.video.write(frame)
        if rel >= a.duration:
            self.log("sim_timeout", relative_sim=rel)
            self.done = True


rclpy.init()
n = Relay()
try:
    while not n.done and time.monotonic() - n.startwall < max(
        120, a.duration * 2.7 + 30
    ):
        rclpy.spin_once(n, timeout_sec=0.1)
    n.log("finished", complete=n.done, raw=n.raw, forwarded=n.forwarded)
finally:
    n.video.release()
    n.f.close()
    n.destroy_node()
    rclpy.shutdown()
if not n.done:
    raise SystemExit(2)
