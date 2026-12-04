"""Listens to the sensor horn topics from OUTSIDE Isaac Sim (system ROS 2 Jazzy), like RViz would.
Run:  source /opt/ros/jazzy/setup.bash && python3 scripts/ros2_horn_check.py [seconds] [output folder]
Prints the rate of each topic (wall clock, and simulation time from the message stamps), the points per lidar scan, the frames in /tf (and the last transform of each pair), and saves the last lidar scan
(cloud.npy, x y z in livox_frame) and the last front / back image (front.npy, back.npy) into the output folder.
"""
import json
import os
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image, PointCloud2
from tf2_msgs.msg import TFMessage

SECONDS = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
OUT = sys.argv[2] if len(sys.argv) > 2 else "."
os.makedirs(OUT, exist_ok=True)

rclpy.init()
node = rclpy.create_node("horn_check")
stats = {t: {"n": 0, "first": None, "last": None, "stamps": []} for t in
         ("/livox/lidar", "/insta360/front/image_raw", "/insta360/back/image_raw", "/tf", "/clock")}
info = {"tf_pairs": set(), "points": [], "lidar_frame": None, "image": {}}


def seen(topic, header=None):
    s, now = stats[topic], time.time()
    if header is not None:
        s["stamps"].append(header.stamp.sec + header.stamp.nanosec * 1e-9)
    s["n"] += 1
    s["first"] = s["first"] or now
    s["last"] = now


def on_cloud(m):
    seen("/livox/lidar", m.header)
    info["lidar_frame"] = m.header.frame_id
    info["fields"] = [(f.name, f.offset, f.datatype) for f in m.fields]
    names = [f.name for f in m.fields]
    off = {f.name: f.offset for f in m.fields}
    raw = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
    xyz = np.stack([raw[:, off[k]:off[k] + 4].copy().view("<f4")[:, 0] for k in "xyz"], 1) if "x" in names else None
    info["points"].append(int(m.width * m.height))
    if xyz is not None:
        info["cloud"] = xyz


def on_image(name):
    def cb(m):
        seen(f"/insta360/{name}/image_raw", m.header)
        info["image"][name] = (m.width, m.height, m.encoding, m.header.frame_id)
        info[name] = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)
    return cb


def on_tf(m):
    seen("/tf")
    for t in m.transforms:
        info["tf_pairs"].add((t.header.frame_id, t.child_frame_id))
        a, q = t.transform.translation, t.transform.rotation
        info.setdefault("tf_last", {})[f"{t.header.frame_id}->{t.child_frame_id}"] = \
            dict(xyz=[a.x, a.y, a.z], xyzw=[q.x, q.y, q.z, q.w], stamp=t.header.stamp.sec + 1e-9 * t.header.stamp.nanosec)


qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
node.create_subscription(PointCloud2, "/livox/lidar", on_cloud, qos)
rel = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)     # big images: reliable, like RViz
node.create_subscription(Image, "/insta360/front/image_raw", on_image("front"), rel)
node.create_subscription(Image, "/insta360/back/image_raw", on_image("back"), rel)
node.create_subscription(TFMessage, "/tf", on_tf, qos)
node.create_subscription(Clock, "/clock", lambda m: seen("/clock"), qos)
end = time.time() + SECONDS
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)

result = {}
for t, s in stats.items():
    dt = (s["last"] - s["first"]) if s["n"] > 1 else 0
    result[t] = {"messages": s["n"], "rate_hz": round((s["n"] - 1) / dt, 2) if dt > 0 else 0.0}
    st_ = sorted(set(s["stamps"]))
    if len(st_) > 2:      # rate in SIMULATION time (header stamps), the rate the sensor really has
        result[t]["sim_rate_hz"] = round((len(st_) - 1) / (st_[-1] - st_[0]), 2)
        gaps = np.round(np.diff(st_), 3)
        v, n = np.unique(gaps, return_counts=True)
        result[t]["stamp_gaps_s"] = {str(a): int(b) for a, b in list(zip(v, n))[:8]}
result["lidar_frame"] = info["lidar_frame"]
result["lidar_points_per_message"] = {"median": float(np.median(info["points"])) if info["points"] else 0,
                                      "min": min(info["points"], default=0), "max": max(info["points"], default=0)}
result["lidar_fields"] = info.get("fields")
result["images"] = info["image"]
result["tf_pairs"] = sorted(info["tf_pairs"])
result["tf_last"] = info.get("tf_last", {})        # the last transform of each pair: translation, quaternion x y z w
for k in ("cloud", "front", "back"):
    if k in info:
        np.save(os.path.join(OUT, k + ".npy"), info[k])
json.dump(result, open(os.path.join(OUT, "ros2_check.json"), "w"), indent=1)
print("ROS2_CHECK " + json.dumps(result), flush=True)
node.destroy_node()
rclpy.shutdown()
