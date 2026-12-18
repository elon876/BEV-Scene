"""Run after sourcing the ROS 2 overlay, on an unused local ROS_DOMAIN_ID."""
import os
import signal
import subprocess
import tempfile
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Float64MultiArray
from replay import fixture


def exercise(node, root, color):
    out = root / ("color" if color else "lidar")
    proc = subprocess.Popen(["ros2", "run", "bev_scene_ros2", "bev_node",
                             "--ros-args", "-p", f"output_dir:={out}",
                             "-p", "keyframe_interval:=1", "-p", "accumulate_frames:=1",
                             "-p", f"use_color:={str(color).lower()}"], start_new_session=True)
    pubs = [node.create_publisher(cls, topic, 32) for cls, topic in [
        (Odometry, "/aft_mapped_to_init"), (PointCloud2, "/cloud_lio"),
        (PointCloud2, "/cloud_registered")]]
    paths, events = [], []
    subs = [node.create_subscription(RosPath, "/bev_scene/path", paths.append, 10),
            node.create_subscription(Float64MultiArray, "/bev_scene/loop", events.append, 10)]

    def wait_for(ok):
        deadline = time.monotonic() + 15
        while not ok():
            if proc.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError(f"Timeout or node failure: paths={len(paths)}, loops={len(events)}")
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        wait_for(lambda: all(p.get_subscription_count() for p in pubs[:3 if color else 2])
                 and all(s.get_publisher_count() for s in subs))
        time.sleep(1.0)
        cloud = PointCloud2(height=1, width=3000, point_step=20, row_step=60000,
                            is_dense=True)
        cloud.fields = [PointField(name=k, offset=4*j, datatype=PointField.FLOAT32, count=1)
                        for j, k in enumerate(["x", "y", "z", "intensity", "rgb"])]
        for i in range(31):
            odom = Odometry()
            odom.header.frame_id = "camera_init"
            odom.header.stamp.sec = i+1
            odom.pose.pose.orientation.w = 1.0
            odom.pose.pose.position.x = 0.08 if i == 30 else float(min(i, 30-i))
            cloud.header = odom.header
            cloud.data = (root / ("drift.pcd" if i == 30 else "scan.pcd")).read_bytes()[-60000:]
            pubs[1].publish(cloud)
            if color:
                pubs[2].publish(cloud)
            pubs[0].publish(odom)
            wait_for(lambda: paths and len(paths[-1].poses) == i+1)
        wait_for(lambda: events)
        assert list(events[0].data[:2]) == [30, 0]
        assert abs(events[0].data[7] - 0.08) < 0.01
        assert paths[-1].header.frame_id == "map"
        assert abs(paths[-1].poses[-1].pose.position.x) < 0.08
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=15)
        for p in pubs:
            node.destroy_publisher(p)
        for s in subs:
            node.destroy_subscription(s)
    assert len((out / "trajectory_corrected.txt").read_text().splitlines()) == 31
    print("PASS", out.name, flush=True)


if __name__ == "__main__":
    if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST" or not os.getenv("ROS_DOMAIN_ID"):
        raise SystemExit("Use an unused ROS_DOMAIN_ID and ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
    rclpy.init()
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        fixture(root)
        for use_color in [True, False]:
            node = rclpy.create_node("bev_replay")
            try:
                exercise(node, root, use_color)
            finally:
                node.destroy_node()
    rclpy.shutdown()
