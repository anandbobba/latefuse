"""Writes a small bag with a known delay, converts it, and reads the log back."""
import sys
from pathlib import Path

import rosbag2_py
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "scripts"))
from bag_to_log import convert  # noqa: E402


def topic(name, kind):
    try:
        return rosbag2_py.TopicMetadata(id=0, name=name, type=kind, serialization_format="cdr")
    except TypeError:  # ROS 2 Humble has no id
        return rosbag2_py.TopicMetadata(name=name, type=kind, serialization_format="cdr")


def test_delay_is_kept(tmp_path):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(tmp_path / "bag"), storage_id="sqlite3"),
                rosbag2_py.ConverterOptions("cdr", "cdr"))
    writer.create_topic(topic("/odom", "nav_msgs/msg/Odometry"))
    writer.create_topic(topic("/fix", "geometry_msgs/msg/PoseWithCovarianceStamped"))
    for k in range(200):
        ns = 1_000_000_000_000 + k * 50_000_000
        o = Odometry()
        o.header.stamp.sec, o.header.stamp.nanosec = divmod(ns, 1_000_000_000)
        o.twist.twist.linear.x = 1.0
        writer.write("/odom", serialize_message(o), ns)
        if k % 10 == 0:
            p = PoseWithCovarianceStamped()
            p.header.stamp = o.header.stamp
            p.pose.pose.position.x = k * 0.05
            p.pose.pose.orientation.w = 1.0
            p.pose.covariance[0] = p.pose.covariance[7] = 0.04
            writer.write("/fix", serialize_message(p), ns + 300_000_000)  # arrives 0.3 s later
    del writer

    out = tmp_path / "log.csv"
    convert(tmp_path / "bag", out, "/odom", "/fix")
    rows = [line.split(",") for line in out.read_text().splitlines() if not line.startswith("#")]
    fixes = [list(map(float, r[1:])) for r in rows if r[0] == "xy"]
    assert len(fixes) == 20 and sum(r[0] == "input" for r in rows) == 200
    for taken, arrived, x, y, sx, sy in fixes:
        assert abs(arrived - taken - 0.3) < 1e-5 and abs(x - taken) < 1e-5 and y == 0 and sx == sy == 0.2
