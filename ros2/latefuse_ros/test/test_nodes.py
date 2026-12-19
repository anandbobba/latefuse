"""A robot drives in a circle for 20 s. Its position sensor goes through the fault node.
The full filter must stay good where the plain one does not."""
import math
import random
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.time import Time

SPEED, TURN = 1.5, 0.3  # m/s, rad/s


def generate_test_description():
    node = launch_ros.actions.Node
    return launch.LaunchDescription([
        node(package="latefuse_ros", executable="fault_node", remappings=[("fix_out", "fix")],
             parameters=[{"delay": 0.5, "wrong": 0.1, "wrong_size": 8.0, "lost": 0.2}]),
        node(package="latefuse_ros", executable="filter_node", name="full",
             remappings=[("estimate", "full")]),
        node(package="latefuse_ros", executable="filter_node", name="plain",
             parameters=[{"filter": "plain"}], remappings=[("estimate", "plain")]),
        launch_testing.actions.ReadyToTest(),
    ])


def true_pose(t):
    r = SPEED / TURN
    return r * math.sin(TURN * t), r * (1 - math.cos(TURN * t)), TURN * t


class TestNodes(unittest.TestCase):
    def test_full_filter_survives(self):
        rclpy.init()
        node = rclpy.create_node("checker")
        random.seed(1)
        odom = node.create_publisher(Odometry, "odom", rclpy.qos.qos_profile_sensor_data)
        fix = node.create_publisher(PoseWithCovarianceStamped, "fix_in", 50)
        start = [None]
        errors = {"full": [], "plain": []}

        def check(name):
            def callback(m):
                t = (Time.from_msg(m.header.stamp) - start[0]).nanoseconds * 1e-9
                x, y, _ = true_pose(t)
                if t > 5:
                    errors[name].append(math.hypot(m.pose.pose.position.x - x, m.pose.pose.position.y - y))
            return callback

        subs = [node.create_subscription(Odometry, n, check(n), 50) for n in errors]
        wait = time.time() + 15
        while time.time() < wait and (odom.get_subscription_count() < 2 or fix.get_subscription_count() < 1
                                      or any(node.count_publishers(n) < 1 for n in errors)):
            rclpy.spin_once(node, timeout_sec=0.1)
        start[0] = node.get_clock().now()
        count = [0]

        def step():
            now = node.get_clock().now()
            x, y, yaw = true_pose((now - start[0]).nanoseconds * 1e-9)
            o = Odometry()
            o.header.stamp = now.to_msg()
            o.child_frame_id = "base_link"
            o.twist.twist.linear.x = SPEED + random.gauss(0, 0.05)
            o.twist.twist.angular.z = TURN + random.gauss(0, 0.02)
            odom.publish(o)
            if count[0] % 5 == 0:
                p = PoseWithCovarianceStamped()
                p.header.stamp = now.to_msg()
                p.pose.pose.position.x = x + random.gauss(0, 0.1)
                p.pose.pose.position.y = y + random.gauss(0, 0.1)
                p.pose.pose.orientation.z, p.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                p.pose.covariance[0] = p.pose.covariance[7] = 0.01
                fix.publish(p)
            count[0] += 1

        timer = node.create_timer(0.02, step)
        end = time.time() + 20
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        rmse = {n: math.sqrt(sum(e * e for e in v) / max(len(v), 1)) for n, v in errors.items()}
        print("RMSE in metres:", rmse, "messages:", {n: len(v) for n, v in errors.items()})
        self.assertGreater(min(len(v) for v in errors.values()), 300)
        self.assertLess(rmse["full"], 0.2)
        self.assertGreater(rmse["plain"], 2 * rmse["full"])
        del subs, timer
        node.destroy_node()
        rclpy.shutdown()
