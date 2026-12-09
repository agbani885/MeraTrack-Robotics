"""Exercise the real node callbacks with ROS message/transport stubs.

These checks reproduce delayed DDS matching; they do not simulate middleware
delivery or replace a Gazebo run.
"""

import copy
import csv
import importlib.util
import io
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from mera_burger.controller import ControllerConfig


class TwistStub:
    def __init__(self):
        self.linear = SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class TwistStampedStub:
    def __init__(self):
        self.header = SimpleNamespace(
            stamp=SimpleNamespace(sec=0, nanosec=0), frame_id="")
        self.twist = TwistStub()


class ClockStub:
    def __init__(self, now_ns):
        self.now_ns = now_ns
        self.advance_per_read_ns = 0

    def now(self):
        now_ns = self.now_ns
        self.now_ns += self.advance_per_read_ns
        return SimpleNamespace(
            nanoseconds=now_ns,
            to_msg=lambda: SimpleNamespace(
                sec=now_ns // 1_000_000_000, nanosec=now_ns % 1_000_000_000),
        )


class PublisherStub:
    def __init__(self, matched_count):
        self.matched_count = matched_count
        self.messages = []

    def get_subscription_count(self):
        return self.matched_count

    def publish(self, message):
        self.messages.append(copy.deepcopy(message))


class NodeStub:
    def get_clock(self):
        return self.clock

    def get_logger(self):
        return self.logger


def load_tracking_with_stubs():
    def module(name, **attributes):
        result = ModuleType(name)
        result.__dict__.update(attributes)
        return result

    stubs = {
        "rclpy": module("rclpy", ok=lambda **_kwargs: True),
        "geometry_msgs": module("geometry_msgs"),
        "geometry_msgs.msg": module("geometry_msgs.msg", Twist=TwistStub, TwistStamped=TwistStampedStub),
        "nav_msgs": module("nav_msgs"),
        "nav_msgs.msg": module("nav_msgs.msg", Odometry=object),
        "rcl_interfaces": module("rcl_interfaces"),
        "rcl_interfaces.msg": module("rcl_interfaces.msg", ParameterDescriptor=object),
        "rclpy.clock": module("rclpy.clock", Clock=object, ClockType=SimpleNamespace(STEADY_TIME=1)),
        "rclpy.executors": module("rclpy.executors", ExternalShutdownException=type("ShutdownStub", (Exception,), {})),
        "rclpy.node": module("rclpy.node", Node=NodeStub),
        "rclpy.qos": module("rclpy.qos", qos_profile_sensor_data=object()),
        "rclpy.signals": module("rclpy.signals", SignalHandlerOptions=SimpleNamespace(NO=0)),
    }
    path = Path(__file__).resolve().parents[1] / "mera_burger" / "tracking_node.py"
    spec = importlib.util.spec_from_file_location("mera_burger._tracking_startup_stub_test", path)
    adapter = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, stubs):
        spec.loader.exec_module(adapter)
    return adapter


class TrackingStartupTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.adapter = load_tracking_with_stubs()

    def make_node(self, stamped=True, matched_count=0):
        node = self.adapter.MeraTrackingNode.__new__(self.adapter.MeraTrackingNode)
        node.context = object()
        node.clock = ClockStub(15_018_840_000_000)
        node.logger = Mock()
        node._params = {
            "odom_timeout_s": 0.5, "duration_s": 120.0,
            "relative_to_initial_pose": True, "cmd_frame_id": "base_link",
        }
        node._controller = ControllerConfig()
        node._reference_values = {
            "trajectory": "lemniscate", "radius": 0.35, "angular_rate": 0.12,
            "origin_x": 0.0, "origin_y": 0.0, "heading": 0.0,
        }
        node._pose = (0.0, 0.0, 0.0)
        node._wall_started = 1.0
        node._received_wall = 1.0
        node._odom_stamp_ns = node.clock.now_ns
        node._reference = None
        node._start_ns = None
        node._last_ros_ns = None
        node._epoch = 0
        node._status = None
        node._stopping = False
        node.finished = False
        node._stamped = stamped
        node._publisher = PublisherStub(matched_count)
        node._timer = Mock()
        node._watchdog = Mock()
        node._csv_file = io.StringIO(newline="")
        node._csv_writer = csv.DictWriter(node._csv_file, fieldnames=self.adapter.CSV_FIELDS)
        node._csv_writer.writeheader()
        node._last_flush_wall = 1.0
        node._anchor_reference = Mock(wraps=node._anchor_reference)
        return node

    def tick(self, node, ros_ns, wall_time=1.0, fresh=True):
        node.clock.now_ns = ros_ns
        if fresh:
            node._received_wall = wall_time
            node._odom_stamp_ns = ros_ns
        with patch.object(self.adapter.time, "monotonic", return_value=wall_time):
            node._tick()

    def rows(self, node):
        return list(csv.DictReader(io.StringIO(node._csv_file.getvalue())))

    def velocity(self, message):
        twist = message.twist if hasattr(message, "twist") else message
        return twist.linear.x, twist.angular.z

    def test_234_second_discovery_delay_does_not_consume_reference_time(self):
        node = self.make_node()
        initial_ns = node.clock.now_ns
        for tick in range(117):
            self.tick(node, initial_ns + tick * 20_000_000, wall_time=1.0 + tick * 0.02)
        self.assertIsNone(node._start_ns)
        self.assertIsNone(node._reference)
        node._anchor_reference.assert_not_called()
        self.assertEqual(node._status, "waiting_command_subscriber")
        self.assertEqual(self.rows(node), [])
        self.assertTrue(all(self.velocity(message) == (0.0, 0.0) for message in node._publisher.messages))

        node._publisher.matched_count = 1
        node._pose = (0.8, -0.2, 0.1)
        match_ns = initial_ns + 2_340_000_000
        self.tick(node, match_ns, wall_time=3.34)
        self.assertEqual(node._start_ns, match_ns)
        node._anchor_reference.assert_called_once()
        rows = self.rows(node)
        self.assertEqual(len(rows), 1)
        self.assertEqual(float(rows[0]["t_s"]), 0.0)
        self.assertEqual(float(rows[0]["ros_time_s"]), match_ns / 1e9)
        self.assertAlmostEqual(float(rows[0]["x_ref"]), 0.8)
        self.assertAlmostEqual(float(rows[0]["y_ref"]), -0.2)
        message = node._publisher.messages[-1]
        self.assertNotEqual(self.velocity(message), (0.0, 0.0))
        self.assertEqual(message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec, match_ns)

    def test_existing_connection_starts_immediately_for_both_message_types(self):
        for stamped in (False, True):
            with self.subTest(stamped=stamped):
                node = self.make_node(stamped=stamped, matched_count=1)
                now_ns = node.clock.now_ns
                self.tick(node, now_ns)
                self.assertEqual(node._start_ns, now_ns)
                self.assertEqual(float(self.rows(node)[0]["t_s"]), 0.0)
                self.assertNotEqual(self.velocity(node._publisher.messages[0]), (0.0, 0.0))

    def test_stamp_uses_the_recorded_tick_even_if_clock_changes_between_reads(self):
        node = self.make_node(matched_count=1)
        now_ns = node.clock.now_ns
        node.clock.advance_per_read_ns = 1_000_000
        self.tick(node, now_ns)
        message = node._publisher.messages[0]
        self.assertEqual(message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec, node._start_ns)

    def test_established_start_is_not_reanchored_by_later_unmatching(self):
        node = self.make_node(matched_count=1)
        start_ns = node.clock.now_ns
        self.tick(node, start_ns)
        original_reference = node._reference
        node._publisher.matched_count = 0
        self.tick(node, start_ns + 2_340_000_000, wall_time=3.34)
        node._publisher.matched_count = 1
        self.tick(node, start_ns + 2_360_000_000, wall_time=3.36)
        self.assertEqual(node._start_ns, start_ns)
        self.assertIs(node._reference, original_reference)
        node._anchor_reference.assert_called_once()
        self.assertEqual([float(row["t_s"]) for row in self.rows(node)], [0.0, 2.34, 2.36])

    def test_completion_zero_uses_the_same_timestamp_as_its_csv_row(self):
        node = self.make_node(matched_count=1)
        start_ns = node.clock.now_ns
        self.tick(node, start_ns)
        node.clock.advance_per_read_ns = 1_000_000
        finish_ns = start_ns + 120_000_000_000
        self.tick(node, finish_ns, wall_time=121.0)
        self.assertTrue(node.finished)
        message = node._publisher.messages[-1]
        self.assertEqual(self.velocity(message), (0.0, 0.0))
        stamp_ns = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        self.assertEqual(stamp_ns, finish_ns)
        row = self.rows(node)[-1]
        self.assertEqual(row["status"], "complete")
        self.assertEqual(float(row["t_s"]), 120.0)
        self.assertEqual(float(row["ros_time_s"]), stamp_ns / 1e9)

    def test_stale_odometry_still_blocks_start_with_subscriber(self):
        node = self.make_node(matched_count=1)
        self.tick(node, node.clock.now_ns, wall_time=2.0, fresh=False)
        self.assertIsNone(node._start_ns)
        self.assertEqual(self.rows(node), [])
        self.assertEqual(self.velocity(node._publisher.messages[-1]), (0.0, 0.0))

    def test_clock_reset_clears_start_and_waits_for_match_again(self):
        node = self.make_node(matched_count=1)
        start_ns = node.clock.now_ns
        self.tick(node, start_ns)
        node._publisher.matched_count = 0
        self.tick(node, start_ns - 1_000_000_000)
        self.assertEqual(node._epoch, 1)
        self.assertIsNone(node._start_ns)
        self.assertEqual(self.velocity(node._publisher.messages[-1]), (0.0, 0.0))
        # Clock reset invalidates the previous odometry. A new sample cannot
        # restart a reference until DDS has matched a command subscriber again.
        node._pose = (0.0, 0.0, 0.0)
        self.tick(node, start_ns - 980_000_000)
        self.assertEqual(node._status, "waiting_command_subscriber")
        self.assertIsNone(node._start_ns)


if __name__ == "__main__":
    unittest.main()
