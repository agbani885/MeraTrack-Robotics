"""ROS 2 adapter: fresh odometry -> Mera controller -> bounded velocity.

The control timer and trajectory use ROS time. A separate steady-clock watchdog
also stops commands when odometry disappears while the simulation clock pauses.
"""

import csv
import math
from pathlib import Path
import signal
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions

from .controller import ControllerConfig, compute_control
from .reference import ReferenceConfig, reference_at


CSV_FIELDS = [
    "t_s", "x_ref", "y_ref", "theta_ref", "v_ref", "omega_ref",
    "x", "y", "theta", "e1", "e2", "e3", "sigma1", "sigma2",
    "v", "omega", "raw_v", "raw_omega", "saturated", "status",
    "odom_age_s", "wall_elapsed_s", "ros_time_s", "epoch",
]


class MeraTrackingNode(Node):
    def __init__(self):
        super().__init__("mera_tracker")
        defaults = {
            "rho1": 0.055, "rho2": 0.35, "delta1": 0.10,
            "delta2": 3.0, "beta": 0.03, "v_limit": 0.18,
            "omega_limit": 1.2, "wheel_track": 0.160,
            "trajectory": "circle", "radius": 0.35, "angular_rate": 0.12,
            "origin_x": 0.0, "origin_y": 0.0, "heading": 0.0,
            "relative_to_initial_pose": True,
            "odom_topic": "odom", "cmd_vel_topic": "cmd_vel",
            "use_stamped_cmd_vel": False, "cmd_frame_id": "base_link",
            "period_s": 0.02, "odom_timeout_s": 0.5, "duration_s": 120.0,
            "output_dir": "output", "output_csv": "tracking.csv",
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value, ParameterDescriptor(read_only=True))
        self._params = {name: self.get_parameter(name).value for name in defaults}
        for name in ("period_s", "odom_timeout_s", "duration_s"):
            value = self._params[name]
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        self._controller = ControllerConfig(**{
            name: self._params[name]
            for name in (
                "rho1", "rho2", "delta1", "delta2", "beta",
                "v_limit", "omega_limit", "wheel_track",
            )
        })
        self._reference_values = {
            name: self._params[name]
            for name in (
                "trajectory", "radius", "angular_rate",
                "origin_x", "origin_y", "heading",
            )
        }
        # Validate even when the eventual reference origin depends on odometry.
        ReferenceConfig(**self._reference_values)
        self._wall_started = time.monotonic()
        self._pose = None
        self._received_wall = None
        self._odom_stamp_ns = None
        self._reference = None
        self._start_ns = None
        self._last_ros_ns = None
        self._epoch = 0
        self._status = None
        self.finished = False
        self._stopping = False
        self._csv_file = None
        self._csv_writer = None
        self._last_flush_wall = self._wall_started

        self._stamped = self._params["use_stamped_cmd_vel"]
        message_type = TwistStamped if self._stamped else Twist
        self._publisher = self.create_publisher(
            message_type, self._params["cmd_vel_topic"], 10
        )
        self._subscription = self.create_subscription(
            Odometry, self._params["odom_topic"], self._on_odom,
            qos_profile_sensor_data,
        )
        self._open_csv()
        self._timer = self.create_timer(self._params["period_s"], self._tick)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._watchdog = self.create_timer(
            min(0.1, self._params["odom_timeout_s"] / 2.0),
            self._watchdog_tick, clock=self._steady_clock,
        )
        self.get_logger().info(
            f"Waiting for fresh {self._params['odom_topic']} and a running ROS clock; "
            f"commands: {self._params['cmd_vel_topic']} ({message_type.__name__})."
        )

    def _open_csv(self):
        filename = self._params["output_csv"]
        if not filename:
            return
        candidate = Path(filename).expanduser()
        if not candidate.is_absolute():
            candidate = Path(self._params["output_dir"]).expanduser() / candidate
        candidate = candidate.resolve()
        candidate.parent.mkdir(parents=True, exist_ok=True)
        original = candidate
        number = 0
        while True:
            try:
                self._csv_file = candidate.open("x", newline="", encoding="utf-8")
                break
            except FileExistsError:
                number += 1
                candidate = original.with_name(
                    f"{original.stem}_{number:03d}{original.suffix}"
                )
        self._csv_writer = csv.DictWriter(self._csv_file, fieldnames=CSV_FIELDS)
        self._csv_writer.writeheader()
        self._csv_file.flush()
        self.get_logger().info(f"CSV: {candidate}")

    def _set_status(self, status, message, warning=False):
        if status != self._status:
            self._status = status
            log = self.get_logger().warning if warning else self.get_logger().info
            log(message)

    def _observe_clock(self, now_ns):
        if self._last_ros_ns is not None and now_ns < self._last_ros_ns:
            self._publish(0.0, 0.0)
            self._pose = None
            self._received_wall = None
            self._odom_stamp_ns = None
            self._start_ns = None
            self._reference = None
            self._epoch += 1
            self._set_status(
                "clock_reset", "ROS clock moved backwards; stopped and waiting for new odometry.",
                warning=True,
            )
        self._last_ros_ns = now_ns

    def _on_odom(self, message):
        now_ns = self.get_clock().now().nanoseconds
        self._observe_clock(now_ns)
        position = message.pose.pose.position
        q = message.pose.pose.orientation
        values = (position.x, position.y, q.x, q.y, q.z, q.w)
        norm_squared = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w
        if (
            not all(math.isfinite(value) for value in values)
            or not math.isfinite(norm_squared) or norm_squared < 1e-12
        ):
            self._pose = None
            self._received_wall = None
            self._publish(0.0, 0.0)
            self._set_status("invalid_odom", "Invalid odometry pose; stopped.", warning=True)
            return
        norm = math.sqrt(norm_squared)
        qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        theta = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        self._pose = (position.x, position.y, theta)
        self._received_wall = time.monotonic()
        stamp = message.header.stamp
        self._odom_stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec

    def _freshness(self, now_ns):
        if self._pose is None or self._received_wall is None:
            return False, None
        wall_age = time.monotonic() - self._received_wall
        if wall_age > self._params["odom_timeout_s"]:
            return False, wall_age
        # Zero timestamps are accepted at startup, but receipt must still be fresh.
        if self._odom_stamp_ns:
            ros_age = (now_ns - self._odom_stamp_ns) / 1e9
            if abs(ros_age) > self._params["odom_timeout_s"]:
                return False, max(wall_age, abs(ros_age))
            return True, max(wall_age, ros_age)
        return True, wall_age

    def _anchor_reference(self):
        values = dict(self._reference_values)
        if self._params["relative_to_initial_pose"]:
            x, y, theta = self._pose
            c, s = math.cos(theta), math.sin(theta)
            ox, oy = values["origin_x"], values["origin_y"]
            values["origin_x"] = x + c * ox - s * oy
            values["origin_y"] = y + s * ox + c * oy
            values["heading"] += theta
        self._reference = ReferenceConfig(**values)

    def _publish(self, v, omega, stamp_ns=None):
        if not rclpy.ok(context=self.context):
            return
        message = TwistStamped() if self._stamped else Twist()
        if self._stamped:
            if stamp_ns is None:
                message.header.stamp = self.get_clock().now().to_msg()
            else:
                message.header.stamp.sec = stamp_ns // 1_000_000_000
                message.header.stamp.nanosec = stamp_ns % 1_000_000_000
            message.header.frame_id = self._params["cmd_frame_id"]
            twist = message.twist
        else:
            twist = message
        twist.linear.x = float(v)
        twist.angular.z = float(omega)
        self._publisher.publish(message)

    def _write_row(self, now_ns, status, age=None, ref=None, result=None):
        if self._csv_writer is None or self._start_ns is None:
            return
        row = {
            "t_s": max(0.0, (now_ns - self._start_ns) / 1e9),
            "v": 0.0, "omega": 0.0, "status": status,
            "odom_age_s": "" if age is None else age,
            "wall_elapsed_s": time.monotonic() - self._wall_started,
            "ros_time_s": now_ns / 1e9, "epoch": self._epoch,
        }
        if self._pose is not None:
            row.update(zip(("x", "y", "theta"), self._pose))
        if ref is not None:
            row.update({
                "x_ref": ref.x, "y_ref": ref.y, "theta_ref": ref.theta,
                "v_ref": ref.v, "omega_ref": ref.omega,
            })
        if result is not None:
            for name in (
                "v", "omega", "raw_v", "raw_omega",
                "e1", "e2", "e3", "sigma1", "sigma2",
            ):
                row[name] = getattr(result, name)
            row["saturated"] = int(result.saturated)
        self._csv_writer.writerow(row)
        wall_now = time.monotonic()
        if wall_now - self._last_flush_wall >= 1.0:
            self._csv_file.flush()
            self._last_flush_wall = wall_now

    def _finish(self, now_ns):
        self._publish(0.0, 0.0, stamp_ns=now_ns)
        self._write_row(now_ns, "complete")
        self.finished = True
        self._timer.cancel()
        self._set_status("complete", "Experiment complete; zero command sent.")

    def _tick(self):
        if self._stopping or self.finished:
            self._publish(0.0, 0.0)
            return
        now_ns = self.get_clock().now().nanoseconds
        self._observe_clock(now_ns)
        if now_ns <= 0:
            self._publish(0.0, 0.0)
            self._set_status("waiting_clock", "Waiting for a nonzero ROS clock.")
            return
        if self._start_ns is not None and (now_ns - self._start_ns) / 1e9 >= self._params["duration_s"]:
            self._finish(now_ns)
            return
        fresh, age = self._freshness(now_ns)
        if not fresh:
            self._publish(0.0, 0.0)
            self._set_status(
                "stale_odom" if self._start_ns is not None else "waiting_odom",
                "Odometry missing, stale, or on a different clock; stopped.",
                warning=self._start_ns is not None,
            )
            self._write_row(now_ns, "stale_odom", age=age)
            return
        if self._start_ns is None:
            # DDS discovery may take seconds. Start the reference only once a
            # compatible command subscriber can receive its first sample.
            if self._publisher.get_subscription_count() == 0:
                self._publish(0.0, 0.0)
                self._set_status(
                    "waiting_command_subscriber",
                    "Waiting for a matched command subscriber; reference has not started.",
                )
                return
            self._anchor_reference()
            self._start_ns = now_ns
        t_s = (now_ns - self._start_ns) / 1e9
        ref = reference_at(t_s, self._reference)
        result = compute_control(self._pose, ref, self._controller)
        if not math.isfinite(result.v) or not math.isfinite(result.omega):
            raise RuntimeError("Controller returned a non-finite velocity")
        self._publish(result.v, result.omega, stamp_ns=now_ns)
        self._write_row(now_ns, "tracking", age=age, ref=ref, result=result)
        self._set_status("tracking", "Tracking reference trajectory.")

    def _watchdog_tick(self):
        if self._stopping or self.finished:
            return
        now_ns = self.get_clock().now().nanoseconds
        self._observe_clock(now_ns)
        fresh, age = self._freshness(now_ns)
        if not fresh or now_ns <= 0:
            self._publish(0.0, 0.0)
            if self._start_ns is not None:
                self._set_status("stale_odom", "Odometry watchdog stopped commands.", warning=True)
                self._write_row(now_ns, "stale_odom", age=age)

    def stop(self):
        """Send a stop while the context is alive, then flush the experiment file."""
        self._stopping = True
        self._timer.cancel()
        self._watchdog.cancel()
        try:
            self._publish(0.0, 0.0)
        finally:
            if self._csv_file is not None:
                try:
                    self._csv_file.flush()
                finally:
                    self._csv_file.close()
                    self._csv_file = None
                    self._csv_writer = None


def main(args=None):
    # Own signal handling so Ctrl+C sends zero before rclpy closes its publishers.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stop_requested = False
    previous_handlers = {}

    def request_stop(_signum, _frame):
        nonlocal stop_requested
        stop_requested = True

    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous_handlers[signum] = signal.signal(signum, request_stop)
        node = MeraTrackingNode()
        while rclpy.ok() and not node.finished and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                try:
                    node.stop()
                    # Let middleware transmit the stop before removing the publisher.
                    if rclpy.ok():
                        rclpy.spin_once(node, timeout_sec=0.05)
                finally:
                    node.destroy_node()
        finally:
            for signum, handler in previous_handlers.items():
                signal.signal(signum, handler)
            if rclpy.ok():
                rclpy.shutdown()
