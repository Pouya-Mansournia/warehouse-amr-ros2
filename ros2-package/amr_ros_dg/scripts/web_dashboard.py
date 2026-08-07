#!/usr/bin/env python3
"""
Web control dashboard for amr_ros_dg: live camera feeds, ultrasonic ring radar, wheel
telemetry, and drive control (keyboard or on-screen D-pad, with adjustable speed limits)
in a single browser page - the same role as wasd_teleop.py, but visual and remote instead
of a terminal-only keyboard loop.

Plain Flask + HTTP polling, no websockets/socketio: the browser polls /api/state (~5Hz)
for telemetry/ultrasonic data, re-fetches /api/camera/<name> on an <img> tag (~5Hz,
motion-JPEG via repeated requests) for the two camera feeds, and POSTs /api/cmd at 10Hz
with the currently-held drive command - the same "keep resending the current command on a
timer so a stale buffer/timeout can't zero it out" approach used in wasd_teleop.py's
background-thread spin fix, just driven from the browser's setInterval instead of a ROS
timer directly. A watchdog zeroes the published velocity if the browser stops polling
(tab closed, network drop) for more than 0.5s, so a lost connection doesn't leave the
robot creeping indefinitely.

Usage:
    ros2 run amr_ros_dg web_dashboard.py
    # then open http://localhost:8080 in a browser (the WSL host's browser can reach this
    # directly; from Windows, use http://localhost:8080 too - WSL2 forwards it automatically)
"""

import io
import os
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from flask import Flask, Response, jsonify, request
from geometry_msgs.msg import TwistStamped
from PIL import Image as PILImage
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan

CMD_WATCHDOG_TIMEOUT = 0.5  # seconds - matches diff_drive_controller's cmd_vel_timeout
PUBLISH_RATE_HZ = 10.0
ULTRASONIC_COUNT = 12


def image_msg_to_jpeg(msg: Image) -> bytes:
    """Convert a raw sensor_msgs/Image (rgb8 or bgr8, as published by gz sim's camera
    sensor) to JPEG bytes for serving over HTTP."""
    arr = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
    if msg.encoding == "bgr8":
        arr = arr[:, :, ::-1]
    buf = io.BytesIO()
    PILImage.fromarray(arr, mode="RGB").save(buf, format="JPEG", quality=70)
    return buf.getvalue()


class WebDashboardNode(Node):
    def __init__(self):
        super().__init__("web_dashboard")

        self.lock = threading.Lock()
        self.left_wheel_vel = 0.0
        self.right_wheel_vel = 0.0
        self.ultrasonic_ranges = [-1.0] * ULTRASONIC_COUNT
        self.latest_jpeg = {"d435i": None, "floor": None}

        # target_* = what the dashboard is currently asking for (from held keys x its speed
        # sliders); actual_* = what's actually published, ramped toward target using
        # lin_accel/ang_accel (also dashboard-adjustable) instead of jumping instantly - a
        # server-side speed ramp independent of diff_drive_controller's own SpeedLimiter
        # (config/amr_ros_dg_controllers.yaml), which stays as a generous safety ceiling.
        self.target_linear = 0.0
        self.target_angular = 0.0
        self.actual_linear = 0.0
        self.actual_angular = 0.0
        self.lin_accel = 3.0
        self.ang_accel = 3.0
        self.last_cmd_time = 0.0

        self.cmd_pub = self.create_publisher(TwistStamped, "/diff_drive_controller/cmd_vel", 10)
        self.create_subscription(JointState, "/joint_states", self._on_joint_states, 10)
        self.create_subscription(Image, "/camera/d435i", self._on_d435i, 1)
        self.create_subscription(Image, "/camera/floor", self._on_floor, 1)
        for i in range(1, ULTRASONIC_COUNT + 1):
            self.create_subscription(
                LaserScan, f"/ultrasonic_{i}/scan", self._make_ultrasonic_cb(i - 1), 1
            )

        self.create_timer(1.0 / PUBLISH_RATE_HZ, self._publish_cmd)

    def _on_joint_states(self, msg: JointState):
        with self.lock:
            for name, vel in zip(msg.name, msg.velocity):
                if name == "left_wheel_joint":
                    self.left_wheel_vel = vel
                elif name == "right_wheel_joint":
                    self.right_wheel_vel = vel

    def _on_d435i(self, msg: Image):
        try:
            jpeg = image_msg_to_jpeg(msg)
        except Exception:
            return
        with self.lock:
            self.latest_jpeg["d435i"] = jpeg

    def _on_floor(self, msg: Image):
        try:
            jpeg = image_msg_to_jpeg(msg)
        except Exception:
            return
        with self.lock:
            self.latest_jpeg["floor"] = jpeg

    def _make_ultrasonic_cb(self, index: int):
        def cb(msg: LaserScan):
            r = msg.ranges[0] if msg.ranges else -1.0
            with self.lock:
                self.ultrasonic_ranges[index] = r
        return cb

    def set_cmd(self, linear: float, angular: float, lin_accel: float, ang_accel: float):
        with self.lock:
            self.target_linear = linear
            self.target_angular = angular
            # Clamp to sane bounds so a bad/garbage request from the page can't set a zero
            # or negative acceleration (which would freeze the ramp) or an absurdly large one.
            self.lin_accel = min(max(lin_accel, 0.05), 20.0)
            self.ang_accel = min(max(ang_accel, 0.05), 20.0)
            self.last_cmd_time = time.monotonic()

    def stop_now(self):
        """Immediate stop, bypassing the acceleration ramp entirely - used by the
        dashboard's Space/STOP button, which should never wait on a deceleration curve."""
        with self.lock:
            self.target_linear = 0.0
            self.target_angular = 0.0
            self.actual_linear = 0.0
            self.actual_angular = 0.0
            self.last_cmd_time = time.monotonic()

    @staticmethod
    def _ramp(current: float, target: float, max_step: float) -> float:
        delta = target - current
        if abs(delta) <= max_step:
            return target
        return current + max_step * (1.0 if delta > 0 else -1.0)

    def _publish_cmd(self):
        dt = 1.0 / PUBLISH_RATE_HZ
        with self.lock:
            stale = (time.monotonic() - self.last_cmd_time) > CMD_WATCHDOG_TIMEOUT
            target_linear = 0.0 if stale else self.target_linear
            target_angular = 0.0 if stale else self.target_angular
            self.actual_linear = self._ramp(self.actual_linear, target_linear, self.lin_accel * dt)
            self.actual_angular = self._ramp(self.actual_angular, target_angular, self.ang_accel * dt)
            linear, angular = self.actual_linear, self.actual_angular
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x = linear
        msg.twist.angular.z = angular
        self.cmd_pub.publish(msg)

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "left_wheel_vel": self.left_wheel_vel,
                "right_wheel_vel": self.right_wheel_vel,
                "ultrasonic": list(self.ultrasonic_ranges),
                "actual_linear": self.actual_linear,
                "actual_angular": self.actual_angular,
            }

    def get_jpeg(self, name: str):
        with self.lock:
            return self.latest_jpeg.get(name)


def build_flask_app(ros_node: WebDashboardNode) -> Flask:
    web_dir = os.path.join(get_package_share_directory("amr_ros_dg"), "web")
    with open(os.path.join(web_dir, "dashboard.html"), "r", encoding="utf-8") as f:
        dashboard_html = f.read()

    # 1x1 transparent-ish placeholder JPEG, served until the first real camera frame
    # arrives - keeps the <img> tag from showing a broken-image icon on first load.
    placeholder = io.BytesIO()
    PILImage.new("RGB", (640, 480), color=(15, 20, 26)).save(placeholder, format="JPEG")
    placeholder_jpeg = placeholder.getvalue()

    app = Flask(__name__)

    @app.route("/")
    def index():
        return Response(dashboard_html, mimetype="text/html")

    @app.route("/api/state")
    def api_state():
        return jsonify(ros_node.snapshot())

    @app.route("/api/camera/<name>")
    def api_camera(name):
        jpeg = ros_node.get_jpeg(name) if name in ("d435i", "floor") else None
        return Response(jpeg or placeholder_jpeg, mimetype="image/jpeg")

    @app.route("/api/cmd", methods=["POST"])
    def api_cmd():
        data = request.get_json(force=True, silent=True) or {}
        linear = float(data.get("linear", 0.0))
        angular = float(data.get("angular", 0.0))
        lin_accel = float(data.get("lin_accel", 3.0))
        ang_accel = float(data.get("ang_accel", 3.0))
        ros_node.set_cmd(linear, angular, lin_accel, ang_accel)
        return jsonify({"ok": True})

    @app.route("/api/stop", methods=["POST"])
    def api_stop():
        ros_node.stop_now()
        return jsonify({"ok": True})

    return app


def main():
    rclpy.init()
    node = WebDashboardNode()

    # rclpy spins on a background thread so Flask (handling HTTP requests on its own
    # threads) never blocks sensor callbacks or the cmd_vel publish timer - same reasoning
    # as the background-thread spin fix in wasd_teleop.py.
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    app = build_flask_app(node)
    port = int(os.environ.get("AMR_DASHBOARD_PORT", "8080"))
    node.get_logger().info(f"Web dashboard on http://0.0.0.0:{port}")
    try:
        app.run(host="0.0.0.0", port=port, threaded=True)
    finally:
        rclpy.shutdown()
        spin_thread.join(timeout=1.0)
        node.destroy_node()


if __name__ == "__main__":
    main()
