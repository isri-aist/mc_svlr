#!/usr/bin/env python3

from __future__ import annotations

import argparse
import json
import queue
import signal
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool, Int16

from svlr_msgs.msg import Action, Actions

PROJECT_DIR = Path(__file__).resolve().parents[1]
GRIPPER_DIR = PROJECT_DIR / "svlr_tools" / "svlr_private" / "webserver" / "pixi_ur_rtde"
sys.path.insert(0, str(GRIPPER_DIR))

from gripper_class import RobotiqGripper  # noqa: E402


class SVLRBridge(Node):
    def __init__(
        self,
        robot_ip: str,
        gripper_port: int,
        gripper_speed: int,
        gripper_force: int,
        enable_gripper: bool,
    ):
        super().__init__("mc_svlr_bridge")

        self.lock = threading.Lock()
        self.end_action = False
        self.current_pose: list[float] | None = None
        self.action_count = 0
        self.current_action: dict[str, Any] | None = None

        self.actions_pub = self.create_publisher(Actions, "/actions_topic", 10)
        self.end_action_sub = self.create_subscription(
            Bool,
            "/end_of_actions",
            self.end_action_callback,
            10,
        )
        self.pose_sub = self.create_subscription(
            Pose,
            "/current_pose",
            self.pose_callback,
            10,
        )

        self.gripper: RobotiqGripper | None = None
        self.gripper_speed = max(0, min(255, int(gripper_speed)))
        self.gripper_force = max(0, min(255, int(gripper_force)))
        self.gripper_queue: queue.Queue[int | None] = queue.Queue(maxsize=1)
        self.gripper_thread: threading.Thread | None = None

        if enable_gripper:
            self.gripper = RobotiqGripper()
            self.gripper.connect(robot_ip, int(gripper_port))
            # Do not auto-calibrate here because that causes full open/close motion.
            self.gripper.activate(auto_calibrate=False)
            self.gripper_thread = threading.Thread(
                target=self.gripper_worker,
                name="svlr-gripper-worker",
                daemon=True,
            )
            self.gripper_thread.start()
            self.gripper_sub = self.create_subscription(
                Int16,
                "/ur_controller/gripperCmd",
                self.gripper_callback,
                10,
            )
            print(
                "[bridge] Robotiq connected "
                f"to {robot_ip}:{gripper_port}; "
                f"speed={self.gripper_speed} force={self.gripper_force}"
            )
        else:
            print("[bridge] Robotiq support disabled")

        self.batch_done_pub = self.create_publisher(
            Bool,
            "/svlr/batch_done",
            10,
        )
        self.batch_idle_timeout = 1.0
        self.batch_timer = None

    def cancel_batch_timer(self):
        with self.lock:
            timer = self.batch_timer
            self.batch_timer = None

        if timer is not None:
            timer.cancel()

    def arm_batch_timer(self):
        self.cancel_batch_timer()

        timer = threading.Timer(
            self.batch_idle_timeout,
            self.publish_batch_done,
        )
        timer.daemon = True

        with self.lock:
            self.batch_timer = timer

        timer.start()

    def publish_batch_done(self):
        msg = Bool()
        msg.data = True
        self.batch_done_pub.publish(msg)

        with self.lock:
            self.batch_timer = None

        print("[bridge] No next action received; batch complete")

    def end_action_callback(self, msg):
        with self.lock:
            self.end_action = bool(msg.data)

        if msg.data:
            self.arm_batch_timer()

    def pose_callback(self, msg: Pose) -> None:
        with self.lock:
            # HTTP /robot_pose convention: [x, y, z, qx, qy, qz, qw]
            self.current_pose = [
                float(msg.position.x),
                float(msg.position.y),
                float(msg.position.z),
                float(msg.orientation.x),
                float(msg.orientation.y),
                float(msg.orientation.z),
                float(msg.orientation.w),
            ]

    def gripper_callback(self, msg: Int16) -> None:
        position = max(0, min(255, int(msg.data)))

        # Keep only the newest pending command so the ROS executor never blocks
        # on physical gripper I/O.
        try:
            self.gripper_queue.put_nowait(position)
        except queue.Full:
            try:
                self.gripper_queue.get_nowait()
            except queue.Empty:
                pass
            self.gripper_queue.put_nowait(position)

    def gripper_worker(self) -> None:
        assert self.gripper is not None

        while True:
            position = self.gripper_queue.get()
            if position is None:
                return

            try:
                final_position, status = self.gripper.move_and_wait_for_pos(
                    position,
                    self.gripper_speed,
                    self.gripper_force,
                )
                print(
                    f"[bridge] gripper requested={position} "
                    f"final={final_position} status={status}"
                )
            except Exception as exc:
                print(f"[bridge] gripper command failed: {type(exc).__name__}: {exc}")

    def publish_action(self, payload: dict[str, Any]) -> None:
        print(f"[bridge] action payload={payload!r}")
        self.cancel_batch_timer()

        action = Action()
        pose = payload.get("pos_end_effector")

        with self.lock:
            current_pose = (
                list(self.current_pose) if self.current_pose is not None else None
            )

        if current_pose is None:
            raise ValueError("Cannot execute action before /current_pose is received")

        if pose is None:
            # Gripper-only action: preserve the complete current pose.
            # current_pose: [x, y, z, qx, qy, qz, qw]
            action.pose.position.x = float(current_pose[0])
            action.pose.position.y = float(current_pose[1])
            action.pose.position.z = float(current_pose[2])

        else:
            if not isinstance(pose, list) or len(pose) != 7:
                raise ValueError("pos_end_effector must be [x, y, z, qw, qx, qy, qz]")

            # Position comes from SVLR.
            action.pose.position.x = float(pose[0])
            action.pose.position.y = float(pose[1])
            action.pose.position.z = float(pose[2])

        # Temporarily preserve the current orientation for every action.
        action.pose.orientation.x = float(current_pose[3])
        action.pose.orientation.y = float(current_pose[4])
        action.pose.orientation.z = float(current_pose[5])
        action.pose.orientation.w = float(current_pose[6])

        # SVLR sends gripper opening in metres: 0.08=open, 0.0=closed.
        # svlr_msgs carries the converted raw Robotiq position: 0=open, 255=closed.
        if "gripper" in payload:
            opening_m = float(payload["gripper"])
            ratio = max(0.0, min(1.0, opening_m / 0.08))
            action.gripper_cmd.data = round(255 * (1.0 - ratio))
        else:
            action.gripper_cmd.data = -1

        actions = Actions()
        actions.actions = [action]

        with self.lock:
            self.end_action = False
            self.current_action = dict(payload)
            self.action_count += 1

        self.actions_pub.publish(actions)

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            return {
                "mode": "mc_rtc",
                "action_count": self.action_count,
                "current_action": self.current_action,
                "end_action": self.end_action,
                "pose": self.current_pose,
            }

    def gripper_state(self) -> dict[str, Any] | None:
        """Live Robotiq state, or None when the gripper is disabled or unreadable.

        object_status is the OBJ register: 0 moving, 1/2 stopped on an object,
        3 at the requested position with nothing in between. A fully closed
        gripper that reports 3 has grasped nothing. Reads share the gripper
        socket with gripper_worker; RobotiqGripper serialises each command.
        """
        if self.gripper is None:
            return None
        try:
            # No public accessor for OBJ in the vendored gripper class.
            object_status = self.gripper._get_var(RobotiqGripper.OBJ)
            return {
                "position": self.gripper.get_current_position(),
                "closed_position": self.gripper.get_closed_position(),
                "object_status": object_status,
            }
        except Exception as exc:
            print(f"[bridge] gripper read failed: {type(exc).__name__}: {exc}")
            return None

    def close(self) -> None:
        if self.gripper_thread is not None:
            self.gripper_queue.put(None)
            self.gripper_thread.join(timeout=3.0)

        if self.gripper is not None:
            try:
                self.gripper.disconnect()
            except Exception as exc:
                print(
                    f"[bridge] gripper disconnect failed: {type(exc).__name__}: {exc}"
                )


def make_handler(bridge: SVLRBridge, server: ThreadingHTTPServer):
    class Handler(BaseHTTPRequestHandler):
        def send_json(self, status: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def read_json(self) -> dict[str, Any]:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)
            if not body:
                return {}
            payload = json.loads(body.decode("utf-8"))
            if not isinstance(payload, dict):
                raise ValueError("HTTP JSON payload must be an object")
            return payload

        def do_GET(self) -> None:
            if self.path == "/robot_pose":
                self.send_json(200, {"pose": bridge.snapshot()["pose"]})
            elif self.path == "/end_action":
                self.send_json(
                    200,
                    {"end_action": bridge.snapshot()["end_action"]},
                )
            elif self.path == "/status":
                self.send_json(200, bridge.snapshot())
            elif self.path == "/gripper":
                state = bridge.gripper_state()
                if state is None:
                    self.send_json(503, {"ok": False, "error": "gripper unavailable"})
                else:
                    self.send_json(200, state)
            else:
                self.send_json(404, {"ok": False, "error": "not found"})

        def do_POST(self) -> None:
            payload: dict[str, Any] = {}
            try:
                payload = self.read_json()

                if self.path == "/send_action":
                    bridge.publish_action(payload)
                    self.send_json(200, {"ok": True})
                elif self.path == "/reset_end_action":
                    with bridge.lock:
                        bridge.end_action = False
                    self.send_json(200, {"ok": True})
                elif self.path == "/stop":
                    self.send_json(200, {"ok": True})
                    threading.Thread(
                        target=server.shutdown,
                        daemon=True,
                    ).start()
                else:
                    self.send_json(404, {"ok": False, "error": "not found"})
            except Exception as exc:
                print(f"[bridge] rejected payload: {payload!r}")
                print(f"[bridge] error: {type(exc).__name__}: {exc}")
                self.send_json(
                    400,
                    {
                        "ok": False,
                        "error": f"{type(exc).__name__}: {exc}",
                        "payload": payload,
                    },
                )

        def log_message(self, format_string: str, *args: Any) -> None:
            # print("[HTTP] " + format_string % args)
            pass

    return Handler


def main() -> None:
    parser = argparse.ArgumentParser(description="SVLR HTTP-to-ROS bridge")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    parser.add_argument("--robot-ip", required=True)
    parser.add_argument("--gripper-port", type=int, default=63352)
    parser.add_argument("--gripper-speed", type=int, default=255)
    parser.add_argument("--gripper-force", type=int, default=64)
    parser.add_argument("--no-gripper", action="store_true")
    args = parser.parse_args()

    rclpy.init()
    bridge = SVLRBridge(
        robot_ip=args.robot_ip,
        gripper_port=args.gripper_port,
        gripper_speed=args.gripper_speed,
        gripper_force=args.gripper_force,
        enable_gripper=not args.no_gripper,
    )

    executor = SingleThreadedExecutor()
    executor.add_node(bridge)
    ros_thread = threading.Thread(
        target=executor.spin,
        name="svlr-ros-executor",
        daemon=True,
    )
    ros_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), BaseHTTPRequestHandler)
    server.RequestHandlerClass = make_handler(bridge, server)

    def request_shutdown(_signum=None, _frame=None) -> None:
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)

    print(f"SVLR bridge listening on http://{args.host}:{args.port}")

    try:
        server.serve_forever()
    finally:
        server.server_close()
        executor.shutdown()
        bridge.close()
        bridge.destroy_node()
        rclpy.shutdown()
        ros_thread.join(timeout=3.0)


if __name__ == "__main__":
    main()
