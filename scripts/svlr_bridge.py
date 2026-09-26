#!/usr/bin/env python3

import argparse
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from geometry_msgs.msg import Pose
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from svlr_msgs.msg import Action, Actions


class SVLRBridge(Node):
    def __init__(self):
        super().__init__("mc_svlr_bridge")

        self.lock = threading.Lock()
        self.end_action = False
        self.current_pose = None
        self.action_count = 0
        self.current_action = None

        self.actions_pub = self.create_publisher(
            Actions,
            "/actions_topic",
            10,
        )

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

    def end_action_callback(self, msg):
        with self.lock:
            self.end_action = bool(msg.data)

    def pose_callback(self, msg):
        with self.lock:
            self.current_pose = [
                float(msg.position.x),
                float(msg.position.y),
                float(msg.position.z),
                float(msg.orientation.x),
                float(msg.orientation.y),
                float(msg.orientation.z),
                float(msg.orientation.w),
            ]

    def publish_action(self, payload):
        pose = payload.get("pos_end_effector")

        if not isinstance(pose, list) or len(pose) != 7:
            raise ValueError(
                "pos_end_effector must be [x, y, z, qw, qx, qy, qz]"
            )

        action = Action()

        action.pose.position.x = float(pose[0])
        action.pose.position.y = float(pose[1])
        action.pose.position.z = float(pose[2])

        action.pose.orientation.w = float(pose[3])
        action.pose.orientation.x = float(pose[4])
        action.pose.orientation.y = float(pose[5])
        action.pose.orientation.z = float(pose[6])

        action.gripper_cmd.data = int(payload.get("gripper", 0))

        actions = Actions()
        actions.actions = [action]

        with self.lock:
            self.end_action = False
            self.current_action = payload
            self.action_count += 1

        self.actions_pub.publish(actions)


def make_handler(bridge, server):

    class Handler(BaseHTTPRequestHandler):
        def send_json(self, status, payload):
            body = json.dumps(payload).encode("utf-8")

            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def read_json(self):
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length)

            if not body:
                return {}

            return json.loads(body.decode("utf-8"))

        def do_GET(self):
            if self.path == "/robot_pose":
                with bridge.lock:
                    pose = bridge.current_pose
                self.send_json(200, {"pose": pose})

            elif self.path == "/end_action":
                with bridge.lock:
                    end_action = bridge.end_action
                self.send_json(200, {"end_action": end_action})

            elif self.path == "/status":
                with bridge.lock:
                    response = {
                        "mode": "mc_rtc",
                        "action_count": bridge.action_count,
                        "current_action": bridge.current_action,
                        "end_action": bridge.end_action,
                        "pose": bridge.current_pose,
                    }
                self.send_json(200, response)

            else:
                self.send_json(404, {"ok": False, "error": "not found"})

        def do_POST(self):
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

        def log_message(self, format_string, *args):
            print(
                "[HTTP] "
                + format_string % args
            )

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    args = parser.parse_args()

    rclpy.init()

    bridge = SVLRBridge()
    executor = SingleThreadedExecutor()
    executor.add_node(bridge)

    ros_thread = threading.Thread(
        target=executor.spin,
        daemon=True,
    )
    ros_thread.start()

    server = ThreadingHTTPServer((args.host, args.port), BaseHTTPRequestHandler)
    server.RequestHandlerClass = make_handler(bridge, server)

    print(f"SVLR bridge listening on http://{args.host}:{args.port}")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        executor.shutdown()
        bridge.destroy_node()
        rclpy.shutdown()
        ros_thread.join()


if __name__ == "__main__":
    main()
