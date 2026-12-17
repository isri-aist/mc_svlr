#!/usr/bin/env python3
"""MCP server: lets an MCP client run commands on the robot, one at a time.

Each command goes to the controller as a goal of the ExecuteCommand ROS 2 action. Start it with scripts/mcp_server.sh.
"""

from __future__ import annotations

import asyncio
import contextlib
import threading
import time
from collections.abc import Callable
from typing import TypedDict

import rclpy
from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

from svlr_msgs.action import ExecuteCommand
from svlr_msgs.srv import GetState

HOST = "127.0.0.1"
PORT = 8001

# Time to find the controller on the ROS 2 network, in seconds
DISCOVERY_TIMEOUT = 3.0
# Must stay longer than the controller's own time limit for a command (30 s by default), in seconds
COMMAND_TIMEOUT = 40.0
# The controller answers get_state at once, in seconds
STATE_TIMEOUT = 3.0
POLL_PERIOD = 0.02

SUCCESSFUL_OUTCOMES = (ExecuteCommand.Result.REACHED, ExecuteCommand.Result.SENT)


class Position(TypedDict):
    x: float
    y: float
    z: float


class RobotState(TypedDict):
    position: Position
    state: str


class ControllerClient:
    """Sends commands to the controller and asks for its state.

    The MCP tools run in an asyncio event loop, which must never block. A ROS 2 node only receives messages while an
    executor spins it, and spinning blocks, so that happens in a second thread. The tools watch the futures that the
    executor completes.
    """

    def __init__(self, node: Node):
        self._action_client = ActionClient(
            node, ExecuteCommand, "/svlr/execute_command"
        )
        self._state_client = node.create_client(GetState, "/svlr/get_state")

    async def run(self, goal: ExecuteCommand.Goal) -> str:
        """Run a command until it ends. Returns its outcome, or raises a ToolError with the outcome and the reason."""
        is_ready = self._action_client.server_is_ready
        await self._find_controller(is_ready)

        deadline = time.monotonic() + COMMAND_TIMEOUT
        timeout_error = f"unknown: no result from the controller after {COMMAND_TIMEOUT:.0f} s, the robot may still be moving"
        goal_handle = await self._wait(
            self._action_client.send_goal_async(goal), is_ready, deadline, timeout_error
        )
        # The controller accepts every goal, and rejects a command through its result
        if not goal_handle.accepted:
            raise ToolError("rejected: the controller refused the goal")
        response = await self._wait(
            goal_handle.get_result_async(), is_ready, deadline, timeout_error
        )

        result = response.result
        if result.outcome not in SUCCESSFUL_OUTCOMES:
            raise ToolError(f"{result.outcome}: {result.reason}")
        return result.outcome

    async def get_state(self) -> RobotState:
        """The flange position and what the robot is doing. Raises a ToolError if the controller doesn't answer."""
        is_ready = self._state_client.service_is_ready
        await self._find_controller(is_ready)

        deadline = time.monotonic() + STATE_TIMEOUT
        response = await self._wait(
            self._state_client.call_async(GetState.Request()),
            is_ready,
            deadline,
            f"unknown: no state from the controller after {STATE_TIMEOUT:.0f} s",
        )
        position = response.position
        return {
            "position": {"x": position.x, "y": position.y, "z": position.z},
            "state": response.state,
        }

    @staticmethod
    async def _find_controller(is_ready: Callable[[], bool]) -> None:
        """Wait for the controller to appear on the ROS 2 network, or raise a ToolError."""
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while not is_ready():
            if time.monotonic() > deadline:
                raise ToolError("rejected: the controller is not running")
            await asyncio.sleep(POLL_PERIOD)

    @staticmethod
    async def _wait(
        future: Future,
        is_ready: Callable[[], bool],
        deadline: float,
        timeout_error: str,
    ):
        """Wait for an answer from the controller, unless it stops or takes too long."""
        while not future.done():
            if not is_ready():
                raise ToolError("unknown: the controller stopped during the command")
            if time.monotonic() > deadline:
                raise ToolError(timeout_error)
            await asyncio.sleep(POLL_PERIOD)
        return future.result()


def create_server(controller: ControllerClient) -> MCPServer:
    server = MCPServer("mc_svlr")

    @server.tool()
    async def move_to(x: float, y: float, z: float) -> str:
        """Move the robot's flange to a position, in metres in the robot base frame, keeping its current orientation.

        The position is the flange's, not the fingertips': z is the flange height, and the fingertips are about 0.22 m
        beyond the flange. With the gripper pointing down, add 0.22 m to the height the fingertips must reach.

        Returns "reached" once the flange has arrived. Fails with the outcome and the reason otherwise, for example
        when the robot is not ready (see get_state) or the position is outside the motion bounds. The reason gives the
        bounds.
        """
        goal = ExecuteCommand.Goal()
        goal.position.x = x
        goal.position.y = y
        goal.position.z = z
        return await controller.run(goal)

    @server.tool()
    async def get_state() -> RobotState:
        """Where the robot's flange is and what the robot is doing. Works at any time.

        position: the flange position, in metres in the robot base frame (the frame move_to uses).
        state: "waiting_for_start" (a human must press the start button before any command), "ready" (accepts a
        command), "moving" (a command is running) or "homing" (the robot is going home; retry once it is ready).
        """
        return await controller.get_state()

    return server


def main() -> None:
    # The HTTP server handles Ctrl+C; without this option rclpy would also install its own handler
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("mc_svlr_mcp_server")
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    ros_thread = threading.Thread(target=executor.spin)
    ros_thread.start()

    # Ctrl+C stops the HTTP server, which then raises KeyboardInterrupt
    try:
        with contextlib.suppress(KeyboardInterrupt):
            create_server(ControllerClient(node)).run(
                "streamable-http", host=HOST, port=PORT
            )
    finally:
        executor.shutdown()
        ros_thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
