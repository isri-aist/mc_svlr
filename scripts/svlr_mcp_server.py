#!/usr/bin/env python3
"""MCP server: lets an MCP client run commands on the robot, one at a time.

Each command goes to the controller as a goal of the ExecuteCommand ROS 2 action. Start it with scripts/mcp_server.sh.
"""

from __future__ import annotations

import asyncio
import contextlib
import threading
import time

import rclpy
from mcp.server.mcpserver import MCPServer
from mcp.server.mcpserver.exceptions import ToolError
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

from svlr_msgs.action import ExecuteCommand

HOST = "127.0.0.1"
PORT = 8001

# Time to find the controller on the ROS 2 network, in seconds
DISCOVERY_TIMEOUT = 3.0
# Must stay longer than the controller's own time limit for a command (30 s by default), in seconds
COMMAND_TIMEOUT = 40.0
POLL_PERIOD = 0.02

SUCCESSFUL_OUTCOMES = (ExecuteCommand.Result.REACHED, ExecuteCommand.Result.SENT)


class CommandClient:
    """Sends commands to the controller.

    The MCP tools run in an asyncio event loop, which must never block. A ROS 2 node only receives messages while an
    executor spins it, and spinning blocks, so that happens in a second thread. The tools watch the futures that the
    executor completes.
    """

    def __init__(self, node: Node):
        self._action_client = ActionClient(
            node, ExecuteCommand, "/svlr/execute_command"
        )

    async def run(self, goal: ExecuteCommand.Goal) -> str:
        """Run a command until it ends. Returns its outcome, or raises a ToolError with the outcome and the reason."""
        if not await self._find_controller():
            raise ToolError("rejected: the controller is not running")

        deadline = time.monotonic() + COMMAND_TIMEOUT
        goal_handle = await self._wait(
            self._action_client.send_goal_async(goal), deadline
        )
        # The controller accepts every goal, and rejects a command through its result
        if not goal_handle.accepted:
            raise ToolError("rejected: the controller refused the goal")
        response = await self._wait(goal_handle.get_result_async(), deadline)

        result = response.result
        if result.outcome not in SUCCESSFUL_OUTCOMES:
            raise ToolError(f"{result.outcome}: {result.reason}")
        return result.outcome

    async def _find_controller(self) -> bool:
        deadline = time.monotonic() + DISCOVERY_TIMEOUT
        while not self._action_client.server_is_ready():
            if time.monotonic() > deadline:
                return False
            await asyncio.sleep(POLL_PERIOD)
        return True

    async def _wait(self, future: Future, deadline: float):
        """Wait for an answer from the controller, unless it stops or takes too long."""
        while not future.done():
            if not self._action_client.server_is_ready():
                raise ToolError("unknown: the controller stopped during the command")
            if time.monotonic() > deadline:
                raise ToolError(
                    f"unknown: no result from the controller after {COMMAND_TIMEOUT:.0f} s, the robot may still be moving"
                )
            await asyncio.sleep(POLL_PERIOD)
        return future.result()


def create_server(commands: CommandClient) -> MCPServer:
    server = MCPServer("mc_svlr")

    @server.tool()
    async def move_to(x: float, y: float, z: float) -> str:
        """Move the robot's flange to a position, in metres in the robot base frame, keeping its current orientation.

        The position is the flange's, not the fingertips': z is the flange height, and the fingertips are about 0.22 m
        beyond the flange. With the gripper pointing down, add 0.22 m to the height the fingertips must reach.

        Returns "reached" once the flange has arrived. Fails with the outcome and the reason otherwise.
        """
        goal = ExecuteCommand.Goal()
        goal.position.x = x
        goal.position.y = y
        goal.position.z = z
        return await commands.run(goal)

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
            create_server(CommandClient(node)).run(
                "streamable-http", host=HOST, port=PORT
            )
    finally:
        executor.shutdown()
        ros_thread.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
