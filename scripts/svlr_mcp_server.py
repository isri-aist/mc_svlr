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
from rclpy.action.client import ClientGoalHandle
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
# Must stay longer than the controller's own time limit for a command (command_timeout in its configuration, 30 s by
# default), so that the controller's result arrives first, in seconds
COMMAND_TIMEOUT = 40.0
# Time for end_batch to bring the robot home, in seconds. The controller has no time limit for homing.
END_BATCH_TIMEOUT = 60.0
# The controller ends a command within one control iteration of a cancel request, in seconds
STOP_TIMEOUT = 3.0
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
        # Goals sent by run() that have not ended yet: the futures of their goal handles
        self._running: list[Future] = []

    async def run(
        self,
        goal: ExecuteCommand.Goal,
        timeout: float = COMMAND_TIMEOUT,
        stoppable: bool = True,
    ) -> str:
        """Run a command until it ends. Returns its outcome, or raises a ToolError with the outcome and the reason.

        A stoppable command is cancelled by stop(), and when the server gives up on it or the MCP request is cancelled.
        The controller refuses to cancel end_batch: homing cannot be stopped.
        """
        is_ready = self._action_client.server_is_ready
        await self._find_controller(is_ready)

        deadline = time.monotonic() + timeout
        timeout_error = (
            f"unknown: no result from the controller after {timeout:.0f} s"
            + (", the server asked it to stop the command" if stoppable else "")
        )
        sent = self._action_client.send_goal_async(goal)
        if stoppable:
            # Listed while it is sent too, so that stop() sees it
            self._running.append(sent)
        goal_handle: ClientGoalHandle | None = None
        try:
            goal_handle = await self._wait(sent, is_ready, deadline, timeout_error)
            # The controller accepts every goal, and rejects a command through its result
            if not goal_handle.accepted:
                raise ToolError("rejected: the controller refused the goal")
            response = await self._wait(
                goal_handle.get_result_async(), is_ready, deadline, timeout_error
            )
        except BaseException:
            # Gave up, or the MCP request was cancelled: don't leave the robot moving with nobody waiting for it
            if stoppable and goal_handle is not None and goal_handle.accepted:
                goal_handle.cancel_goal_async()
            raise
        finally:
            if stoppable:
                self._running.remove(sent)

        result = response.result
        if result.outcome not in SUCCESSFUL_OUTCOMES:
            raise ToolError(f"{result.outcome}: {result.reason}")
        return result.outcome

    async def stop(self) -> str:
        """Cancel the commands that run() is waiting for, and wait until they have ended."""
        if not self._running:
            return "nothing to stop: no move_to is running"
        is_ready = self._action_client.server_is_ready
        deadline = time.monotonic() + STOP_TIMEOUT
        timeout_error = f"unknown: the command did not stop within {STOP_TIMEOUT:.0f} s"

        goal_handles = []
        for sent in list(self._running):
            goal_handle = await self._wait(sent, is_ready, deadline, timeout_error)
            if goal_handle.accepted:
                goal_handle.cancel_goal_async()
                goal_handles.append(goal_handle)

        outcomes = []
        for goal_handle in goal_handles:
            response = await self._wait(
                goal_handle.get_result_async(), is_ready, deadline, timeout_error
            )
            outcomes.append(response.result.outcome)
        if ExecuteCommand.Result.CANCELLED in outcomes:
            return "stopped: the robot holds its position"
        # The command ended in the meantime, and its own call reports how
        return f"nothing to stop: the command had already ended ({', '.join(outcomes)})"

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

        Returns "reached" once the flange has arrived. Fails with the outcome and the reason otherwise:
        "rejected" when the robot is not ready (see get_state) or the position is outside the motion bounds (the reason
        gives the bounds), "timeout" when the flange doesn't arrive within the controller's time limit (the reason gives
        it; the target may be out of reach), "cancelled" after stop. After a timeout or a stop the robot holds
        its position and accepts the next command.
        """
        goal = ExecuteCommand.Goal()
        goal.type = ExecuteCommand.Goal.MOVE_TO
        goal.position.x = x
        goal.position.y = y
        goal.position.z = z
        return await controller.run(goal)

    @server.tool()
    async def set_gripper(opening: float) -> str:
        """Set the gripper to an opening, in metres: 0.0 is closed, 0.08 fully open, and values between open it partly.

        A partial opening fits into tight spaces, next to another object, where fully open fingers would hit it. The
        arm does not move.

        Returns "gripper command sent" once the command has been sent and the gripper has had time to move (about
        1.5 s). It does not say whether the gripper grasped anything: nothing checks where the fingers stopped. Fails
        with the outcome and the reason otherwise: "rejected" when the robot is not ready (see get_state) or the opening
        is outside 0.0 to 0.08. stop does not cancel it.
        """
        goal = ExecuteCommand.Goal()
        goal.type = ExecuteCommand.Goal.SET_GRIPPER
        goal.opening = opening
        await controller.run(goal, stoppable=False)
        return "gripper command sent"

    @server.tool()
    async def stop() -> str:
        """Stop the running move_to: the robot holds its position, and that move_to fails as "cancelled".

        Returns once the command has ended. The batch stays open: the next command can follow at once. With no command
        running, it does nothing and says so. This is not an emergency stop: use the hardware e-stop for safety.
        """
        return await controller.stop()

    @server.tool()
    async def end_batch() -> str:
        """End the batch: the robot goes back to its home posture. The gripper is left as it is.

        Returns once the robot is home and ready for the next batch. Fails with the outcome and the reason otherwise:
        "rejected" when a command is running (stop it first, or wait for it), the robot is already going home, or the
        start button has not been pressed. Call it when the work is done. If no command runs for a while (60 s by
        default), the robot goes home by itself; get_state then reports "homing".
        """
        goal = ExecuteCommand.Goal()
        goal.type = ExecuteCommand.Goal.END_BATCH
        await controller.run(goal, timeout=END_BATCH_TIMEOUT, stoppable=False)
        return "home: the robot is home and ready for the next batch"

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
