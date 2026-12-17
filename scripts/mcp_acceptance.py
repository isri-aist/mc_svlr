#!/usr/bin/env python3
"""Acceptance checks of the MCP server: calls its tools like any MCP client and prints PASS or FAIL for each check.

Takes about a minute after the start button, most of it waiting for the controller's time limit (30 s by default).

Needs the simulation, freshly started, and the MCP server:
    scripts/controller.sh sim
    scripts/mcp_server.sh
    ~/.local/mc_svlr-mcp-venv/bin/python scripts/mcp_acceptance.py
"""

from __future__ import annotations

import asyncio
import sys
import time

from mcp import Client
from mcp_types import CallToolResult

SERVER_URL = "http://127.0.0.1:8001/mcp"

# Flange positions near home, in metres in the robot base frame
POSITION_A = {"x": -0.50, "y": 0.25, "z": 0.50}
POSITION_B = {"x": -0.50, "y": 0.05, "z": 0.50}
# Reachable, but below the motion bounds of the controller configuration
OUTSIDE_BOUNDS = {"x": -0.50, "y": 0.05, "z": 0.10}
# Inside the motion bounds, but about 1.1 m from the base: beyond the arm's reach
UNREACHABLE = {"x": -0.75, "y": 0.40, "z": 0.75}

HOMING_TIMEOUT = 30.0
# A move ends within 4 mm of its target and the arm keeps settling after that, so "does not move" allows this much, in
# metres. A move that wasn't rejected would cover far more during SETTLE_TIME.
HOLD_TOLERANCE = 2e-3
SETTLE_TIME = 2.0

failed_checks: list[str] = []


def check(name: str, passed: bool, detail: str = "") -> None:
    print(
        f"{'PASS' if passed else 'FAIL'}  {name}" + (f"  [{detail}]" if detail else ""),
        flush=True,
    )
    if not passed:
        failed_checks.append(name)


def text(result: CallToolResult) -> str:
    return " ".join(block.text for block in result.content if block.type == "text")


class GetStateFailed(Exception):
    pass


async def get_state(client: Client) -> dict:
    """The result of get_state: {"position": {"x", "y", "z"}, "state"}."""
    result = await client.call_tool("get_state", {})
    if result.is_error or not result.structured_content:
        raise GetStateFailed(text(result))
    return result.structured_content


async def wait_until_ready(client: Client) -> str:
    """Wait for the robot to be home and ready. Returns the last state."""
    deadline = time.monotonic() + HOMING_TIMEOUT
    while True:
        state = (await get_state(client))["state"]
        if state == "ready" or time.monotonic() > deadline:
            return state
        await asyncio.sleep(0.5)


def distance(a: dict[str, float], b: dict[str, float]) -> float:
    return sum((a[axis] - b[axis]) ** 2 for axis in "xyz") ** 0.5


async def check_tool_descriptions(client: Client) -> None:
    descriptions = {
        tool.name: tool.description or "" for tool in (await client.list_tools()).tools
    }
    move_to = descriptions.get("move_to", "")
    check(
        "move_to says that it positions the flange",
        "flange" in move_to and "0.22 m" in move_to,
    )


async def check_blocked_before_start(client: Client) -> None:
    """Check 1: a command before the start button is pressed is rejected."""
    state = (await get_state(client))["state"]
    check("get_state reports waiting_for_start", state == "waiting_for_start", state)

    result = await client.call_tool("move_to", POSITION_A)
    check(
        "a move before the start is rejected as not started",
        result.is_error and "rejected: not started" in text(result),
        text(result),
    )


async def check_moves(client: Client) -> None:
    state = await wait_until_ready(client)
    check("get_state reports ready once the robot is home", state == "ready", state)

    result = await client.call_tool("move_to", POSITION_A)
    check(
        "a move arrives",
        not result.is_error and text(result) == "reached",
        text(result),
    )

    start = time.monotonic()
    result = await client.call_tool("move_to", POSITION_B)
    duration = time.monotonic() - start
    check(
        "a second move arrives",
        not result.is_error and text(result) == "reached",
        text(result),
    )
    # The arm can't cover the 0.2 m between the two positions in less than a second
    check("a move returns only when it has ended", duration > 1.0, f"{duration:.1f} s")


async def check_outside_bounds(client: Client) -> None:
    """Check 3: a target outside the motion bounds is rejected and the robot does not move."""
    # A move ends within a few millimetres of its target: let the arm settle first
    await asyncio.sleep(SETTLE_TIME)
    before = (await get_state(client))["position"]
    result = await client.call_tool("move_to", OUTSIDE_BOUNDS)
    check(
        "a move outside the motion bounds is rejected with the bounds",
        result.is_error
        and "rejected: outside the motion bounds (x in [" in text(result),
        text(result),
    )

    await asyncio.sleep(SETTLE_TIME)
    after = await get_state(client)
    moved = distance(before, after["position"])
    check(
        "the robot does not move after a move outside the motion bounds",
        moved < HOLD_TOLERANCE and after["state"] == "ready",
        f"{moved * 1000:.1f} mm, {after['state']}",
    )


async def check_holds_position(client: Client, name: str) -> None:
    """The robot stays where it is, and is ready for the next command."""
    # The arm was moving when the command ended: let it settle first
    await asyncio.sleep(SETTLE_TIME)
    before = (await get_state(client))["position"]
    await asyncio.sleep(SETTLE_TIME)
    after = await get_state(client)
    moved = distance(before, after["position"])
    check(
        f"the robot holds its position and is ready after {name}",
        moved < HOLD_TOLERANCE and after["state"] == "ready",
        f"{moved * 1000:.1f} mm, {after['state']}",
    )


async def check_next_move(client: Client, name: str) -> None:
    result = await client.call_tool("move_to", POSITION_A)
    check(
        f"the next move after {name} arrives",
        not result.is_error and text(result) == "reached",
        text(result),
    )


async def check_timeout(client: Client) -> None:
    """Check 4: a target inside the bounds but unreachable times out, and the next command works."""
    result = await client.call_tool("move_to", UNREACHABLE)
    check(
        "a move to an unreachable target times out",
        result.is_error and "timeout: " in text(result),
        text(result),
    )
    await check_holds_position(client, "a timeout")
    await check_next_move(client, "a timeout")


async def check_stop(client: Client) -> None:
    """Check 5: stop during a move ends it and the robot holds position. The batch stays open."""
    result = await client.call_tool("stop", {})
    check(
        "stop with nothing running does nothing and says so",
        not result.is_error and text(result).startswith("nothing to stop"),
        text(result),
    )

    # From POSITION_A, a move that takes a few seconds
    move = asyncio.create_task(client.call_tool("move_to", POSITION_B))
    await asyncio.sleep(1.0)
    state = (await get_state(client))["state"]
    check("get_state reports moving during a move", state == "moving", state)

    result = await client.call_tool("stop", {})
    check(
        "stop during a move stops it",
        not result.is_error and text(result).startswith("stopped"),
        text(result),
    )
    result = await move
    check(
        "the stopped move returns cancelled",
        result.is_error and "cancelled: " in text(result),
        text(result),
    )

    await check_holds_position(client, "a stop")
    left = distance((await get_state(client))["position"], POSITION_B)
    check(
        "the robot stopped short of the target",
        left > 0.02,
        f"{left * 1000:.0f} mm from it",
    )
    await check_next_move(client, "a stop")


async def run_checks(client: Client) -> None:
    await check_tool_descriptions(client)
    await check_blocked_before_start(client)

    prompt = "\nPress 'Enable initial motion' (SVLR > Safety) in the mc_rtc GUI, then Enter here: "
    await asyncio.to_thread(input, prompt)

    await check_moves(client)
    await check_outside_bounds(client)
    await check_timeout(client)
    await check_stop(client)


async def main() -> None:
    async with Client(SERVER_URL) as client:
        try:
            await run_checks(client)
        except GetStateFailed as error:
            # The later checks need the state
            check("get_state answers", False, str(error))

    print(
        f"\n{len(failed_checks)} check(s) failed"
        if failed_checks
        else "\nAll checks passed"
    )


if __name__ == "__main__":
    asyncio.run(main())
    sys.exit(1 if failed_checks else 0)
