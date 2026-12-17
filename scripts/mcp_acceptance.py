#!/usr/bin/env python3
"""Acceptance checks of the MCP server: calls its tools like any MCP client and prints PASS or FAIL for each check.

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

HOMING_TIMEOUT = 30.0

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


async def move_when_home(client: Client, position: dict[str, float]) -> CallToolResult:
    """Repeat a move until the controller stops rejecting it, i.e. until the robot is home."""
    deadline = time.monotonic() + HOMING_TIMEOUT
    while True:
        result = await client.call_tool("move_to", position)
        if "rejected" not in text(result) or time.monotonic() > deadline:
            return result
        await asyncio.sleep(0.5)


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
    result = await client.call_tool("move_to", POSITION_A)
    reason = text(result).partition("rejected: ")[2]
    check(
        "a move before the start is an error with a reason",
        bool(result.is_error and reason),
        text(result),
    )


async def check_moves(client: Client) -> None:
    result = await move_when_home(client, POSITION_A)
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


async def main() -> None:
    async with Client(SERVER_URL) as client:
        await check_tool_descriptions(client)
        await check_blocked_before_start(client)

        prompt = "\nPress 'Enable initial motion' (SVLR > Safety) in the mc_rtc GUI, then Enter here: "
        await asyncio.to_thread(input, prompt)

        await check_moves(client)

    print(
        f"\n{len(failed_checks)} check(s) failed"
        if failed_checks
        else "\nAll checks passed"
    )


if __name__ == "__main__":
    asyncio.run(main())
    sys.exit(1 if failed_checks else 0)
