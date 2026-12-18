# Architecture

mc_svlr is the robot side of [SVLR](https://github.com/isri-aist/svlr). Commands reach the controller by two paths:

- the **HTTP path**: SVLR posts commands to the **bridge** (`scripts/svlr_bridge.py`, a Python ROS 2 node), which publishes them on ROS 2 topics. The bridge also drives the Robotiq gripper. SVLR's demo uses this path.
- the **MCP path**: an MCP client (a script today, an LLM later) calls the tools of the **MCP server** (`scripts/svlr_mcp_server.py`, a Python process), which sends each command to the controller as a goal of a ROS 2 action. Each call returns how its command ended.

Both end in the **controller** (`MCSVLRController`, C++), an mc_rtc FSM controller that moves the end effector. The controller runs one command at a time, whichever path it came from. The HTTP path is unchanged by the MCP path; the MCP server exposes commands, not actions such as `pick_up` ([ADR 0001](adr/0001-mcp-server-exposes-commands.md)), and uses a ROS 2 action rather than the bridge's topics ([ADR 0002](adr/0002-mcp-commands-use-a-ros2-action.md)).

```
SVLR ──HTTP──▶ bridge ──topics──────────────────▶ SVLR::Actions state ─┐
MCP client ──MCP──▶ MCP server ──ROS 2 action──▶ controller ───────────┴─▶ arm, gripper topic
```

## FSM

The FSM is defined in `etc/MCSVLRController.in.yaml`, a CMake template whose `@VAR@` placeholders are filled at build time.

| State | Base | Role | Robot state reported |
| --- | --- | --- | --- |
| `SVLR::WaitForStart` | `WaitForStart` | Initial state. Blocks all motion until **Enable initial motion** (GUI category *SVLR > Safety*) is pressed. | `waiting_for_start` |
| `SVLR::InitialPose` | `MetaTasks` | Posture task to the home joint configuration. | `homing` |
| `SVLR::Actions` | `SVLRAction` | Executes the commands of both paths. | `ready` or `moving` |
| `SVLR::MoveGripper` | `MoveGripper` | Manual gripper control from the GUI. Not in the transition map; for debugging. | `homing` |

Transitions:

```
SVLR::WaitForStart ──Start──▶ SVLR::InitialPose ──OK──▶ SVLR::Actions ──BatchDone──▶ SVLR::InitialPose
```

`init` must stay `SVLR::WaitForStart`: `scripts/demo.sh` refuses to start otherwise. No tool or topic can press the start button: it stays a human decision.

**Robot state.** Each FSM state writes what the robot is doing (`RobotState`, `src/RobotState.h`) to the datastore key `SVLR::RobotState` in every iteration. The controller resets it to `homing` before each FSM iteration, so a state that writes nothing counts as homing. The MCP path uses it to answer `get_state` and to explain a rejected command. A new FSM state must write it, or clients will see `homing` and keep retrying.

## HTTP path

```
SVLR ──HTTP POST /send_action──▶ bridge ──/actions_topic (svlr_msgs/Actions)──▶ SVLR::Actions state
     ◀─HTTP GET /end_action──────        ◀─/end_of_actions (std_msgs/Bool)──────
     ◀─HTTP GET /robot_pose──────        ◀─/current_pose (geometry_msgs/Pose)─── MCSVLRController
                                         ──/svlr/batch_done (std_msgs/Bool)────▶ SVLR::Actions state
  Robotiq ◀─socket (port 63352)─ bridge ◀─/ur_controller/gripperCmd (Int16)───── SVLR::Actions state
```

1. SVLR posts one command to `POST /send_action`.
2. The bridge converts it to an `svlr_msgs/Action` (target pose plus gripper command) and publishes it, wrapped in an `Actions` message, on `/actions_topic`.
3. The `SVLR::Actions` state moves the end-effector frame to the target pose. Once there, it publishes the gripper command on the gripper topic, if the action has one.
4. When the action is finished, the state publishes `true` on `/end_of_actions`. SVLR polls `GET /end_action` to know when to send the next command.
5. Meanwhile, the controller publishes the end-effector pose on `/current_pose` at about 20 Hz. The bridge serves it on `GET /robot_pose`.

The gripper is not driven by mc_rtc: the bridge subscribes to the gripper topic and sends the position to the Robotiq over its socket on the robot (port 63352). This holds for both paths.

### Executing an HTTP command

`SVLRAction` holds one `EndEffectorTask` on the controller's `end_effector_frame` (see [Adding a robot](adding-a-robot.md#end-effector-frame)). For each received action:

1. It sets the task target to the action's pose.
2. When the frame is within 4 mm of the target position:
   - if `gripper_cmd` is negative (the bridge sends `-1`), the action is done;
   - otherwise it publishes `gripper_cmd` on the gripper topic, waits 1.5 s for the gripper to move, and the action is done.
3. When all actions of the message are done, it publishes `true` on `/end_of_actions`.

Messages received while an HTTP or MCP command is running are ignored, without any reply. HTTP commands have no time limit and are not checked against the motion bounds: an unreachable target keeps the controller busy until the batch ends.

### HTTP batch lifecycle

SVLR sends a task as a batch of commands, one at a time. The HTTP interface has no explicit batch start or end; the bridge infers the end:

1. Each `/end_of_actions` arms a 1 s idle timer in the bridge. A new `/send_action` cancels it.
2. If the timer expires, no command followed: the batch is over. The bridge publishes `true` on `/svlr/batch_done`.
3. `SVLR::Actions` outputs `BatchDone`, and the FSM returns to `SVLR::InitialPose`, then back to `SVLR::Actions` for the next batch.

This is why SVLR's UR7e profile does not ask for a return home at the end of a batch.

### HTTP interface

The bridge listens on `127.0.0.1:8000`. It implements the robot server contract SVLR expects ([`webserver/ROBOT_SERVER_API.md`](https://github.com/isri-aist/svlr/blob/main/webserver/ROBOT_SERVER_API.md) in SVLR), except `GET /camera/rgbd`: SVLR opens the camera itself (`--use_camera_without_ros`).

| Endpoint | Purpose |
| --- | --- |
| `POST /send_action` | Send a command |
| `POST /reset_end_action` | Reset the end-of-action flag |
| `POST /stop` | Stop the bridge |
| `GET /robot_pose` | Current pose `[x, y, z, qx, qy, qz, qw]` |
| `GET /end_action` | Action finished flag |
| `GET /status` | Bridge status |
| `GET /gripper` | Robotiq state: `position`, `closed_position`, `object_status` (OBJ register: 0 moving, 1/2 stopped on an object, 3 nothing in between); 503 without a gripper |

Command body:

```json
{"pos_end_effector": [x, y, z, q1, q2, q3, q4], "gripper": 0.08}
```

- `pos_end_effector` is optional: omit it for a gripper-only action. It must have 7 elements, but only the position is used. The bridge keeps the robot's current orientation.
- `gripper` is the opening in metres (`0.08` open, `0` closed). If absent, the gripper is not commanded.
- A command is rejected (HTTP 400) until the bridge has received a `/current_pose`, that is until the controller runs.

## MCP path

```
MCP client ──MCP over HTTP, 127.0.0.1:8001/mcp──▶ MCP server ──/svlr/execute_command (ROS 2 action)──▶ controller
           ◀─tool result────────────────────────            ◀─outcome + reason──────────────────────
                                                            ──/svlr/get_state (ROS 2 service)──────▶ controller
                                                                          SVLR::Actions state ──/ur_controller/gripperCmd──▶ bridge (Robotiq)
```

1. The client calls a tool. The server turns it into an `ExecuteCommand` goal and sends it to the controller.
2. The controller runs the command in `SVLR::Actions`, or rejects it with a reason.
3. The tool returns when the command has ended, with its result. A failure is an MCP tool error whose text is `<outcome>: <reason>` (the MCP SDK prefixes it with `Error executing tool <name>: `).

MCP commands never publish `/end_of_actions`, so the bridge's 1 s timer doesn't send the robot home between them.

### MCP server

`scripts/svlr_mcp_server.py`, started by `scripts/mcp_server.sh`. It serves MCP over streamable HTTP on `http://127.0.0.1:8001/mcp`, with no login. It listens on the loopback address only, so only processes on the same machine can reach it. It runs in its own virtual environment (`~/.local/mc_svlr-mcp-venv`, see the [README](../README.md#mcp-server)): `rclpy` comes from ROS 2 through the system packages, and the MCP SDK (`mcp==2.3.0`) from PyPI.

The server is a ROS 2 node (`mc_svlr_mcp_server`) whose executor spins in a second thread; the tools run in the MCP SDK's asyncio event loop and poll the ROS 2 futures, so neither blocks the other.

| Tool | What it does | Returns on success |
| --- | --- | --- |
| `move_to(x, y, z)` | Moves the flange (`wrist_3_link` in the example robot profile) to a position, in metres in the robot base frame, keeping the current orientation. z is the flange height: the description tells the client that the fingertips are about 0.22 m beyond the flange. | `reached` |
| `set_gripper(opening)` | Sets the gripper to an opening in metres, from 0.0 (closed) to 0.08 (fully open); values between open it partly. The arm does not move. | `gripper command sent`, after about 1.5 s |
| `stop()` | Cancels the `move_to` calls this server is waiting for. | `stopped: the robot holds its position`, or `nothing to stop: ...` |
| `end_batch()` | Sends the robot home. The gripper is left as it is. | `home: the robot is home and ready for the next batch`, once it is home |
| `get_state()` | Reads the flange position and the robot state. Works in every FSM state. | `{"position": {"x", "y", "z"}, "state"}` |

`get_state` reports one of:

- `waiting_for_start`: a human must press the start button before any command;
- `ready`: a command is accepted;
- `moving`: a command is running, from either path (including the 1.5 s of a gripper command);
- `homing`: the robot is going home; retry once it is ready.

It has no gripper field: the controller only knows the last gripper command, not where the fingers are.

`set_gripper` reports only that the command was sent. Nothing checks where the fingers stopped, so it never claims a grasp.

### Outcomes and reasons

The controller ends every command with an outcome and, unless it succeeded, a reason:

| Outcome | When | Reason |
| --- | --- | --- |
| `reached` | `move_to`: the flange is within 4 mm of the target. `end_batch`: the robot is home and ready. | (none) |
| `sent` | `set_gripper`: the gripper command was published, 1.5 s ago. | (none) |
| `rejected` | Before the start button. | `not started (a human must press 'Enable initial motion' in the mc_rtc GUI)` |
| `rejected` | While the robot goes home. | `homing (retry once the robot is ready)` |
| `rejected` | While another command runs, from either path. | `busy (another command is running)` |
| `rejected` | `move_to`: target outside the motion bounds, or NaN. | `outside the motion bounds (x in [..], y in [..], z in [..], in metres)` |
| `rejected` | `move_to`: no `motion_bounds` in the configuration. | `no motion bounds configured (set motion_bounds in the controller configuration)` |
| `rejected` | `set_gripper`: opening outside [0, 0.08], or NaN. | `opening outside the range (0.0 closed to 0.08 open, in metres)` |
| `rejected` | A goal `type` the controller doesn't know. | `unknown command type N` |
| `timeout` | `move_to`: the target was not reached within `command_timeout` (N in the reason). The robot holds its position. | `the target was not reached within N s, the robot holds its position (the target may be out of reach)` |
| `cancelled` | `move_to` stopped by the client. The robot holds its position. | `stopped by the client, the robot holds its position` |
| `cancelled` | `move_to` running when `/svlr/batch_done` arrives (see [Mixing the paths](#mixing-the-paths)). | `the batch ended` |

The not started, homing and busy reasons take precedence: a target outside the bounds sent while busy is rejected as busy.

The MCP server makes two more outcomes itself, when it gets no result from the controller:

- `rejected: the controller is not running`: no action server (or `get_state` service) found within 3 s.
- `unknown: ...`: the controller went away during the command, or gave no result within the server's own wait (see [Time limits](#time-limits)). The robot state is then unknown: call `get_state`.

In simulation, a controller that stopped was noticed only after about 22 s (ROS 2 discovery), whether it exited cleanly or was killed.

The server would also return `rejected: the controller refused the goal` if the controller refused a goal, which it never does.

### ExecuteCommand and GetState

Both are served by the controller on its own node, `mc_svlr_command_server`, defined in `svlr_msgs/`.

**`/svlr/execute_command`** (`svlr_msgs/action/ExecuteCommand`), a ROS 2 action: a goal, feedback while it runs, and one result.

| Part | Fields |
| --- | --- |
| Goal | `uint8 type`: `MOVE_TO` (0, the default, so a goal with only a position is a move), `END_BATCH` (1) or `SET_GRIPPER` (2). `geometry_msgs/Point position`, for `MOVE_TO`. `float64 opening`, for `SET_GRIPPER`. |
| Feedback | `float64 remaining_distance`, in metres (`MOVE_TO` only). |
| Result | `string outcome`: `reached`, `sent`, `timeout`, `cancelled` or `rejected`. `string reason`, empty on success. |

A ROS 2 goal reply can't carry a reason, so the controller accepts every goal and ends a rejected one at once with outcome `rejected`. The goal status follows the outcome: SUCCEEDED for `reached` and `sent`, CANCELED for a `cancelled` goal whose cancel was requested, ABORTED otherwise. Cancel requests are accepted only for `MOVE_TO`: homing can't be stopped, and a gripper command is already sent.

**`/svlr/get_state`** (`svlr_msgs/srv/GetState`), a ROS 2 service: an empty request; the response has `geometry_msgs/Point position` (the end-effector frame, in metres in the robot base frame) and `string state`.

Both can be used without the MCP server, from the ROS 2 command line, to tell which side is failing. `ros2` needs `svlr_msgs`'s Python path, which `~/.mc_svlr_env` doesn't set:

```bash
source ~/.mc_svlr_env
export PYTHONPATH="$HOME/workspace/install/lib/python3.12/site-packages:${PYTHONPATH:-}"
ros2 service call /svlr/get_state svlr_msgs/srv/GetState
ros2 action send_goal --feedback /svlr/execute_command svlr_msgs/action/ExecuteCommand "{position: {x: -0.5, y: 0.25, z: 0.5}}"
ros2 action send_goal /svlr/execute_command svlr_msgs/action/ExecuteCommand "{type: 2, opening: 0.03}"
```

Unlike the MCP server, the ROS 2 action and service are reachable from other machines on the ROS 2 network, as all the existing topics are.

### In the controller

- `CommandServer` (`src/CommandServer.cpp`) owns the node, the action server and the service, and spins them in its own thread: a ROS 2 node belongs to one executor only, and `SVLRAction` already spins mc_rtc's node. It belongs to the controller, not to a state, so that it answers in every FSM state ([ADR 0002](adr/0002-mcp-commands-use-a-ros2-action.md)).
- ROS 2 callbacks only hand data over: a received goal becomes a `Command` (`src/Command.h`) in a queue. The control loop takes it with a `try_lock` and never waits on ROS 2. The ROS 2 thread polls each command every 50 ms to send feedback and the result.
- `MCSVLRController::run()` offers one received command per iteration. `SVLR::Actions` takes it with `takeCommand()` when nothing is running; that is where the motion bounds and the gripper range are checked. A command that no state takes is rejected at the end of the iteration, with the reason given by the robot state.
- `move_to` sets the `EndEffectorTask` target to the position with the current orientation. It ends as `reached` within 4 mm, `cancelled` on a cancel request, or `timeout` after `command_timeout` of control time, checked in that order. On `cancelled` and `timeout` the current flange pose becomes the target, so the robot holds its position.
- `set_gripper` publishes the raw gripper position once on the gripper topic, then ends as `sent` after 1.5 s of control time, the same wait as the HTTP path, so that a following `move_to` doesn't start before the fingers close. The opening is converted to the raw Robotiq position as the bridge does (see [Adding a robot](adding-a-robot.md#gripper)).
- `end_batch` makes `SVLR::Actions` output `BatchDone`. The command ends as `reached` in the first iteration where a state reports `ready` again, that is once the FSM is back in `SVLR::Actions` after `SVLR::InitialPose`.

### MCP batch lifecycle

An MCP batch is open from its first command until `end_batch`, a fallback, or `/svlr/batch_done`. Between commands the client may pause as long as it needs, up to the fallback delay.

1. `SVLR::Actions` opens the batch when it takes an MCP command.
2. The client calls `end_batch` when the work is done. It is rejected as busy while a command runs: call `stop` first, or wait. The robot goes home (`SVLR::InitialPose`) and `end_batch` returns once it is ready for the next batch.
3. **Fallback.** For a client that disappears without `end_batch`: while the batch is open, if no command runs for `batch_idle_timeout` (60 s by default), the robot goes home by itself. The timer counts control time and is reset while any command runs, from either path. It leaves the gripper unchanged. Batches of HTTP commands alone never open it.

`stop` doesn't end the batch: the next command can follow at once.

Currently, if the MCP client disconnects during a `move_to`, the server cancels the goal, the robot holds its position, and the fallback sends it home `batch_idle_timeout` later.

### Time limits

| Limit | Where | Default | What happens |
| --- | --- | --- | --- |
| `command_timeout` | controller configuration | 30 s | A `move_to` that hasn't arrived ends as `timeout`; the robot holds its position and accepts the next command. HTTP commands have no limit. |
| `batch_idle_timeout` | controller configuration | 60 s | An open MCP batch with no command running for this long ends: the robot goes home. |
| `COMMAND_TIMEOUT` | `scripts/svlr_mcp_server.py` | 40 s | The server stops waiting for a `move_to` or `set_gripper` result, returns `unknown`, and cancels a `move_to`. |
| `STOP_TIMEOUT` | `scripts/svlr_mcp_server.py` | 3 s | `stop` stops waiting for the cancelled commands to end and returns `unknown`. |
| `END_BATCH_TIMEOUT` | `scripts/svlr_mcp_server.py` | 60 s | The server stops waiting for `end_batch` and returns `unknown`. The controller has no time limit on homing, so the goal stays active. |

`COMMAND_TIMEOUT` must stay above `command_timeout`, so that the controller's `timeout` arrives before the server gives up. Currently the server's two waits are hardcoded and not read from the controller configuration: raising `command_timeout` above 40 s makes `move_to` return `unknown` instead of `timeout`. The `end_batch` tool description also states the 60 s fallback default, whatever `batch_idle_timeout` is set to.

### Motion bounds

`motion_bounds` (`min` and `max`, each `[x, y, z]`) in `etc/MCSVLRController.in.yaml` is a box, in the robot base frame, that every `move_to` target must lie in. A target outside it is rejected, never moved to the nearest allowed point. Without the key, every `move_to` is rejected (and the controller warns at startup). It applies to `move_to` only: HTTP commands are not checked.

The committed values are cautious values for simulation, chosen around the home position; their lower z keeps the fingertips a few centimetres above z = 0. **They are not measured on a real table: measure them on the real table before any real-robot run.**

### `stop`

`stop` cancels the `move_to` calls that this server process is waiting for, including one whose goal is still being sent, and returns once they have ended, or fails with `unknown: the command did not stop within 3 s` (`STOP_TIMEOUT`). The cancelled `move_to` fails as `cancelled`; the robot holds its position.

- It doesn't cancel `set_gripper` or `end_batch`: the controller refuses those cancels.
- It doesn't see commands from another MCP server process, the `ros2` command line or the HTTP path.
- With nothing to cancel, it does nothing and returns `nothing to stop: ...`.

**`stop` is not an emergency stop.** It depends on software, the ROS 2 network and the MCP connection. The hardware emergency stop is the safety device.

### Mixing the paths

Use **one client per batch**. Nothing reserves the robot for one client: two MCP clients, or an MCP client and SVLR over HTTP, can interleave commands. The controller still runs one command at a time, but:

- an HTTP command sent while an MCP command runs is dropped: the controller never publishes `/end_of_actions` for it;
- an MCP command sent while an HTTP command runs is rejected as busy;
- the bridge's `/svlr/batch_done` ends a running `move_to` as `cancelled: the batch ended`, and a `set_gripper` waiting out its 1.5 s as `sent`, and sends the robot home. This happens if an MCP command starts within 1 s of the last HTTP command;
- one client's `end_batch` sends the robot home in the middle of the other's batch.

### Current limitations

- The server's waits (40 s and 60 s) are hardcoded, not tied to `command_timeout` and `batch_idle_timeout`.
- `set_gripper` waits a fixed 1.5 s before returning `sent`, and `stop` doesn't cancel it.
- `get_state` doesn't report the gripper.
- `end_batch` has no time limit in the controller: if homing never completes, the server returns `unknown` after 60 s and the goal stays active.
- `/svlr/batch_done` from the bridge cancels a running MCP command.
- A client that disconnects during `move_to` makes the server cancel the goal (tested once in simulation); a disconnect during `set_gripper` or `end_batch` cancels nothing.
- The outcomes made by the server itself (`rejected: the controller is not running`, `unknown: ...`) are provisional names.
- Motion bounds apply to `move_to` only, while `GLOSSARY.md` defines them for every commanded end-effector position.

## Configuration

Keys of `etc/MCSVLRController.in.yaml` used by the controller:

| Key | Used by | Purpose |
| --- | --- | --- |
| `end_effector_frame` | both paths | Frame moved and reported on `/current_pose` and by `get_state`. See [Adding a robot](adding-a-robot.md#end-effector-frame). |
| `motion_bounds` | MCP path | See [Motion bounds](#motion-bounds). |
| `command_timeout` | MCP path | See [Time limits](#time-limits). |
| `batch_idle_timeout` | MCP path | See [MCP batch lifecycle](#mcp-batch-lifecycle). |

## ROS 2 interfaces

| Name | Kind | Type | From → to |
| --- | --- | --- | --- |
| `/actions_topic` | topic | `svlr_msgs/Actions` | bridge → `SVLR::Actions` |
| `/end_of_actions` | topic | `std_msgs/Bool` | `SVLR::Actions` → bridge (HTTP commands only) |
| `/current_pose` | topic | `geometry_msgs/Pose` | controller → bridge |
| `/svlr/batch_done` | topic | `std_msgs/Bool` | bridge → `SVLR::Actions` |
| `/ur_controller/gripperCmd` | topic | `std_msgs/Int16` | `SVLR::Actions` → bridge (Robotiq), both paths |
| `/svlr/execute_command` | action | `svlr_msgs/action/ExecuteCommand` | MCP server → controller |
| `/svlr/get_state` | service | `svlr_msgs/srv/GetState` | MCP server → controller |

`/actions_topic` and the gripper topic are set per state in the FSM YAML (`actions_topic`, `gripper_topic`, `topic`); the other names are fixed in the code. The bridge's topic names are fixed in `svlr_bridge.py`, the MCP server's in `svlr_mcp_server.py`.

`svlr_msgs` (in `svlr_msgs/`) defines:

- `Action`: `geometry_msgs/Pose pose`, `std_msgs/Int16 gripper_cmd` (raw gripper position, `-1` for no gripper command),
- `Actions`: `std_msgs/Header header`, `Action[] actions`,
- `ExecuteCommand` (action) and `GetState` (service), described in [ExecuteCommand and GetState](#executecommand-and-getstate).
