# Architecture

mc_svlr has two processes on the robot side of [SVLR](https://github.com/isri-aist/svlr):

- the **bridge** (`scripts/svlr_bridge.py`, a Python ROS 2 node), which serves SVLR's HTTP interface and drives the Robotiq gripper,
- the **controller** (`MCSVLRController`, C++), an mc_rtc FSM controller that moves the end effector.

## Data flow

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

The gripper is not driven by mc_rtc: the bridge subscribes to the gripper topic and sends the position to the Robotiq over its socket on the robot (port 63352).

## FSM

The FSM is defined in `etc/MCSVLRController.in.yaml`, a CMake template whose `@VAR@` placeholders are filled at build time.

| State | Base | Role |
| --- | --- | --- |
| `SVLR::WaitForStart` | `WaitForStart` | Initial state. Blocks all motion until **Enable initial motion** (GUI category *SVLR > Safety*) is pressed. |
| `SVLR::InitialPose` | `MetaTasks` | Posture task to the home joint configuration. |
| `SVLR::Actions` | `SVLRAction` | Executes the actions received on `/actions_topic`. |
| `SVLR::MoveGripper` | `MoveGripper` | Manual gripper control from the GUI. Not in the transition map; for debugging. |

Transitions:

```
SVLR::WaitForStart ──Start──▶ SVLR::InitialPose ──OK──▶ SVLR::Actions ──BatchDone──▶ SVLR::InitialPose
```

`init` must stay `SVLR::WaitForStart`: `scripts/demo.sh` refuses to start otherwise.

## Executing an action

`SVLRAction` holds one `EndEffectorTask` on the controller's `end_effector_frame` (see [Adding a robot](adding-a-robot.md#end-effector-frame)). For each received action:

1. It sets the task target to the action's pose.
2. When the frame is within 4 mm of the target position:
   - if `gripper_cmd` is negative (the bridge sends `-1`), the action is done;
   - otherwise it publishes `gripper_cmd` on the gripper topic, waits 1.5 s for the gripper to move, and the action is done.
3. When all actions of the message are done, it publishes `true` on `/end_of_actions`.

Messages received while an action is running are ignored.

## Batch lifecycle

SVLR sends a task as a batch of commands, one at a time. mc_svlr has no explicit batch start or end in the HTTP interface; the bridge infers the end:

1. Each `/end_of_actions` arms a 1 s idle timer in the bridge. A new `/send_action` cancels it.
2. If the timer expires, no command followed: the batch is over. The bridge publishes `true` on `/svlr/batch_done`.
3. `SVLR::Actions` outputs `BatchDone`, and the FSM returns to `SVLR::InitialPose`, then back to `SVLR::Actions` for the next batch.

This is why SVLR's UR7e profile does not ask for a return home at the end of a batch.

## ROS 2 topics

| Topic | Type | From → to |
| --- | --- | --- |
| `/actions_topic` | `svlr_msgs/Actions` | bridge → `SVLR::Actions` |
| `/end_of_actions` | `std_msgs/Bool` | `SVLR::Actions` → bridge |
| `/current_pose` | `geometry_msgs/Pose` | controller → bridge |
| `/svlr/batch_done` | `std_msgs/Bool` | bridge → `SVLR::Actions` |
| `/ur_controller/gripperCmd` | `std_msgs/Int16` | `SVLR::Actions` → bridge (Robotiq) |

`/actions_topic` and the gripper topic are set per state in the FSM YAML (`actions_topic`, `gripper_topic`, `topic`); the other topic names are fixed in the code. The bridge's topic names are fixed in `svlr_bridge.py`.

`svlr_msgs` (in `svlr_msgs/`) defines:

- `Action`: `geometry_msgs/Pose pose`, `std_msgs/Int16 gripper_cmd` (raw gripper position, `-1` for no gripper command),
- `Actions`: `std_msgs/Header header`, `Action[] actions`.

## HTTP interface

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
