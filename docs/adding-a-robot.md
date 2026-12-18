# Adding a robot

A **robot profile** is everything specific to one arm + gripper + camera combination. Adding a robot means writing a new robot profile. This guide covers the mc_svlr side, the controller and the bridge. SVLR's side (robot JSON, Actions class, camera calibration, prompts) is in [SVLR's Adding a robot guide](https://github.com/isri-aist/svlr/blob/main/docs/adding-a-robot.md).

The **example robot profile** is a UR7e with a Robotiq gripper and a RealSense camera. Each section below says where it lives, so you can use it as a template.

| Item | Where |
| --- | --- |
| [mc_rtc robot module](#mc_rtc-robot-module) | `.devcontainer/Dockerfile` |
| [`MainRobot`](#mainrobot) | `etc/mc_rtc_svlr.yaml` |
| [End-effector frame](#end-effector-frame) | `etc/MCSVLRController.in.yaml` |
| [Home posture](#home-posture) | `etc/MCSVLRController.in.yaml` |
| [Motion bounds](#motion-bounds) | `etc/MCSVLRController.in.yaml` |
| [Gripper](#gripper) | `scripts/svlr_bridge.py`, `scripts/bridge.sh`, `etc/MCSVLRController.in.yaml`, `src/Command.h`, `src/states/SVLRAction.h`, `scripts/svlr_mcp_server.py` |
| [Robot IP](#robot-ip) | `etc/mc_rtc_svlr.yaml`, `scripts/bridge.sh` |

## mc_rtc robot module

The controller needs an mc_rtc robot module (see the [mc_rtc documentation](https://jrl-umi3218.github.io/mc_rtc/)) for your arm. The devcontainer image builds the UR7e one (`mc_ur5e_description` and `mc_ur5e`, which also provide the UR7e) and the mc_rtde interface for UR robots in `.devcontainer/Dockerfile`. Add your module there, or install it in the container.

To run on the real robot you also need an mc_rtc interface for it. `scripts/controller.sh real` starts `MCControlRtde` (mc_rtde, for UR robots); for another robot, use its interface's executable instead.

## `MainRobot`

In `etc/mc_rtc_svlr.yaml`, set `MainRobot` to your robot module's name (`UR7e` in the example). The interface section names the robot as the controller sees it (`ur7e` under `RTDE`); follow your interface's documentation.

## End-effector frame

`end_effector_frame` in `etc/MCSVLRController.in.yaml` names the frame that `SVLRAction` moves and that the controller reports on `/current_pose`. The controller stops with an error if the frame does not exist on the robot.

Use the **flange** frame (`wrist_3_link` for the UR7e), not the gripper's tool centre point: SVLR adds the flange-to-TCP offset itself (`command_to_tcp_local_m` in its robot JSON). If you pick a TCP frame here, set that offset to zero in SVLR.

The MCP server's `move_to` also positions this frame. Its description tells the client that the fingertips are about 0.22 m beyond the flange, the example robot profile's value: change it in `scripts/svlr_mcp_server.py` for another gripper.

The `SVLR::Actions` state accepts its own `frame` key that overrides `end_effector_frame` for the motion only. Avoid it: `/current_pose` would then report a different frame from the one commanded, and the controller logs a warning.

## Home posture

The FSM returns to the home posture at start-up and after each batch (see [Architecture](architecture.md#http-batch-lifecycle) for the HTTP path and [the MCP path](architecture.md#mcp-batch-lifecycle)). In `etc/MCSVLRController.in.yaml`:

- `SVLR::InitialPose` > `tasks` > `InitialPoseMove` > `target`: one entry per joint of your robot, in radians. Use the joint names of your robot module. Choose a posture where the camera sees the workspace: SVLR reads directions in the image taken from there.
- The per-robot section (`ur7e:` > `posture`) sets the default posture task gains; rename it to your robot's name in the controller (`ur7e`, the same key as under `RTDE`).

SVLR's robot JSON has its own `init_pose`; keep both consistent.

## Motion bounds

`motion_bounds` in `etc/MCSVLRController.in.yaml` is the box, in the robot base frame, that every target of the MCP server's `move_to` must lie in (see [Architecture](architecture.md#motion-bounds)). HTTP commands are not checked. Set it for your robot and table: it must contain the home position of the end-effector frame. The committed values are cautious values for the simulated UR7e. Measure the bounds on the real table before any real-robot run.

## Gripper

The HTTP path in the example robot profile:

1. SVLR sends the gripper opening in metres in `POST /send_action` (`"gripper": 0.08` open, `0` closed).
2. The bridge (`publish_action` in `scripts/svlr_bridge.py`) converts it to a raw Robotiq position, `0` open to `255` closed, with a 0.08 m full stroke, and stores it in `Action.gripper_cmd`. Without a `gripper` field it stores `-1`: no gripper command.
3. `SVLRAction` publishes `gripper_cmd` as `std_msgs/Int16` on its `gripper_topic` (`/ur_controller/gripperCmd`) once the arm reaches the target pose, then waits 1.5 s.
4. The bridge subscribes to that topic and moves the Robotiq through the `RobotiqGripper` class from SVLR (`webserver/pixi_ur_rtde`), over a socket on the robot (`--robot-ip`, `--gripper-port 63352`). Speed and force come from `scripts/bridge.sh`.

The MCP path's `set_gripper` sends the opening in metres in the `ExecuteCommand` goal. `SVLRAction` converts it with `Command::gripperRawPosition()` (`src/Command.h`), the same formula as the bridge, publishes it on the same `gripper_topic`, and ends the command as `sent` after the same 1.5 s. The Robotiq is still moved by the bridge, so on a real robot `set_gripper` only moves the gripper while the bridge (or your own gripper node) runs.

For another gripper, replace:

- **the driver**: `RobotiqGripper` and the gripper worker in the bridge, or your own node subscribed to the gripper topic (then add `--no-gripper` to the `svlr_bridge.py` command in `scripts/bridge.sh`; it still needs `ROBOT_IP`),
- **the conversion**: metres to your gripper's command, in two places that must agree: `publish_action` in the bridge (HTTP path) and `Command::gripperRawPosition()` in `src/Command.h` (MCP path), including the 0.08 m stroke (`Command::max_gripper_opening`, and the range in the `set_gripper` description in `scripts/svlr_mcp_server.py`). Keep `-1` for "no command" in the bridge,
- **the topic**: `gripper_topic` of `SVLR::Actions` and `topic` of `SVLR::MoveGripper` in the FSM YAML, and the subscription in the bridge,
- **the wait**: if 1.5 s is not enough for your gripper, change `gripper_move_time_` in `src/states/SVLRAction.h`; both paths use it (and the `set_gripper` description mentions it),
- **`GET /gripper`**: SVLR reads the Robotiq state from it to check grasps. Return the same fields, or 503 if your gripper cannot report them.

## Robot IP

The robot IP is not committed. Set the `ROBOT_IP` environment variable, for example in your shell's rc file:

```bash
export ROBOT_IP=<robot IP address>
```

It is the only place the IP is set:

- `scripts/controller.sh real` replaces every `<ROBOT_IP>` in the mc_rtc configuration (`RTDE` > `ur7e` > `ip` in `etc/mc_rtc_svlr.yaml`) with it, in a temporary copy that it passes to the interface. Use the same placeholder in your own configuration.
- `scripts/bridge.sh` passes it as `--robot-ip` (the gripper connection).

Both scripts, and `scripts/demo.sh`, refuse to start without it.
