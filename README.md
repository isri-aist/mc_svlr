# mc_svlr

Bridge between [SVLR](https://github.com/bastien-muraccioli/svlr) and [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) to control a UR5e arm (**ROS 2 Jazzy**).

SVLR uses a VLM and an LLM to turn a natural-language task into JSON commands. A small bridge node forwards them to an mc_rtc FSM controller (`MCSVLRController`, this repository), which moves the end effector and the Robotiq gripper.

> Note: The UR5e and UR7e are the same hardware: mc_rtc uses `MainRobot: UR5e` while SVLR is run with `--robot_name UR7e`.

## Repository layout

| Path | Content |
| --- | --- |
| `src/` | `MCSVLRController` and its FSM states (`WaitForStart`, `MoveGripper`, `SVLRAction`) |
| `etc/MCSVLRController.in.yaml` | FSM definition and ROS topics |
| `etc/mc_rtc_svlr.yaml` | mc_rtc configuration to run the SVLR controller |
| `scripts/` | Launch scripts and `svlr_bridge.py` |
| `svlr_msgs/` | ROS 2 messages sent by the bridge to the controller (`Action`, `Actions`) |
| `svlr.repos` | Dependencies fetched into `svlr_tools/` (gitignored) with `vcs import` |
| `.devcontainer/` | Development environment |

## Setup

Use the devcontainer (ROS 2 Jazzy, image `ghcr.io/isri-aist/mc_svlr:ceatec-demo-jazzy-devcontainer`). It needs GitHub SSH access, the GPU, and host networking. On creation, `.devcontainer/post-create.sh`:

1. Imports `svlr.repos` into `svlr_tools/` (`svlr_private`),
2. Writes `~/.mc_svlr_env`,
3. Builds and installs `svlr_msgs` (this repository's message package) and this controller.

The repository can be cloned anywhere: scripts find it from their own location. To rebuild manually, install `svlr_msgs` first (the controller finds it with `find_package`; only needed again if a `.msg` file changes), then the controller:

```bash
source ~/.mc_svlr_env
cmake -S svlr_msgs -B svlr_msgs/build -DCMAKE_INSTALL_PREFIX="$HOME/workspace/install"
cmake --build svlr_msgs/build
cmake --install svlr_msgs/build

cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
sudo cmake --install build
```

## Running

Full demo (controller on the real robot, RViz, bridge, Ollama, SVLR):

```bash
scripts/demo.sh
```

- Logs are written to `/tmp/mc_svlr-demo/`.
- The SVLR UI is served on `http://0.0.0.0:7860`.
- Robot motion is blocked until **Start** (the `WaitForStart` state) is pressed in the RViz GUI. `demo.sh` refuses to launch if the FSM initial state is not `SVLR::WaitForStart`.
- If any process exits, the whole stack is stopped. You can manually stop it by pressing Ctrl+C.

Individual parts:

```bash
scripts/controller.sh sim  etc/mc_rtc_svlr.yaml   # mc_rtc_ticker, no robot
scripts/controller.sh real etc/mc_rtc_svlr.yaml   # MCControlRtde, real robot
scripts/bridge.sh                                 # HTTP/ROS 2 bridge
scripts/run_svlr.sh                               # SVLR (pixi), extra args are forwarded
scripts/camera.sh                                 # RealSense ROS 2 node
```

`scripts/controller.sh` defaults to `etc/mc_rtc_svlr.yaml` when no config is given.

The robot IP need to be set in `etc/*.yaml` and `scripts/bridge.sh`.

## Interface

The bridge listens on `127.0.0.1:8000`:

| Endpoint | Purpose |
| --- | --- |
| `POST /send_action` | Send a command |
| `POST /reset_end_action`, `POST /stop` | Reset the end-of-action flag, stop |
| `GET /robot_pose` | Current pose `[x, y, z, qx, qy, qz, qw]` |
| `GET /end_action`, `GET /status` | Action finished flag, bridge status |
| `GET /gripper` | Robotiq state: `position`, `closed_position`, `object_status` (OBJ register: 0 moving, 1/2 stopped on an object, 3 nothing in between); 503 without a gripper |

Command body:

```json
{"pos_end_effector": [x, y, z, ...], "gripper": 0.08}
```

- `pos_end_effector` is optional (omit it for a gripper-only action). Only the position is used; the current orientation is kept.
- `gripper` is the opening in metres (`0.08` open, `0` closed). If absent, the gripper is not commanded.

ROS 2 topics: `/actions_topic` (`svlr_msgs/Actions`, bridge to controller), `/current_pose` and `/end_of_actions` (controller to bridge), `/svlr/batch_done` (bridge to controller, ends a batch and returns to the initial pose), `/ur_controller/gripperCmd` (gripper command).

## Development

Linting is done with [prek](https://prek.j178.dev/) or [pre-commit](https://pre-commit.com/) (clang-format, cmake-format, ruff for Python, and generic hooks):

```bash
# Running automatically when git commit
prek install

# Run prek checks on all files
prek run --all-files
```

Replace `prek` with `pre-commit` if necessary.
