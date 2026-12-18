# mc_svlr

An [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) controller, an HTTP↔ROS 2 bridge and an MCP server that execute the actions planned by [SVLR](https://github.com/isri-aist/svlr) on a robot arm (**ROS 2 Jazzy**).

SVLR uses a VLM and an LLM to turn a natural-language task into end-effector and gripper commands. mc_svlr is the robot side: the bridge receives those commands over HTTP and forwards them to an mc_rtc FSM controller (`MCSVLRController`), which moves the end effector and the gripper.

The **example robot profile** is a UR7e arm with a Robotiq gripper and a RealSense camera. It is the setup tested on hardware, not the only robot you can use: see [Adding a robot](docs/adding-a-robot.md).

## Documentation

- [Architecture](docs/architecture.md): the HTTP and MCP paths into the controller, ROS 2 interfaces, HTTP interface, batch lifecycle.
- [Architecture: MCP path](docs/architecture.md#mcp-path): the MCP server's tools, results, time limits, motion bounds and current limitations.
- [Adding a robot](docs/adding-a-robot.md): the mc_svlr side of a robot profile. SVLR's side is in [its own guide](https://github.com/isri-aist/svlr/blob/main/docs/adding-a-robot.md).

## Quickstart

The devcontainer is the supported setup. It ships ROS 2 Jazzy, mc_rtc, the UR7e robot module and the mc_rtde interface (image `ghcr.io/isri-aist/mc_svlr:jazzy-devcontainer`). It needs the GPU and host networking.

1. Clone the repository anywhere and open it in the devcontainer (VS Code "Reopen in Container", or DevPod).
2. On creation, `.devcontainer/post-create.sh`:
   1. imports `svlr.repos` into `svlr_tools/` (SVLR),
   2. writes `~/.mc_svlr_env`,
   3. builds and installs `svlr_msgs` (this repository's message package) and the controller,
   4. creates the [MCP server](#mcp-server)'s virtual environment.
3. Run the controller in simulation (mc_rtc_ticker, no robot):

   ```bash
   scripts/controller.sh sim etc/mc_rtc_svlr.yaml
   ```

   The controller logs its end-effector frame and waits in `SVLR::WaitForStart`.

## Running on the robot

Once per SVLR checkout, run SVLR's setup inside the devcontainer. It installs Ollama into `svlr_tools/svlr/vendor/`, downloads the Grounded-SAM-2 checkpoints and pulls the Ollama models (tens of GB; models already in the `svlr-ollama` volume are skipped):

```bash
cd svlr_tools/svlr && pixi run setup-svlr
```

Then set the robot IP with `export ROBOT_IP=<robot IP address>` (see [Adding a robot](docs/adding-a-robot.md#robot-ip)) and run the full stack (controller on the real robot, RViz, bridge, Ollama, SVLR):

```bash
scripts/demo.sh
```

- Robot motion is blocked until you press **Enable initial motion** (GUI category *SVLR > Safety*) in RViz. `demo.sh` refuses to start if the FSM initial state is not `SVLR::WaitForStart`.
- The SVLR UI is served on `http://0.0.0.0:7860`.
- Logs are written to `/tmp/mc_svlr-demo/`.
- If any process exits, the whole stack stops. Press Ctrl+C to stop it manually.

The parts can also be started on their own:

```bash
scripts/controller.sh sim  etc/mc_rtc_svlr.yaml   # mc_rtc_ticker, no robot (default mode and config)
scripts/controller.sh real etc/mc_rtc_svlr.yaml   # MCControlRtde, real robot
scripts/bridge.sh                                 # HTTP/ROS 2 bridge
scripts/run_svlr.sh                               # SVLR (pixi), extra args are forwarded
scripts/camera.sh                                 # RealSense ROS 2 node
```

## MCP server

The MCP server lets any MCP client run commands on the robot one at a time, each call returning how its command ended: `move_to`, `set_gripper`, `stop`, `end_batch` and `get_state`. It is a second path into the controller, next to the HTTP bridge, which it does not change. See [Architecture](docs/architecture.md#mcp-path) for the tools, their results and their limits.

It runs in a Python virtual environment, `~/.local/mc_svlr-mcp-venv`, that sees the ROS 2 system packages (for `rclpy`) and has the MCP SDK from PyPI. The devcontainer creates it. In a devcontainer created before the MCP server existed, create it once by hand (the image has `virtualenv` but no `python3-venv`):

```bash
virtualenv --system-site-packages ~/.local/mc_svlr-mcp-venv
~/.local/mc_svlr-mcp-venv/bin/pip install mcp==2.3.0
```

The controller must also be rebuilt and reinstalled with `svlr_msgs` (see [Development](#development)), since the MCP path adds interfaces to it.

### Running it in simulation

In four terminals in the devcontainer:

```bash
scripts/controller.sh sim                    # 1. controller, waits in SVLR::WaitForStart
ros2 launch mc_rtc_ticker display.launch     # 2. RViz, for the start button (source ~/.mc_svlr_env first)
scripts/mcp_server.sh                        # 3. MCP server on http://127.0.0.1:8001/mcp
~/.local/mc_svlr-mcp-venv/bin/python scripts/mcp_acceptance.py   # 4. acceptance script
```

The acceptance script calls the tools like any MCP client and prints `PASS` or `FAIL` for each check. It first checks that commands are rejected before the start, then asks you to press **Enable initial motion** (GUI category *SVLR > Safety*) in RViz and press Enter. The rest takes about a minute and a half, most of it waiting for the controller's 30 s time limit. Start it against a freshly started controller: it expects `waiting_for_start`. It exits with status 1 if a check failed.

Any other MCP client can connect to `http://127.0.0.1:8001/mcp` (streamable HTTP) in the same way.

### Before using it

- **Use one client per batch.** Nothing reserves the robot for one client; an MCP client and SVLR's HTTP path must not run at the same time.
- **`stop` is not an emergency stop.** It depends on software and connections. Keep the hardware emergency stop at hand.
- **Keep the server on localhost.** It has no login, and anyone who can reach it can move the robot. It listens on `127.0.0.1` only; don't change that or forward its port.
- **The gripper is driven by the bridge** on both paths: on a real robot, `set_gripper` moves the gripper only while the bridge runs. The simulation has no gripper.
- **Measure the motion bounds on the real table before any real-robot run.** `motion_bounds` in `etc/MCSVLRController.in.yaml` holds cautious values for simulation, not measured ones. Real-robot runs over MCP have not been done yet.

## Development

To rebuild manually, install `svlr_msgs` first (the controller finds it with `find_package`; only needed again if a `.msg`, `.action` or `.srv` file changes), then the controller:

```bash
source ~/.mc_svlr_env
cmake -S svlr_msgs -B svlr_msgs/build -DCMAKE_INSTALL_PREFIX="$HOME/workspace/install"
cmake --build svlr_msgs/build
cmake --install svlr_msgs/build

cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build
sudo cmake --install build
```

`sudo` is needed because mc_rtc controllers install next to mc_rtc itself.

Linting uses [prek](https://prek.j178.dev/) or [pre-commit](https://pre-commit.com/) (clang-format, cmake-format, ruff, and generic hooks):

```bash
prek install          # run the hooks on every commit
prek run --all-files  # run them once on the whole repository
```
