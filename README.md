# mc_svlr

An [mc_rtc](https://jrl-umi3218.github.io/mc_rtc/) controller and an HTTP↔ROS 2 bridge that execute the actions planned by [SVLR](https://github.com/isri-aist/svlr) on a robot arm (**ROS 2 Jazzy**).

SVLR uses a VLM and an LLM to turn a natural-language task into end-effector and gripper commands. mc_svlr is the robot side: the bridge receives those commands over HTTP and forwards them to an mc_rtc FSM controller (`MCSVLRController`), which moves the end effector and the gripper.

The **example robot profile** is a UR7e arm with a Robotiq gripper and a RealSense camera. It is the setup tested on hardware, not the only robot you can use: see [Adding a robot](docs/adding-a-robot.md).

## Documentation

- [Architecture](docs/architecture.md): data flow from SVLR to the controller and back, ROS 2 topics, HTTP interface, batch lifecycle.
- [Adding a robot](docs/adding-a-robot.md): the mc_svlr side of a robot profile. SVLR's side is in [its own guide](https://github.com/isri-aist/svlr/blob/main/docs/adding-a-robot.md).

## Quickstart

The devcontainer is the supported setup. It ships ROS 2 Jazzy, mc_rtc, the UR7e robot module and the mc_rtde interface (image `ghcr.io/isri-aist/mc_svlr:jazzy-devcontainer`). It needs the GPU and host networking.

1. Clone the repository anywhere and open it in the devcontainer (VS Code "Reopen in Container", or DevPod).
2. On creation, `.devcontainer/post-create.sh`:
   1. imports `svlr.repos` into `svlr_tools/` (SVLR),
   2. writes `~/.mc_svlr_env`,
   3. builds and installs `svlr_msgs` (this repository's message package) and the controller.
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

## Development

To rebuild manually, install `svlr_msgs` first (the controller finds it with `find_package`; only needed again if a `.msg` file changes), then the controller:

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
