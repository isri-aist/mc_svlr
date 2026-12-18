# svlr_msgs

ROS 2 interfaces of `MCSVLRController`.

Messages sent by the bridge (`scripts/svlr_bridge.py`):

- `Action`: a target end-effector `pose` (`geometry_msgs/Pose`) and a `gripper_cmd` (`std_msgs/Int16`, raw Robotiq position: 0 open, 255 closed).
- `Actions`: a `header` and a list of `Action`.

ROS 2 action and service served by the controller, used by the MCP server (`scripts/svlr_mcp_server.py`):

- `ExecuteCommand`: runs one command of a given `type` (`MOVE_TO` a `position`, reporting the remaining distance; `SET_GRIPPER` to an `opening` in metres; or `END_BATCH`: go home) and returns an `outcome` and a `reason`.
- `GetState`: returns the end-effector `position` and the robot `state` (`waiting_for_start`, `ready`, `moving` or `homing`).

Originally written by [Bastien Muraccioli](https://github.com/bastien-muraccioli) in [bastien-muraccioli/svlr_msgs](https://github.com/bastien-muraccioli/svlr_msgs). The `Action` and `Actions` definitions are unchanged; `ExecuteCommand` and `GetState` were added for the MCP server (see [Architecture](../docs/architecture.md#executecommand-and-getstate)).

The post-create script of the devcontainer builds and installs it before the controller. To build it manually:

```bash
cmake -S svlr_msgs -B svlr_msgs/build -DCMAKE_INSTALL_PREFIX="$HOME/workspace/install"
cmake --build svlr_msgs/build
cmake --install svlr_msgs/build
```
